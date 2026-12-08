// SPDX-License-Identifier: GPL-2.0-only
/*
 * ibdev.c - rdmany_tb front end: one RDMA device per cable position.
 *
 * What it declares: node type unspecified, one port with no protocol flag
 * (no management datagrams, no connection manager), no in-kernel verbs. GIDs
 * come from the table below, with no network interface. Queue pairs and
 * completion queues live in the provider; their twins here hold a number and
 * a state, which is what lets the kernel show them and undo everything when
 * a process dies. What a process gets from the kernel is lanes (linkcore.h), by
 * one command method of the device's descriptor, and their mappings by
 * mmap() with the keys a claim returns.
 *
 * Any local user may open the device (the kernel creates the node with mode
 * 0666, as for every RDMA device): at trust level 0 that is safe by
 * construction, since the controller is only given addresses inside the
 * lane's buffers or inside memory the same context registered. Levels 1 and
 * 2 are for a process with CAP_SYS_RAWIO, or for anyone once root has raised
 * the device's trust_max and the host interface sits behind a translating
 * IOMMU. Who holds a lane is shown by the device's "lanes" attribute; queue
 * pairs show in `rdma res`.
 *
 * Names. A Thunderbolt/USB4 position's device is named by where its cable
 * sits, never by the order in which peers appeared (main.c, "RDMA device
 * names"): rdmany<rank> for its host interface's lowest-numbered USB4 port,
 * rdmany<rank>_<adapter> for any other adapter, the rank being the host
 * interface's index in PCI order among the functions the driver thunderbolt
 * matches at the module's load, bound or not (for example: 0000:c7:00.5 rdmany0,
 * 0000:c7:00.6 rdmany1, whichever is cabled). The USB4 ports are read when a
 * position is registered; a host interface that shows none then has only the
 * second form. A host interface not ranked at load, or a name taken
 * already, falls back to rdmany16 and up, with one kernel line. The software
 * cable's devices keep their own names (soft_name: rdmanys0, rdmanys1, ...),
 * and every device's parent is still rdmany_tb.<position index>.
 */
#include <linux/capability.h>
#include <linux/device.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/random.h>
#include <linux/sched.h>
#include <linux/xarray.h>
#include <rdma/ib_umem.h>
#include <rdma/ib_verbs.h>
#include <rdma/uverbs_ioctl.h>

#define UVERBS_MODULE_NAME rdmany_tb
#include <rdma/uverbs_named_ioctl.h>

#include "rdmany_kernel.h"
#include "hw_soft.h"
#include "hands.h"

/* a lane's mmap window: (lane id << 16) pages, and inside it */
#define RDMANYK_PG_STATUS	0x0000
#define RDMANYK_PG_TX_DESC	0x0100
#define RDMANYK_PG_RX_DESC	0x0200
#define RDMANYK_PG_TX_REGS	0x0300
#define RDMANYK_PG_RX_REGS	0x0301
#define RDMANYK_PG_TX_BUF	0x1000		/* + chunk * 0x400 */
#define RDMANYK_PG_RX_BUF	0x8000
#define RDMANYK_PG_WINDOW	0x10000

struct rdmanyk_parent {
	struct device dev;
};

struct rdmanyk_ibdev {
	struct ib_device ibdev;		/* first */
	struct lcore_pos *pos;
	struct rdmanyk_parent *parent;
	struct mutex qpn_lock;		/* the queue pair numbers below (rdmanyk_qpn_take) */
	unsigned long *qpn_used;	/* indices handed out */
	unsigned long *qpn_genset;	/* indices handed out at least once */
	u8 *qpn_gen;			/* the generation last handed out at each index */
	atomic_t nkeys;			/* regions of this device (RDMANY_TB_MAX_MR at most) */
	struct xarray mrs;		/* by key index (rdmanyk_key_index) */
	struct mutex gid_lock;
	union ib_gid gid[RDMANY_TB_GID_TBL_LEN];
	atomic_t ahs;			/* address handles made, not destroyed (RDMANY_TB_MAX_AH) */
	atomic64_t ud[RDMANY_TB_UD_NCOUNTS];	/* datagram counts of the device, as its processes report them */
	unsigned int trust_max;
	atomic_t contexts;		/* made, not freed: the users the automatic reset awaits */
	atomic_t qps;			/* queue pairs made and not destroyed: at most RDMANY_TB_MAX_QP, the figure
					 * query_device reports */
	atomic_t srqs;			/* shared receive queues made, not destroyed */
};

struct rdmanyk_ulane;

struct rdmanyk_mmap_entry {
	struct rdma_user_mmap_entry rdma_entry;
	struct rdmanyk_ulane *ul;		/* NULL once the lane was released; rdmanyk_map_lock */
	u32 what, chunk;
};

struct rdmanyk_ulane {
	struct rdmanyk_ucontext *uc;
	struct lcore_lane *ln;
	struct rdmanyk_mmap_entry *ent[5 + 2 * RDMANY_TB_MAX_CHUNKS];
	struct page *blank;		/* what a register mapping shows when it may not show the registers */
	pid_t pid;
	char comm[TASK_COMM_LEN];
};

struct rdmanyk_ucontext {
	struct ib_ucontext ibuc;	/* first */
	u64 ud_last[RDMANY_TB_UD_NCOUNTS];	/* the datagram counts this context reported last (lock) */
	struct mutex lock;		/* the lanes; held across a command */
	struct rdmanyk_ulane *lanes[RDMANY_TB_MAX_LANES];
	struct address_space *mapping;	/* of the command descriptor, once something was mapped */
	struct list_head mrs;		/* its regions (struct rdmanyk_mr, node), under lock: what a release of one of
					 * its lanes hands over (lcore_hand_regions()) */
};

struct rdmanyk_pd {
	struct ib_pd ibpd;
};

struct rdmanyk_cq {
	struct ib_cq ibcq;
};

struct rdmanyk_qp {
	struct ib_qp ibqp;
	spinlock_t lock;		/* state and the two flags below, against an event raised meanwhile */
	enum ib_qp_state state;
	struct ib_qp_attr attr;		/* what was set, for query */
	struct ib_qp_cap cap;
	int sq_sig_all;
	bool own_qpn;			/* the number came from the device's allocator (rdmanyk_qpn_take) */
	bool err_said;			/* an affiliated error was raised for this entry into the error state */
	bool last_wqe_said;		/* and LAST_WQE_REACHED */
};

/* A shared receive queue: a record. Its receives live in the process, as a queue pair's do. */
struct rdmanyk_srq {
	struct ib_srq ibsrq;
	spinlock_t lock;		/* limit */
	u32 max_wr, max_sge, limit;
};

/* a region's pinned pages and the nodes a lane holds them by: hands.h */

static DEFINE_MUTEX(rdmanyk_map_lock);	/* entry->ul; taken inside mmap_lock, outside lane->lock */

#define to_rdev(d)	container_of(d, struct rdmanyk_ibdev, ibdev)
#define to_ruc(c)	container_of(c, struct rdmanyk_ucontext, ibuc)

/* ---- keys ------------------------------------------------------------------------------- */

/*
 * A region's key: index << RDMANY_TB_KEY_SHIFT | tag, for every context. The index comes from one allocator for all
 * the module's devices, so that devices a process joins into one link never give two of its regions one index, and it
 * is the first free one from a random start, so that a peer cannot know which indexes are in use: a guessed key then
 * names a region about once in 2^32 per region exposed. The tag is random and never the one its index had before, so
 * that a stale key never names the region that took its index next. The format lives here alone.
 */
static DEFINE_IDA(rdmanyk_key_ida);
static u32 rdmanyk_key_last_tag[RDMANY_TB_KEY_INDEX_MAX + 1];	/* an index's entry is its holder's alone */

/* A key's index: 0 (never given) for a key below 1 << RDMANY_TB_KEY_SHIFT, which names no region. */
static u32 rdmanyk_key_index(u32 key)
{
	return key >> RDMANY_TB_KEY_SHIFT;
}

/* A new key for a region of `dev`; 0, or a negative errno. */
static int rdmanyk_key_new(struct rdmanyk_ibdev *dev, u32 *key)
{
	int index;
	u32 tag, start;

	if (atomic_inc_return(&dev->nkeys) > RDMANY_TB_MAX_MR) {
		atomic_dec(&dev->nkeys);
		return -ENOMEM;
	}
	start = get_random_u32_below(RDMANY_TB_KEY_INDEX_MAX) + 1;
	index = ida_alloc_range(&rdmanyk_key_ida, start, RDMANY_TB_KEY_INDEX_MAX, GFP_KERNEL);
	if (index == -ENOSPC && start > 1)
		index = ida_alloc_range(&rdmanyk_key_ida, 1, start - 1, GFP_KERNEL);
	if (index < 0) {
		atomic_dec(&dev->nkeys);
		return index;
	}
	do
		tag = get_random_u32() & RDMANY_TB_KEY_TAG_MASK;
	while (tag == rdmanyk_key_last_tag[index]);
	rdmanyk_key_last_tag[index] = tag;
	*key = (u32)index << RDMANY_TB_KEY_SHIFT | tag;
	return 0;
}

static void rdmanyk_key_free(struct rdmanyk_ibdev *dev, u32 key)
{
	ida_free(&rdmanyk_key_ida, rdmanyk_key_index(key));
	atomic_dec(&dev->nkeys);
}

/*
 * The caller's region that `key` names on `dev`, or NULL. The table of regions is the device's, shared by every
 * context of every process, and a key's index is a small number anyone can name: a region of another context is
 * never returned, and nothing of a region is read outside the table's lock unless it is the caller's.
 *
 * Why the region cannot be freed under the caller. The key and the owner are checked under the table's lock,
 * which rdmanyk_dereg_mr()'s xa_erase() takes too: a region found here has not been erased, so it is not freed while
 * the lock is held. Once the check has passed, the region is the caller's, and the caller holds its own uc->lock
 * for the whole command (the command method takes it). The region's deregistration goes, in this order:
 * xa_erase() (the table's lock), mutex_lock(&uc->lock) of the region's own context, the pages put, kfree(). So it
 * cannot reach kfree() until the command that found the region has ended, and a command that comes after the
 * erase does not find it. A region of another context is never dereferenced after the table's lock is dropped:
 * its owner's uc->lock is not the caller's and protects nothing here.
 */
static struct rdmanyk_mr *rdmanyk_mr_own(struct rdmanyk_ibdev *dev, struct rdmanyk_ucontext *uc, u32 key)
{
	struct rdmanyk_mr *mr;

	lockdep_assert_held(&uc->lock);
	xa_lock(&dev->mrs);
	mr = xa_load(&dev->mrs, rdmanyk_key_index(key));
	if (mr && (mr->ibmr.lkey != key || mr->uc != uc))
		mr = NULL;
	xa_unlock(&dev->mrs);
	return mr;
}

/* ---- identifiers ---------------------------------------------------------------------- */

static void rdmanyk_gids_init(struct rdmanyk_ibdev *dev)
{
	memset(dev->gid, 0, sizeof(dev->gid));
	/* index 0: this host, the same on every device of the host; index 1: an IPv4-mapped address, synthetic until
	 * root designates one (main.c, rdmanyk_ids: from the load's random host value, nothing of the domain UUIDs) */
	rdmanyk_pos_gids(dev->pos, dev->gid[0].raw, dev->gid[1].raw);
}

/*
 * A device made anew for a position whose root had designated entries (linkcore.c: lcore_pos_designate()): its host
 * interface's driver was unbound and bound again (a reset, by the recipe or automatic), or the software cable's fake
 * controller was. Each such entry comes back as it was, with one line. Before the device is registered: no reader yet.
 */
static void rdmanyk_gids_restore(struct rdmanyk_ibdev *dev)
{
	u8 raw[16];
	u32 i;

	for (i = 1; i < RDMANY_TB_GID_TBL_LEN; i++) {
		if (!lcore_pos_designated(dev->pos, i, raw))
			continue;
		memcpy(dev->gid[i].raw, raw, sizeof(raw));
		lcore_log(dev->pos,
			"GID entry %u restored to the designated %pI6c: root's designation is kept on the position across the end of its RDMA device (its host interface's driver was unbound and bound again)",
			i, raw);
	}
}

/* ---- queries -------------------------------------------------------------------------- */

static int rdmanyk_query_device(struct ib_device *ibdev, struct ib_device_attr *attr, struct ib_udata *udata)
{
	if (udata && udata->inlen && !ib_is_udata_cleared(udata, 0, udata->inlen))
		return -EINVAL;
	memset(attr, 0, sizeof(*attr));
	attr->sys_image_guid = (__force __be64)rdmanyk_host_id();
	attr->max_mr_size = (u64)rdmanyk_reg_max_mb << 20;
	attr->page_size_cap = PAGE_SIZE;
	attr->hw_ver = RDMANY_TB_UVERBS_ABI_VERSION;
	attr->max_qp = RDMANY_TB_MAX_QP;
	attr->max_qp_wr = RDMANY_TB_MAX_WR;
	attr->max_send_sge = RDMANY_TB_MAX_SGE;
	attr->max_recv_sge = RDMANY_TB_MAX_SGE;
	/* one-sided operations, done by the provider's engine (RDMA write, read; the provider reports the same from its
	 * engine, and nothing where a system's keys are not of the engine's format) */
	attr->max_sge_rd = RDMANY_TB_MAX_SGE;
	attr->max_qp_rd_atom = RDMANY_TB_MAX_RD;
	attr->max_qp_init_rd_atom = RDMANY_TB_MAX_RD;
	attr->max_res_rd_atom = RDMANY_TB_MAX_QP * RDMANY_TB_MAX_RD;
	attr->max_cq = RDMANY_TB_MAX_CQ;
	attr->max_cqe = 1 << 20;
	attr->max_mr = RDMANY_TB_MAX_MR;
	attr->max_pd = 65536;
	attr->max_ah = RDMANY_TB_MAX_AH;
	attr->max_pkeys = 1;
	/* atomics, done by the provider's engine as one CPU atomic instruction on the target word (atomic with the
	 * target's own CPU atomics: GLOB); the provider reports the same from its engine, and IB_ATOMIC_NONE where the
	 * engine runs with RDMANY_ATOMIC=0 */
	attr->atomic_cap = IB_ATOMIC_GLOB;
	/* receives taken by the process's engine, as a queue pair's own are; no resize (IB_DEVICE_SRQ_RESIZE) */
	attr->max_srq = RDMANY_TB_MAX_SRQ;
	attr->max_srq_wr = RDMANY_TB_MAX_WR;
	attr->max_srq_sge = RDMANY_TB_MAX_SGE;
	return 0;
}

static int rdmanyk_query_port(struct ib_device *ibdev, u32 port, struct ib_port_attr *attr)
{
	struct lcore_pos *pos = to_rdev(ibdev)->pos;
	u32 gbps = pos->link_speed * (pos->link_width >= 2 ? 2 : 1);
	bool up = pos->present && !lcore_pos_stuck(pos);

	/* ACTIVE means: the system sees a host at the other end of this cable, and the host
	 * interface is not known to have stopped sending (the log then holds the recipe). Not that
	 * a lane has heard anything: that is a lane's own state (the "lanes" attribute, the
	 * extension call). */
	attr->state = up ? IB_PORT_ACTIVE : IB_PORT_DOWN;
	attr->phys_state = up ? IB_PORT_PHYS_STATE_LINK_UP : IB_PORT_PHYS_STATE_DISABLED;
	attr->max_mtu = IB_MTU_4096;
	attr->active_mtu = IB_MTU_4096;
	attr->gid_tbl_len = RDMANY_TB_GID_TBL_LEN;
	attr->pkey_tbl_len = 1;
	/* Which end of the cable this is, by the two link identifiers (1 or 2, the lower one first), plus
	 * one: what the provider's engine calls its port, and where an engine at the other end that was
	 * given only a LID finds its peer. */
	attr->lid = (memcmp(pos->local_uuid, pos->remote_uuid, 16) < 0 ? 1 : 2) + 1;
	attr->max_msg_sz = RDMANY_TB_MAX_MSG;
	attr->max_vl_num = 1;
	/* datagrams of another QKey, as the processes report them (RDMANY_TB_CMD_UD_COUNTS), as rxe counts them */
	attr->qkey_viol_cntr = min_t(u64, atomic64_read(&to_rdev(ibdev)->ud[RDMANY_TB_UD_RX_DROP_QKEY]), 0xFFFF);
	/* the nearest codes: 10 Gb/s lanes ("QDR") times a width */
	attr->active_speed = IB_SPEED_QDR;
	attr->active_width = gbps >= 80 ? IB_WIDTH_8X : gbps >= 40 ? IB_WIDTH_4X :
			     gbps >= 20 ? IB_WIDTH_2X : IB_WIDTH_1X;
	return 0;
}

static int rdmanyk_port_immutable(struct ib_device *ibdev, u32 port, struct ib_port_immutable *imm)
{
	imm->core_cap_flags = 0;	/* no protocol of the kernel's is spoken on this wire */
	imm->max_mad_size = 0;
	imm->pkey_tbl_len = 1;
	imm->gid_tbl_len = RDMANY_TB_GID_TBL_LEN;
	return 0;
}

static int rdmanyk_query_gid(struct ib_device *ibdev, u32 port, int index, union ib_gid *gid)
{
	struct rdmanyk_ibdev *dev = to_rdev(ibdev);

	if (index < 0 || index >= RDMANY_TB_GID_TBL_LEN)
		return -EINVAL;
	mutex_lock(&dev->gid_lock);
	*gid = dev->gid[index];
	mutex_unlock(&dev->gid_lock);
	return 0;
}

static int rdmanyk_query_pkey(struct ib_device *ibdev, u32 port, u16 index, u16 *pkey)
{
	if (index)
		return -EINVAL;
	*pkey = 0xffff;
	return 0;
}

static void rdmanyk_fw_str(struct ib_device *ibdev, char *str)
{
	snprintf(str, IB_FW_VERSION_NAME_MAX, "%s", RDMANY_TB_VERSION);
}

/* ---- mappings ------------------------------------------------------------------------- */

static void rdmanyk_vma_open(struct vm_area_struct *vma)
{
	struct rdmanyk_mmap_entry *e = vma->vm_private_data;

	kref_get(&e->rdma_entry.ref);
}

static void rdmanyk_vma_close(struct vm_area_struct *vma)
{
	struct rdmanyk_mmap_entry *e = vma->vm_private_data;

	rdma_user_mmap_entry_put(&e->rdma_entry);
}

/* Rings, buffers and the status page are mapped whole at mmap time. A fault
 * there means the mapping was taken back. */
static vm_fault_t rdmanyk_mem_fault(struct vm_fault *vmf)
{
	return VM_FAULT_SIGBUS;
}

static const struct vm_operations_struct rdmanyk_mem_vm_ops = {
	.open = rdmanyk_vma_open,
	.close = rdmanyk_vma_close,
	.fault = rdmanyk_mem_fault,
};

/* A register page is never mapped ahead: each first access comes here and
 * gets the controller's page while the lane runs and the mapping may have it
 * (read-only for any owner; writable only with the key, which a lane gets
 * only once it has heard its peer), plain memory otherwise. */
static vm_fault_t rdmanyk_regs_fault(struct vm_fault *vmf)
{
	struct vm_area_struct *vma = vmf->vma;
	struct rdmanyk_mmap_entry *e = vma->vm_private_data;
	struct rdmanyk_ulane *ul;
	unsigned long pfn = 0;
	bool io = false, real = false;
	pgprot_t prot;
	vm_fault_t ret;

	mutex_lock(&rdmanyk_map_lock);
	ul = e->ul;
	if (!ul) {
		mutex_unlock(&rdmanyk_map_lock);
		return VM_FAULT_SIGBUS;
	}
	mutex_lock(&ul->ln->lock);
	if (ul->ln->rings_on && !ul->ln->lost &&
	    ((ul->ln->unlock & RDMANY_TB_UNLOCKED_REGS) || !(vma->vm_flags & VM_MAYWRITE)))
		real = !ul->ln->pos->ops->regs_pfn(ul->ln, e->what == LCORE_MAP_TX_REGS, &pfn, &io);
	if (!real)
		pfn = page_to_pfn(ul->blank);
	prot = vm_get_page_prot(vma->vm_flags);
	if (real && io)
		prot = pgprot_noncached(prot);
	ret = vmf_insert_pfn_prot(vma, vmf->address, pfn, prot);
	mutex_unlock(&ul->ln->lock);
	mutex_unlock(&rdmanyk_map_lock);
	return ret;
}

static const struct vm_operations_struct rdmanyk_regs_vm_ops = {
	.open = rdmanyk_vma_open,
	.close = rdmanyk_vma_close,
	.fault = rdmanyk_regs_fault,
};

static int rdmanyk_mmap(struct ib_ucontext *ibuc, struct vm_area_struct *vma)
{
	struct rdmanyk_ucontext *uc = to_ruc(ibuc);
	struct rdma_user_mmap_entry *re;
	struct rdmanyk_mmap_entry *e;
	struct rdmanyk_ulane *ul;
	struct lcore_lane *ln;
	unsigned long pgoff = vma->vm_pgoff;
	int ret = -EINVAL;

	if (!(vma->vm_flags & VM_SHARED))
		return -EINVAL;
	re = rdma_user_mmap_entry_get(ibuc, vma);	/* checks the length; holds a reference */
	if (!re)
		return -EINVAL;
	e = container_of(re, struct rdmanyk_mmap_entry, rdma_entry);
	mutex_lock(&rdmanyk_map_lock);
	ul = e->ul;
	if (!ul) {
		ret = -ENODEV;
		goto out;
	}
	ln = ul->ln;
	uc->mapping = vma->vm_file->f_mapping;
	/* never inherited by a child: one process drives a lane */
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP | VM_DONTCOPY);
	vma->vm_private_data = e;
	mutex_lock(&ln->lock);
	switch (e->what) {
	case LCORE_MAP_STATUS:
		ret = -EPERM;
		if (vma->vm_flags & VM_WRITE)
			break;
		vm_flags_clear(vma, VM_MAYWRITE);
		ret = vm_insert_page(vma, vma->vm_start, virt_to_page(ln->status));
		vma->vm_ops = &rdmanyk_mem_vm_ops;
		break;
	case LCORE_MAP_TX_DESC:
	case LCORE_MAP_RX_DESC:
		ret = -ENODEV;
		if (!ln->ktx.d)
			break;
		if (!(ln->unlock & RDMANY_TB_UNLOCKED_DESC)) {
			/* level 0: the process reads the descriptors, the kernel writes them */
			ret = -EPERM;
			if (vma->vm_flags & VM_WRITE)
				break;
			vm_flags_clear(vma, VM_MAYWRITE);
		}
		ret = ln->pos->ops->mmap(ln, e->what, 0, vma);
		vma->vm_pgoff = pgoff;
		vma->vm_ops = &rdmanyk_mem_vm_ops;
		break;
	case LCORE_MAP_TX_BUF:
	case LCORE_MAP_RX_BUF:
		ret = -ENODEV;
		if (!ln->ktx.d)
			break;
		ret = ln->pos->ops->mmap(ln, e->what, e->chunk, vma);
		vma->vm_pgoff = pgoff;
		vma->vm_ops = &rdmanyk_mem_vm_ops;
		break;
	case LCORE_MAP_TX_REGS:
	case LCORE_MAP_RX_REGS:
		if (!(ln->unlock & RDMANY_TB_UNLOCKED_REGS)) {
			/* without the key: for reading only, and never to be made writable */
			ret = -EPERM;
			if (vma->vm_flags & VM_WRITE)
				break;
			vm_flags_clear(vma, VM_MAYWRITE);
		}
		vm_flags_set(vma, VM_IO | VM_PFNMAP);
		vma->vm_ops = &rdmanyk_regs_vm_ops;
		ret = 0;
		break;
	}
	mutex_unlock(&ln->lock);
out:
	mutex_unlock(&rdmanyk_map_lock);
	if (ret)
		rdma_user_mmap_entry_put(re);	/* on success the mapping keeps it until it closes */
	return ret;
}

static void rdmanyk_mmap_free(struct rdma_user_mmap_entry *re)
{
	kfree(container_of(re, struct rdmanyk_mmap_entry, rdma_entry));
}

static void rdmanyk_zap(struct rdmanyk_ulane *ul, unsigned long pg, unsigned long npages)
{
	struct address_space *mapping = READ_ONCE(ul->uc->mapping);
	loff_t base = ((loff_t)ul->ln->id << 16) + pg;

	if (mapping)
		unmap_mapping_range(mapping, base << PAGE_SHIFT, (loff_t)npages << PAGE_SHIFT, 1);
}

/* Called by the core with the lane's lock held. */
static void rdmanyk_ibdev_zap(struct lcore_lane *ln, bool all)
{
	struct rdmanyk_ulane *ul = ln->front;

	if (!ul)
		return;
	if (all)
		rdmanyk_zap(ul, 0, RDMANYK_PG_WINDOW);
	else
		rdmanyk_zap(ul, RDMANYK_PG_TX_REGS, 2);
}

static int rdmanyk_entry_add(struct rdmanyk_ulane *ul, unsigned int slot, u32 what, u32 chunk, unsigned long pg,
			 size_t bytes, u64 *key)
{
	struct rdmanyk_mmap_entry *e = kzalloc(sizeof(*e), GFP_KERNEL);
	u32 first = (ul->ln->id << 16) + pg;
	int ret;

	if (!e)
		return -ENOMEM;
	e->ul = ul;
	e->what = what;
	e->chunk = chunk;
	ret = rdma_user_mmap_entry_insert_range(&ul->uc->ibuc, &e->rdma_entry, PAGE_ALIGN(bytes), first,
						first + (PAGE_ALIGN(bytes) >> PAGE_SHIFT) - 1);
	if (ret) {
		kfree(e);
		return ret;
	}
	ul->ent[slot] = e;
	*key = rdma_user_mmap_get_offset(&e->rdma_entry);
	return 0;
}

static int rdmanyk_entries_add(struct rdmanyk_ulane *ul, struct rdmany_tb_lane_keys *k)
{
	struct lcore_lane *ln = ul->ln;
	size_t dsz = (size_t)ln->ring_size * sizeof(struct rdmany_tb_desc);
	unsigned int i, slot = 0;
	int ret;

	ret = rdmanyk_entry_add(ul, slot++, LCORE_MAP_STATUS, 0, RDMANYK_PG_STATUS, PAGE_SIZE, (u64 *)&k->status);
	if (!ret)
		ret = rdmanyk_entry_add(ul, slot++, LCORE_MAP_TX_DESC, 0, RDMANYK_PG_TX_DESC, dsz, (u64 *)&k->tx_desc);
	if (!ret)
		ret = rdmanyk_entry_add(ul, slot++, LCORE_MAP_RX_DESC, 0, RDMANYK_PG_RX_DESC, dsz, (u64 *)&k->rx_desc);
	if (!ret)
		ret = rdmanyk_entry_add(ul, slot++, LCORE_MAP_TX_REGS, 0, RDMANYK_PG_TX_REGS, PAGE_SIZE, (u64 *)&k->tx_regs);
	if (!ret)
		ret = rdmanyk_entry_add(ul, slot++, LCORE_MAP_RX_REGS, 0, RDMANYK_PG_RX_REGS, PAGE_SIZE, (u64 *)&k->rx_regs);
	for (i = 0; i < ln->tx_chunks && !ret; i++)
		ret = rdmanyk_entry_add(ul, slot++, LCORE_MAP_TX_BUF, i, RDMANYK_PG_TX_BUF + i * 0x400, ln->chunk_bytes,
				    (u64 *)&k->tx_buf[i]);
	for (i = 0; i < ln->rx_chunks && !ret; i++)
		ret = rdmanyk_entry_add(ul, slot++, LCORE_MAP_RX_BUF, i, RDMANYK_PG_RX_BUF + i * 0x400, ln->chunk_bytes,
				    (u64 *)&k->rx_buf[i]);
	return ret;
}

/* ---- lanes of a context --------------------------------------------------------------- */

static void rdmanyk_pin_put(struct rdmanyk_pin *pin);

/* a node of a region handed to a lane (hands.c, lcore_hand_regions()), let go once its descriptors have turned */
void rdmanyk_pin_hand_release(struct lcore_orphan *o)
{
	struct rdmanyk_pin_hand *h = container_of(o, struct rdmanyk_pin_hand, o);

	rdmanyk_pin_put(h->pin);
	kfree(h);
}

/*
 * uc->lock held. The owner's mappings go first, then the regions of the context are handed to the lane
 * (`hands`: the nodes rdmanyk_hands_make() made for it; NULL where the context has no region under the lane: a
 * claim that failed, or the context's end, which comes after its regions were destroyed), then the lane is
 * the core's to tear down, keep or park.
 */
static void rdmanyk_ulane_release(struct rdmanyk_ucontext *uc, unsigned int i, struct list_head *hands)
{
	struct rdmanyk_ulane *ul = uc->lanes[i];
	unsigned int k;

	if (!ul)
		return;
	uc->lanes[i] = NULL;
	mutex_lock(&rdmanyk_map_lock);
	for (k = 0; k < ARRAY_SIZE(ul->ent); k++)
		if (ul->ent[k])
			ul->ent[k]->ul = NULL;
	mutex_unlock(&rdmanyk_map_lock);
	rdmanyk_zap(ul, 0, RDMANYK_PG_WINDOW);
	for (k = 0; k < ARRAY_SIZE(ul->ent); k++)
		if (ul->ent[k])
			rdma_user_mmap_entry_remove(&ul->ent[k]->rdma_entry);
	if (hands)
		lcore_hand_regions(&uc->mrs, ul->ln, hands);
	lcore_release(ul->ln);
	__free_page(ul->blank);
	kfree(ul);
}

static struct rdmanyk_ulane *rdmanyk_ulane_find(struct rdmanyk_ucontext *uc, u32 handle)
{
	unsigned int i;

	for (i = 0; i < RDMANY_TB_MAX_LANES; i++)
		if (uc->lanes[i] && uc->lanes[i]->ln->id == handle)
			return uc->lanes[i];
	return NULL;
}

static void rdmanyk_fill_info(struct rdmanyk_ibdev *dev, struct rdmanyk_ulane *ul, struct rdmany_tb_lane_info *info)
{
	struct lcore_lane *ln = ul->ln;
	const struct lcore_hw_ops *ops = dev->pos->ops;
	bool trusted = ln->unlock & RDMANY_TB_UNLOCKED_DESC;
	unsigned int i;

	lcore_info(ln, info);
	info->page_size = PAGE_SIZE;
	info->tx_reg_off = dev->pos->soft ? 0x100 : (ln->tx_ring * 16) & ~PAGE_MASK;
	info->rx_reg_off = dev->pos->soft ? 0x200 : (ln->rx_ring * 16) & ~PAGE_MASK;
	/* device addresses are for a process that writes descriptors itself */
	for (i = 0; trusted && i < ln->tx_chunks; i++)
		info->tx_dma[i] = ops->slot_addr(ln, true, i * (ln->chunk_bytes / RDMANY_TB_FRAME));
	for (i = 0; trusted && i < ln->rx_chunks; i++)
		info->rx_dma[i] = ops->slot_addr(ln, false, i * (ln->chunk_bytes / RDMANY_TB_FRAME));
	for (i = 0; i < ARRAY_SIZE(ul->ent); i++) {
		struct rdmanyk_mmap_entry *e = ul->ent[i];
		u64 key;

		if (!e)
			continue;
		key = rdma_user_mmap_get_offset(&e->rdma_entry);
		switch (e->what) {
		case LCORE_MAP_STATUS:
			info->keys.status = key;
			break;
		case LCORE_MAP_TX_DESC:
			info->keys.tx_desc = key;
			break;
		case LCORE_MAP_RX_DESC:
			info->keys.rx_desc = key;
			break;
		case LCORE_MAP_TX_REGS:
			info->keys.tx_regs = key;
			break;
		case LCORE_MAP_RX_REGS:
			info->keys.rx_regs = key;
			break;
		case LCORE_MAP_TX_BUF:
			info->keys.tx_buf[e->chunk] = key;
			break;
		case LCORE_MAP_RX_BUF:
			info->keys.rx_buf[e->chunk] = key;
			break;
		}
	}
}

static int rdmanyk_cmd_claim(struct rdmanyk_ibdev *dev, struct rdmanyk_ucontext *uc, const struct rdmany_tb_claim *rq,
			 struct rdmany_tb_lane_info *info)
{
	struct rdmany_tb_lane_keys keys;
	struct rdmanyk_ulane *ul;
	unsigned int slot;
	bool adopted;
	int ret;

	for (slot = 0; slot < RDMANY_TB_MAX_LANES && uc->lanes[slot]; slot++)
		;
	if (slot == RDMANY_TB_MAX_LANES)
		return -ENOSPC;
	ul = kzalloc(sizeof(*ul), GFP_KERNEL);
	if (!ul)
		return -ENOMEM;
	ul->blank = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!ul->blank) {
		kfree(ul);
		return -ENOMEM;
	}
	ul->uc = uc;
	ul->pid = task_tgid_vnr(current);
	get_task_comm(ul->comm, current);
	ret = lcore_claim(dev->pos, rq, uc, false, &ul->ln, &adopted);
	if (ret) {
		if (ret == -EBUSY)
			lcore_log(dev->pos, "a claim of wire hops %u out %u in by %s[%d] was refused: held",
				rq->hop_out ?: RDMANY_TB_DEFAULT_HOP, rq->hop_in ?: RDMANY_TB_DEFAULT_HOP,
				ul->comm, ul->pid);
		__free_page(ul->blank);
		kfree(ul);
		return ret;
	}
	mutex_lock(&ul->ln->lock);
	ul->ln->front = ul;
	ul->ln->zap = rdmanyk_ibdev_zap;
	mutex_unlock(&ul->ln->lock);
	uc->lanes[slot] = ul;
	ret = rdmanyk_entries_add(ul, &keys);
	if (ret) {
		rdmanyk_ulane_release(uc, slot, NULL);	/* nothing of this context was posted on it */
		return ret;
	}
	rdmanyk_fill_info(dev, ul, info);
	info->adopted = adopted;
	lcore_log(dev->pos, "lane %u %s by %s[%d]: wire hops %u out %u in, rings %u/%u of %u", ul->ln->id,
		adopted ? "adopted" : "claimed", ul->comm, ul->pid, ul->ln->hop_out, ul->ln->hop_in,
		ul->ln->tx_ring, ul->ln->rx_ring, ul->ln->ring_size);
	return 0;
}

static bool rdmanyk_may_unlock(struct rdmanyk_ibdev *dev, u32 level)
{
	u32 iommu = dev->pos->ops->iommu(dev->pos);

	if (capable(CAP_SYS_RAWIO))
		return true;
	return dev->trust_max >= level &&
	       (iommu == RDMANY_TB_IOMMU_TRANSLATED || iommu == RDMANY_TB_IOMMU_SOFT);
}

/* The device address of `bytes` at `off` of a region, if they lie in one contiguous range. */
static u64 rdmanyk_pin_dma(struct rdmanyk_pin *pin, u64 off, u32 bytes)
{
	struct scatterlist *sg;
	u64 at = ib_umem_offset(pin->umem) + off, pos = 0;
	int i;

	for_each_sgtable_dma_sg(&pin->umem->sgt_append.sgt, sg, i) {
		u64 len = sg_dma_len(sg);

		if (at >= pos && at + bytes <= pos + len)
			return sg_dma_address(sg) + (at - pos);
		pos += len;
	}
	return 0;
}

static int rdmanyk_cmd_post_mem(struct rdmanyk_ibdev *dev, struct rdmanyk_ucontext *uc, struct lcore_lane *ln,
			    const struct rdmany_tb_post_mem *p)
{
	u64 addr[RDMANY_TB_POST_MAX];
	u32 word[RDMANY_TB_POST_MAX];
	bool tx = p->ring == RDMANY_TB_RING_TX;
	u32 i;

	if (!p->count || p->count > RDMANY_TB_POST_MAX || p->ring > RDMANY_TB_RING_RX)
		return -EINVAL;
	if (!dev->ibdev.dma_device)
		return -EOPNOTSUPP;	/* a software cable knows only its own buffers */
	for (i = 0; i < p->count; i++) {
		const struct rdmany_tb_post_mem_entry *e = &p->e[i];
		u32 bytes = RDMANY_TB_FRAME;
		struct rdmanyk_mr *mr;

		if (e->offset & 3)
			return -EINVAL;
		mr = rdmanyk_mr_own(dev, uc, e->lkey);
		if (!mr)
			return -EINVAL;
		/* a receive may be written to for a whole frame whatever the sender's length */
		if (!tx && !(mr->access & IB_ACCESS_LOCAL_WRITE))
			return -EACCES;
		if (tx && (e->word & RDMANY_TB_D_LEN_MASK))
			bytes = e->word & RDMANY_TB_D_LEN_MASK;
		if (e->offset > mr->length || bytes > mr->length - e->offset)
			return -EINVAL;
		addr[i] = rdmanyk_pin_dma(mr->pin, e->offset, bytes);
		if (!addr[i])
			return -EINVAL;
		word[i] = e->word;
	}
	return lcore_post_mem(ln, p->ring, p->count, addr, word);
}

static int rdmanyk_cmd_mr_segs(struct rdmanyk_ibdev *dev, struct rdmanyk_ucontext *uc, const struct rdmany_tb_mr_segs *rq,
			   struct rdmany_tb_mr_segs_resp *resp)
{
	struct rdmanyk_mr *mr = rdmanyk_mr_own(dev, uc, rq->lkey);
	struct scatterlist *sg;
	int i;

	if (!mr)
		return -EINVAL;
	/* device addresses are for a process that may write descriptors itself */
	if (!rdmanyk_may_unlock(dev, 1))
		return -EPERM;
	memset(resp, 0, sizeof(*resp));
	resp->iommu = dev->pos->ops->iommu(dev->pos);
	resp->kind = RDMANY_TB_MEM_PAGES;
	for_each_sgtable_dma_sg(&mr->pin->umem->sgt_append.sgt, sg, i) {
		if (resp->total >= rq->first && resp->count < RDMANY_TB_SEG_MAX) {
			resp->dma[resp->count] = sg_dma_address(sg);
			resp->len[resp->count] = sg_dma_len(sg);
			resp->count++;
		}
		resp->total++;
	}
	return 0;
}

static int UVERBS_HANDLER(RDMANY_TB_METHOD_CMD)(struct uverbs_attr_bundle *attrs)
{
	struct ib_ucontext *ibuc = ib_uverbs_get_ucontext(attrs);
	const struct rdmany_tb_cmd_hdr *hdr;
	struct rdmany_tb_lane_info *info = NULL;
	struct rdmanyk_ucontext *uc;
	struct rdmanyk_ibdev *dev;
	struct rdmanyk_ulane *ul = NULL;
	int len, ret;

	if (IS_ERR(ibuc))
		return PTR_ERR(ibuc);
	uc = to_ruc(ibuc);
	dev = to_rdev(ibuc->device);
	hdr = uverbs_attr_get_alloced_ptr(attrs, RDMANY_TB_ATTR_CMD_IN);
	len = uverbs_attr_get_len(attrs, RDMANY_TB_ATTR_CMD_IN);
	if (len < (int)sizeof(*hdr))
		return -EINVAL;

#define RDMANYK_NEED(type) do { if (len < (int)sizeof(type)) { ret = -EINVAL; goto out; } } while (0)

	mutex_lock(&uc->lock);
	if (hdr->cmd != RDMANY_TB_CMD_CLAIM && hdr->cmd != RDMANY_TB_CMD_MR_SEGS &&
	    hdr->cmd != RDMANY_TB_CMD_TEARDOWN && hdr->cmd != RDMANY_TB_CMD_UD_COUNTS) {
		ul = rdmanyk_ulane_find(uc, hdr->lane);
		ret = -ENOENT;
		if (!ul)
			goto out;
	}
	switch (hdr->cmd) {
	case RDMANY_TB_CMD_POST: {
		const struct rdmany_tb_post *p = (const void *)hdr;

		ret = -EINVAL;
		if (len < (int)offsetof(struct rdmany_tb_post, e) || p->count > RDMANY_TB_POST_MAX ||
		    len < (int)(offsetof(struct rdmany_tb_post, e) + p->count * sizeof(p->e[0])))
			break;
		ret = lcore_post(ul->ln, p->ring, p->count, p->e);
		break;
	}
	case RDMANY_TB_CMD_KICK: {
		const struct rdmany_tb_kick *k = (const void *)hdr;

		RDMANYK_NEED(*k);
		ret = lcore_kick(ul->ln, k->ring, k->index);
		break;
	}
	case RDMANY_TB_CMD_TOUCH: {
		const struct rdmany_tb_touch *t = (const void *)hdr;

		RDMANYK_NEED(*t);
		ret = lcore_touch(ul->ln, t->what);
		break;
	}
	case RDMANY_TB_CMD_POST_MEM: {
		const struct rdmany_tb_post_mem *p = (const void *)hdr;

		ret = -EINVAL;
		if (len < (int)offsetof(struct rdmany_tb_post_mem, e) || p->count > RDMANY_TB_POST_MAX ||
		    len < (int)(offsetof(struct rdmany_tb_post_mem, e) + p->count * sizeof(p->e[0])))
			break;
		ret = rdmanyk_cmd_post_mem(dev, uc, ul->ln, p);
		break;
	}
	case RDMANY_TB_CMD_CLAIM:
		RDMANYK_NEED(struct rdmany_tb_claim);
		info = kzalloc(sizeof(*info), GFP_KERNEL);
		ret = info ? rdmanyk_cmd_claim(dev, uc, (const void *)hdr, info) : -ENOMEM;
		break;
	case RDMANY_TB_CMD_START:
		ret = lcore_start(ul->ln);
		break;
	case RDMANY_TB_CMD_PATHS:
		ret = lcore_paths(ul->ln);
		break;
	case RDMANY_TB_CMD_UNLOCK: {
		const struct rdmany_tb_unlock *u = (const void *)hdr;
		u32 bit;

		RDMANYK_NEED(*u);
		ret = -EINVAL;
		if (u->key == RDMANY_TB_UNLOCK_DESC)
			bit = RDMANY_TB_UNLOCKED_DESC;
		else if (u->key == RDMANY_TB_UNLOCK_REGS)
			bit = RDMANY_TB_UNLOCKED_REGS;
		else
			break;
		ret = -EPERM;
		if (!rdmanyk_may_unlock(dev, bit == RDMANY_TB_UNLOCKED_DESC ? 1 : 2))
			break;
		ret = lcore_unlock(ul->ln, bit);
		if (ret)
			break;
		/* the read-only mappings the process has stay as they are: it maps again, writable */
		fallthrough;
	}
	case RDMANY_TB_CMD_HEARD:
	case RDMANY_TB_CMD_INFO:
		/* HEARD is struct rdmany_tb_heard: a shorter command is refused (never after UNLOCK's fall) */
		if (hdr->cmd == RDMANY_TB_CMD_HEARD) {
			RDMANYK_NEED(struct rdmany_tb_heard);
			lcore_heard_peer(ul->ln, ((const struct rdmany_tb_heard *)hdr)->peer);
		}
		info = kzalloc(sizeof(*info), GFP_KERNEL);
		ret = info ? 0 : -ENOMEM;
		if (info)
			rdmanyk_fill_info(dev, ul, info);
		break;
	case RDMANY_TB_CMD_RELEASE: {
		LIST_HEAD(hands);
		unsigned int i;

		/* the nodes first: a release that could not hand its context's regions over does not happen,
		 * and the lane stays as it is */
		ret = rdmanyk_hands_make(&uc->mrs, ul->ln, &hands);
		if (ret)
			break;
		for (i = 0; i < RDMANY_TB_MAX_LANES; i++)
			if (uc->lanes[i] == ul)
				rdmanyk_ulane_release(uc, i, &hands);
		rdmanyk_hands_free(&hands);
		break;
	}
	case RDMANY_TB_CMD_MR_SEGS: {
		struct rdmany_tb_mr_segs_resp *resp;

		RDMANYK_NEED(struct rdmany_tb_mr_segs);
		resp = kzalloc(sizeof(*resp), GFP_KERNEL);
		ret = resp ? rdmanyk_cmd_mr_segs(dev, uc, (const void *)hdr, resp) : -ENOMEM;
		if (!ret)
			ret = uverbs_copy_to(attrs, RDMANY_TB_ATTR_CMD_OUT, resp, sizeof(*resp));
		kfree(resp);
		break;
	}
	case RDMANY_TB_CMD_TEARDOWN: {
		const struct rdmany_tb_teardown *t = (const void *)hdr;

		RDMANYK_NEED(*t);
		ret = capable(CAP_SYS_ADMIN) ? lcore_teardown_parked(dev->pos, t->hop_out, t->hop_in) : -EPERM;
		break;
	}
	case RDMANY_TB_CMD_UD_COUNTS: {
		const struct rdmany_tb_ud_counts *c = (const void *)hdr;
		unsigned int i;

		RDMANYK_NEED(*c);
		/* what grew since this context's last report; a count that went back is not taken */
		for (i = 0; i < RDMANY_TB_UD_NCOUNTS; i++)
			if (c->count[i] > uc->ud_last[i]) {
				atomic64_add(c->count[i] - uc->ud_last[i], &dev->ud[i]);
				uc->ud_last[i] = c->count[i];
			}
		ret = 0;
		break;
	}
	default:
		ret = -EOPNOTSUPP;
	}
	if (!ret && info)
		ret = uverbs_copy_to(attrs, RDMANY_TB_ATTR_CMD_OUT, info, sizeof(*info));
out:
	mutex_unlock(&uc->lock);
	kfree(info);
	return ret;
#undef RDMANYK_NEED
}

DECLARE_UVERBS_NAMED_METHOD(
	RDMANY_TB_METHOD_CMD,
	UVERBS_ATTR_PTR_IN(RDMANY_TB_ATTR_CMD_IN, UVERBS_ATTR_MIN_SIZE(sizeof(struct rdmany_tb_cmd_hdr)),
			   UA_MANDATORY, UA_ALLOC_AND_COPY),
	UVERBS_ATTR_PTR_OUT(RDMANY_TB_ATTR_CMD_OUT, UVERBS_ATTR_MIN_SIZE(0), UA_OPTIONAL));

/* A completion queue lives in its process: the process alone knows when there is a reason to poll it, and
 * says so here. The handler is the uverbs layer's: it puts one event on the queue's completion channel, if
 * the queue was made with one. The layer holds the queue for reading for the length of the call, and the
 * handle is looked up among the caller's own objects. Nothing is kept here. */
static int UVERBS_HANDLER(RDMANY_TB_METHOD_CQ_EVENT)(struct uverbs_attr_bundle *attrs)
{
	struct ib_cq *cq = uverbs_attr_get_obj(attrs, RDMANY_TB_ATTR_CQ_EVENT_CQ);

	if (IS_ERR(cq))
		return PTR_ERR(cq);
	if (cq->comp_handler)
		cq->comp_handler(cq, cq->cq_context);
	return 0;
}

DECLARE_UVERBS_NAMED_METHOD(
	RDMANY_TB_METHOD_CQ_EVENT,
	UVERBS_ATTR_IDR(RDMANY_TB_ATTR_CQ_EVENT_CQ, UVERBS_OBJECT_CQ, UVERBS_ACCESS_READ, UA_MANDATORY));

/*
 * An asynchronous event of a queue pair or a shared receive queue: the process's engine saw it happen (the objects
 * live in the process), and the kernel delivers it as a card's driver would, through the object's own handler,
 * which the uverbs layer set to put it on the owning context's asynchronous descriptor with the user's handle (and
 * whose acknowledgement ibv_destroy_qp / ibv_destroy_srq then wait for). The handle is looked up among the caller's
 * own objects. What the kernel lets a process say, so that it cannot make up events of other kinds:
 *   LAST_WQE_REACHED                        a queue pair with a shared receive queue, whose record says the error
 *                                           state; once per entry into it
 *   QP_FATAL, QP_ACCESS_ERR, QP_REQ_ERR     a queue pair whose record says the error state; one of them once per
 *                                           entry into it (the affiliated error)
 *   SRQ_LIMIT_REACHED                       a shared receive queue whose limit is armed; the record's limit is
 *                                           disarmed in the same step, as the event disarms it
 * Anything else: -EINVAL. The record's state is the provider's to keep true (it moves a queue pair the engine failed
 * to the error state here first).
 */
static int rdmanyk_qp_event(struct ib_qp *ibqp, u32 type)
{
	struct rdmanyk_qp *qp = container_of(ibqp, struct rdmanyk_qp, ibqp);
	struct ib_event ev = { .device = ibqp->device, .element.qp = ibqp, .event = type };
	int ret = -EINVAL;

	spin_lock(&qp->lock);
	if (qp->state == IB_QPS_ERR) {
		switch (type) {
		case IB_EVENT_QP_LAST_WQE_REACHED:
			if (ibqp->srq && !qp->last_wqe_said) {
				qp->last_wqe_said = true;
				ret = 0;
			}
			break;
		case IB_EVENT_QP_FATAL:
		case IB_EVENT_QP_ACCESS_ERR:
		case IB_EVENT_QP_REQ_ERR:
			if (!qp->err_said) {
				qp->err_said = true;
				ret = 0;
			}
			break;
		default:
			break;
		}
	}
	spin_unlock(&qp->lock);
	if (!ret && ibqp->event_handler)
		ibqp->event_handler(&ev, ibqp->qp_context);
	return ret;
}

static int rdmanyk_srq_event(struct ib_srq *ibsrq, u32 type)
{
	struct rdmanyk_srq *srq = container_of(ibsrq, struct rdmanyk_srq, ibsrq);
	struct ib_event ev = { .device = ibsrq->device, .element.srq = ibsrq, .event = type };
	int ret = -EINVAL;

	spin_lock(&srq->lock);
	if (type == IB_EVENT_SRQ_LIMIT_REACHED && srq->limit) {
		srq->limit = 0;
		ret = 0;
	}
	spin_unlock(&srq->lock);
	if (!ret && ibsrq->event_handler)
		ibsrq->event_handler(&ev, ibsrq->srq_context);
	return ret;
}

static int UVERBS_HANDLER(RDMANY_TB_METHOD_OBJ_EVENT)(struct uverbs_attr_bundle *attrs)
{
	bool has_qp = uverbs_attr_is_valid(attrs, RDMANY_TB_ATTR_OBJ_EVENT_QP);
	bool has_srq = uverbs_attr_is_valid(attrs, RDMANY_TB_ATTR_OBJ_EVENT_SRQ);
	u32 type;
	int ret;

	if (has_qp == has_srq)
		return -EINVAL;
	ret = uverbs_copy_from(&type, attrs, RDMANY_TB_ATTR_OBJ_EVENT_TYPE);
	if (ret)
		return ret;
	if (has_qp) {
		struct ib_qp *qp = uverbs_attr_get_obj(attrs, RDMANY_TB_ATTR_OBJ_EVENT_QP);

		return IS_ERR(qp) ? PTR_ERR(qp) : rdmanyk_qp_event(qp, type);
	}
	{
		struct ib_srq *srq = uverbs_attr_get_obj(attrs, RDMANY_TB_ATTR_OBJ_EVENT_SRQ);

		return IS_ERR(srq) ? PTR_ERR(srq) : rdmanyk_srq_event(srq, type);
	}
}

DECLARE_UVERBS_NAMED_METHOD(
	RDMANY_TB_METHOD_OBJ_EVENT,
	UVERBS_ATTR_IDR(RDMANY_TB_ATTR_OBJ_EVENT_QP, UVERBS_OBJECT_QP, UVERBS_ACCESS_READ, UA_OPTIONAL),
	UVERBS_ATTR_IDR(RDMANY_TB_ATTR_OBJ_EVENT_SRQ, UVERBS_OBJECT_SRQ, UVERBS_ACCESS_READ, UA_OPTIONAL),
	UVERBS_ATTR_PTR_IN(RDMANY_TB_ATTR_OBJ_EVENT_TYPE, UVERBS_ATTR_TYPE(u32), UA_MANDATORY));

ADD_UVERBS_METHODS(rdmanyk_device_methods, UVERBS_OBJECT_DEVICE, &UVERBS_METHOD(RDMANY_TB_METHOD_CMD),
		   &UVERBS_METHOD(RDMANY_TB_METHOD_CQ_EVENT), &UVERBS_METHOD(RDMANY_TB_METHOD_OBJ_EVENT));

static const struct uapi_definition rdmanyk_uapi_defs[] = {
	UAPI_DEF_CHAIN_OBJ_TREE(UVERBS_OBJECT_DEVICE, &rdmanyk_device_methods),
	{},
};

/* ---- the context ---------------------------------------------------------------------- */

static int lcore_alloc_ucontext(struct ib_ucontext *ibuc, struct ib_udata *udata)
{
	struct rdmanyk_ucontext *uc = to_ruc(ibuc);
	struct rdmanyk_ibdev *dev = to_rdev(ibuc->device);
	struct lcore_pos *pos = dev->pos;
	struct rdmany_tb_alloc_ucontext_resp resp = { };

	/*
	 * The automatic reset empties the controller's RDMA devices before its unbind, which waits
	 * for every process that holds one open: a context made meanwhile would only hold it up
	 */
	if (lcore_pos_reset_closing(pos))
		return -ENETDOWN;
	/* the command carries no driver data: anything but zeros there is refused */
	if (udata->inlen && !ib_is_udata_cleared(udata, 0, udata->inlen))
		return -EINVAL;
	mutex_init(&uc->lock);
	INIT_LIST_HEAD(&uc->mrs);
	resp.abi = RDMANY_TB_UVERBS_ABI_VERSION;
	/* the interface says the rest (rdmany-abi.h): what depends on the position, and shared receive queues'
	 * events, which every module of it has */
	resp.features = RDMANY_TB_FEAT_OBJ_EVENT | (lcore_pos_keep_one(pos) ? RDMANY_TB_FEAT_KEEP_ONE : 0);
	resp.iommu = pos->ops->iommu(pos);
	resp.trust_max = rdmanyk_may_unlock(dev, 2) ? 2 : rdmanyk_may_unlock(dev, 1) ? 1 : 0;
	resp.ctrl_vendor = pos->ctrl_vendor;
	resp.ctrl_device = pos->ctrl_device;
	resp.peer_vendor = pos->peer_vendor;
	resp.peer_device = pos->peer_device;
	resp.link_speed = pos->link_speed;
	resp.link_width = pos->link_width;
	resp.max_hop_out = pos->max_hop_out;
	resp.max_hop_in = pos->max_hop_in;
	resp.ring_count = pos->ring_count;
	resp.route = pos->route;
	/*
	 * The position as it is when the context is made, and never sent again: a cable that
	 * comes or goes, a verdict on the host interface, and root's change of keep_paths (the
	 * attribute, refused while the position holds a lane) happen to the position after this.
	 * The port's state and the attributes say what is true now. RDMANY_TB_POS_KEEP_PATHS is
	 * the policy when the context was made; a lane's fate at its release follows the policy
	 * of that moment. RDMANY_TB_POS_SEND_FIRST is the position's policy, or R1's tie-break
	 * toward the host cabled now (linkcore.c): the end it chose is told it may send first, so that
	 * its process speaks first after a departure too, while the kernel holds the lane's first
	 * frame back until the tie-break's wait has passed (-EAGAIN, "not now").
	 */
	resp.flags = (pos->present ? RDMANY_TB_POS_PRESENT : 0) |
		     (READ_ONCE(pos->keep_paths) ? RDMANY_TB_POS_KEEP_PATHS : 0) |
		     (lcore_pos_send_first(pos) ? RDMANY_TB_POS_SEND_FIRST : 0) |
		     (pos->soft ? RDMANY_TB_POS_SOFT : 0) | (lcore_pos_stuck(pos) ? RDMANY_TB_POS_STUCK : 0);
	memcpy(resp.local_uuid, pos->local_uuid, 16);
	memcpy(resp.remote_uuid, pos->remote_uuid, 16);
	if (udata->outlen && ib_copy_to_udata(udata, &resp, min(sizeof(resp), udata->outlen)))
		return -EFAULT;
	atomic_inc(&dev->contexts);
	return 0;
}

static void rdmanyk_dealloc_ucontext(struct ib_ucontext *ibuc)
{
	struct rdmanyk_ucontext *uc = to_ruc(ibuc);
	unsigned int i;

	/* the last reference to the descriptor is gone, and with it every mapping; queue pairs and
	 * regions were destroyed before this by the framework, each region handed to the lanes it could
	 * be under at its deregistration */
	mutex_lock(&uc->lock);
	WARN_ON_ONCE(!list_empty(&uc->mrs));
	for (i = 0; i < RDMANY_TB_MAX_LANES; i++)
		rdmanyk_ulane_release(uc, i, NULL);
	mutex_unlock(&uc->lock);
	atomic_dec(&to_rdev(ibuc->device)->contexts);
}

/* ---- protection domains, completion queues, queue pairs: twins --------------------------- */

static int rdmanyk_alloc_pd(struct ib_pd *pd, struct ib_udata *udata)
{
	return udata ? 0 : -EOPNOTSUPP;
}

static int rdmanyk_dealloc_pd(struct ib_pd *pd, struct ib_udata *udata)
{
	return 0;
}

static int rdmanyk_create_cq(struct ib_cq *ibcq, const struct ib_cq_init_attr *attr,
			 struct uverbs_attr_bundle *attrs)
{
	if (!attrs)
		return -EOPNOTSUPP;	/* the queue lives in a process: there is none for the kernel */
	if (attr->flags || attr->cqe < 1 || attr->cqe > (1 << 20))
		return -EINVAL;
	ibcq->cqe = attr->cqe;
	return 0;
}

static int rdmanyk_destroy_cq(struct ib_cq *ibcq, struct ib_udata *udata)
{
	return 0;
}

/*
 * Address handles (the engine's design notes, section 24). The provider resolves the address to a link and carries
 * datagrams in the process; this twin checks the address and counts the handles, and nothing of the cable is
 * touched. The core has already checked the port and, for an address with a GRH, found the source GID in its cache
 * (an empty entry is refused there); the table is read again here, under its lock, since root may clear a designated
 * entry at any moment. A program that only probes which GIDs work (UCX makes one handle toward each of its own GIDs)
 * costs a record and nothing more. Kernel consumers get none (create_ah is not set): the device carries nothing of
 * theirs. Their operations are set apart from the device's main table (rdmanyk_ud_ops), added to it at registration.
 */
struct rdmanyk_ah {
	struct ib_ah ibah;
};

static int rdmanyk_create_ah(struct ib_ah *ibah, struct rdma_ah_init_attr *init, struct ib_udata *udata)
{
	struct rdmanyk_ibdev *dev = to_rdev(ibah->device);
	const struct rdma_ah_attr *a = init->ah_attr;
	int ret = 0;

	if (!udata)
		return -EOPNOTSUPP;
	if (rdma_ah_get_port_num(a) != 1)
		return -EINVAL;
	if (rdma_ah_get_ah_flags(a) & IB_AH_GRH) {
		const struct ib_global_route *grh = rdma_ah_read_grh(a);
		static const union ib_gid zero;

		if (grh->sgid_index >= RDMANY_TB_GID_TBL_LEN || !memcmp(&grh->dgid, &zero, sizeof(zero)))
			return -EINVAL;
		mutex_lock(&dev->gid_lock);
		if (!memcmp(&dev->gid[grh->sgid_index], &zero, sizeof(zero)))
			ret = -EINVAL;
		mutex_unlock(&dev->gid_lock);
		if (ret)
			return ret;
	}
	if (atomic_inc_return(&dev->ahs) > RDMANY_TB_MAX_AH) {
		atomic_dec(&dev->ahs);
		return -ENOMEM;
	}
	return 0;
}

static int rdmanyk_destroy_ah(struct ib_ah *ibah, u32 flags)
{
	atomic_dec(&to_rdev(ibah->device)->ahs);
	return 0;
}

/* The port's datagram counts (RDMANY_TB_CMD_UD_COUNTS): /sys/class/infiniband/<device>/ports/1/hw_counters/ and
 * `rdma statistic` show them. */
static const struct rdma_stat_desc rdmanyk_ud_stat_descs[RDMANY_TB_UD_NCOUNTS] = {
	[RDMANY_TB_UD_TX].name = "ud_tx",
	[RDMANY_TB_UD_TX_DROP].name = "ud_tx_drop",
	[RDMANY_TB_UD_RX].name = "ud_rx",
	[RDMANY_TB_UD_RX_DROP_NO_RECV].name = "ud_rx_drop_no_recv",
	[RDMANY_TB_UD_RX_DROP_QKEY].name = "ud_rx_drop_qkey",
	[RDMANY_TB_UD_RX_DROP_NO_QP].name = "ud_rx_drop_no_qp",
	[RDMANY_TB_UD_RX_DROP_OTHER].name = "ud_rx_drop_other",
};

static struct rdma_hw_stats *rdmanyk_alloc_hw_port_stats(struct ib_device *ibdev, u32 port)
{
	return rdma_alloc_hw_stats_struct(rdmanyk_ud_stat_descs, RDMANY_TB_UD_NCOUNTS, RDMA_HW_STATS_DEFAULT_LIFESPAN);
}

static int rdmanyk_get_hw_stats(struct ib_device *ibdev, struct rdma_hw_stats *stats, u32 port, int index)
{
	struct rdmanyk_ibdev *dev = to_rdev(ibdev);
	unsigned int i;

	for (i = 0; i < RDMANY_TB_UD_NCOUNTS; i++)
		stats->value[i] = atomic64_read(&dev->ud[i]);
	return RDMANY_TB_UD_NCOUNTS;
}

static const struct ib_device_ops rdmanyk_ud_ops = {
	.alloc_hw_port_stats = rdmanyk_alloc_hw_port_stats,
	.create_user_ah = rdmanyk_create_ah,
	.destroy_ah = rdmanyk_destroy_ah,
	.get_hw_stats = rdmanyk_get_hw_stats,

	INIT_RDMA_OBJ_SIZE(ib_ah, rdmanyk_ah, ibah),
};

/*
 * A number for a new queue pair: generation << RDMANY_TB_QPN_INDEX_BITS | index, the lowest free index from
 * 2 to 2^16 - 2 (1 is a host-level service's; 2^16 - 1 keeps 0xFFFFFF, the multicast number, out) and a
 * random generation other than the one last handed out at that index. The library addresses a queue pair's
 * slot by its index, and a peer's stale number never names the new queue pair. The number, or -ENOMEM.
 */
static int rdmanyk_qpn_take(struct rdmanyk_ibdev *dev)
{
	const unsigned long top = (1UL << RDMANY_TB_QPN_INDEX_BITS) - 1;
	const u32 gens = 1U << (24 - RDMANY_TB_QPN_INDEX_BITS);
	unsigned long idx;
	u32 g;

	mutex_lock(&dev->qpn_lock);
	idx = find_next_zero_bit(dev->qpn_used, top, 2);
	if (idx >= top) {
		mutex_unlock(&dev->qpn_lock);
		return -ENOMEM;
	}
	if (test_bit(idx, dev->qpn_genset)) {
		g = get_random_u32_below(gens - 1);
		if (g >= dev->qpn_gen[idx])
			g++;
	} else {
		g = get_random_u32_below(gens);
		__set_bit(idx, dev->qpn_genset);
	}
	dev->qpn_gen[idx] = g;
	__set_bit(idx, dev->qpn_used);
	mutex_unlock(&dev->qpn_lock);
	return (int)(g << RDMANY_TB_QPN_INDEX_BITS | idx);
}

static void rdmanyk_qpn_give(struct rdmanyk_ibdev *dev, u32 qpn)
{
	mutex_lock(&dev->qpn_lock);
	__clear_bit(qpn & ((1U << RDMANY_TB_QPN_INDEX_BITS) - 1), dev->qpn_used);
	mutex_unlock(&dev->qpn_lock);
}

static int rdmanyk_create_qp(struct ib_qp *ibqp, struct ib_qp_init_attr *init, struct ib_udata *udata)
{
	struct rdmanyk_qp *qp = container_of(ibqp, struct rdmanyk_qp, ibqp);
	struct rdmanyk_ibdev *dev = to_rdev(ibqp->device);
	struct rdmany_tb_create_qp_resp resp = { };
	struct rdmany_tb_create_qp ucmd = { };
	int qpn;

	if (!udata)
		return -EOPNOTSUPP;
	if (udata->inlen >= sizeof(ucmd) && ib_copy_from_udata(&ucmd, udata, sizeof(ucmd)))
		return -EFAULT;
	if (ucmd.reserved || ucmd.qpn > 0xFFFFFF)
		return -EINVAL;
	/*
	 * The device numbers queue pairs (interface 2): a number a process proposed would let two processes
	 * of the device hold equal indices and so share a peer's slots. Refused, with one line.
	 */
	if (ucmd.qpn) {
		pr_info_ratelimited("rdmany_tb: %s: a queue pair number proposed by %s[%d] was refused: this module "
				    "numbers queue pairs itself (interface %u)\n", dev->pos->where, current->comm,
				    task_pid_nr(current), RDMANY_TB_UVERBS_ABI_VERSION);
		return -EINVAL;
	}
	/* Unreliable connected, and reliable connected at its first stage (ordered, acknowledged,
	 * fail-stop: the provider's engine keeps that promise; nothing is sent again); and unreliable
	 * datagram (the provider carries datagrams as its links' own operations, section 24). The kernel
	 * only records the queue pair and checks its transitions. A shared receive queue serves the connected
	 * types only (section 23); a datagram queue pair with one is refused until the engine offers it. */
	if ((init->qp_type != IB_QPT_UC && init->qp_type != IB_QPT_RC && init->qp_type != IB_QPT_UD) ||
	    init->create_flags || (init->srq && init->qp_type == IB_QPT_UD))
		return -EOPNOTSUPP;
	/* with a shared receive queue the receive sizes are not the queue pair's (the core holds the queue for it) */
	if (init->srq)
		init->cap.max_recv_wr = init->cap.max_recv_sge = 0;
	if (init->cap.max_send_wr > RDMANY_TB_MAX_WR || init->cap.max_recv_wr > RDMANY_TB_MAX_WR ||
	    init->cap.max_send_sge > RDMANY_TB_MAX_SGE || init->cap.max_recv_sge > RDMANY_TB_MAX_SGE ||
	    init->cap.max_inline_data > RDMANY_TB_MAX_INLINE)
		return -EINVAL;
	/* the device's figure (max_qp) holds: past it, ENOMEM, as for a device out of queue pairs */
	if (atomic_inc_return(&dev->qps) > RDMANY_TB_MAX_QP) {
		atomic_dec(&dev->qps);
		return -ENOMEM;
	}
	qpn = rdmanyk_qpn_take(dev);
	if (qpn < 0) {
		atomic_dec(&dev->qps);
		return qpn;
	}
	qp->own_qpn = true;
	init->cap.max_inline_data = RDMANY_TB_MAX_INLINE;
	spin_lock_init(&qp->lock);
	qp->cap = init->cap;
	qp->sq_sig_all = init->sq_sig_type == IB_SIGNAL_ALL_WR;
	qp->state = IB_QPS_RESET;
	ibqp->qp_num = qpn;
	resp.qpn = qpn;
	resp.max_inline = RDMANY_TB_MAX_INLINE;
	if (udata->outlen && ib_copy_to_udata(udata, &resp, min(sizeof(resp), udata->outlen))) {
		if (qp->own_qpn)
			rdmanyk_qpn_give(dev, qpn);
		atomic_dec(&dev->qps);
		return -EFAULT;
	}
	return 0;
}

static int rdmanyk_modify_qp(struct ib_qp *ibqp, struct ib_qp_attr *attr, int mask, struct ib_udata *udata)
{
	struct rdmanyk_qp *qp = container_of(ibqp, struct rdmanyk_qp, ibqp);
	enum ib_qp_state cur, next;

	if (mask & ~IB_QP_ATTR_STANDARD_BITS)
		return -EOPNOTSUPP;
	cur = (mask & IB_QP_CUR_STATE) ? attr->cur_qp_state : READ_ONCE(qp->state);
	next = (mask & IB_QP_STATE) ? attr->qp_state : cur;
	if (cur != READ_ONCE(qp->state) || !ib_modify_qp_is_ok(cur, next, ibqp->qp_type, mask))
		return -EINVAL;
	if ((mask & IB_QP_PORT) && attr->port_num != 1)
		return -EINVAL;
	if (mask & IB_QP_PKEY_INDEX)
		qp->attr.pkey_index = attr->pkey_index;
	if (mask & IB_QP_PORT)
		qp->attr.port_num = attr->port_num;
	if (mask & IB_QP_QKEY)
		qp->attr.qkey = attr->qkey;	/* a datagram queue pair's; a controlled one was refused by the core */
	if (mask & IB_QP_ACCESS_FLAGS)
		qp->attr.qp_access_flags = attr->qp_access_flags;
	if (mask & IB_QP_PATH_MTU)
		qp->attr.path_mtu = attr->path_mtu;
	if (mask & IB_QP_DEST_QPN)
		qp->attr.dest_qp_num = attr->dest_qp_num;
	if (mask & IB_QP_RQ_PSN)
		qp->attr.rq_psn = attr->rq_psn;
	if (mask & IB_QP_SQ_PSN)
		qp->attr.sq_psn = attr->sq_psn;
	/* a reliable queue pair's timers and counts are accepted and reported back; the first stage of
	 * reliability does not use them (a lost frame ends the queue pair) */
	if (mask & IB_QP_TIMEOUT)
		qp->attr.timeout = attr->timeout;
	if (mask & IB_QP_RETRY_CNT)
		qp->attr.retry_cnt = attr->retry_cnt;
	if (mask & IB_QP_RNR_RETRY)
		qp->attr.rnr_retry = attr->rnr_retry;
	if (mask & IB_QP_MIN_RNR_TIMER)
		qp->attr.min_rnr_timer = attr->min_rnr_timer;
	if (mask & IB_QP_MAX_QP_RD_ATOMIC)
		qp->attr.max_rd_atomic = attr->max_rd_atomic;
	if (mask & IB_QP_MAX_DEST_RD_ATOMIC)
		qp->attr.max_dest_rd_atomic = attr->max_dest_rd_atomic;
	spin_lock(&qp->lock);
	qp->state = next;
	if (next != IB_QPS_ERR) {
		/* out of the error state (only to RESET): a next entry into it is said again */
		qp->err_said = false;
		qp->last_wqe_said = false;
	}
	spin_unlock(&qp->lock);
	return 0;
}

static int rdmanyk_query_qp(struct ib_qp *ibqp, struct ib_qp_attr *attr, int mask, struct ib_qp_init_attr *init)
{
	struct rdmanyk_qp *qp = container_of(ibqp, struct rdmanyk_qp, ibqp);

	memset(attr, 0, sizeof(*attr));
	memset(init, 0, sizeof(*init));
	attr->qp_state = qp->state;
	attr->cur_qp_state = qp->state;
	attr->pkey_index = qp->attr.pkey_index;
	attr->port_num = qp->attr.port_num;
	attr->qp_access_flags = qp->attr.qp_access_flags;
	attr->path_mtu = qp->attr.path_mtu;
	attr->qkey = qp->attr.qkey;
	attr->dest_qp_num = qp->attr.dest_qp_num;
	attr->rq_psn = qp->attr.rq_psn;
	attr->sq_psn = qp->attr.sq_psn;
	attr->timeout = qp->attr.timeout;
	attr->retry_cnt = qp->attr.retry_cnt;
	attr->rnr_retry = qp->attr.rnr_retry;
	attr->min_rnr_timer = qp->attr.min_rnr_timer;
	attr->max_rd_atomic = qp->attr.max_rd_atomic;
	attr->max_dest_rd_atomic = qp->attr.max_dest_rd_atomic;
	attr->cap = qp->cap;
	init->cap = qp->cap;
	init->qp_type = ibqp->qp_type;
	init->sq_sig_type = qp->sq_sig_all ? IB_SIGNAL_ALL_WR : IB_SIGNAL_REQ_WR;
	return 0;
}

static int rdmanyk_destroy_qp(struct ib_qp *ibqp, struct ib_udata *udata)
{
	struct rdmanyk_ibdev *dev = to_rdev(ibqp->device);

	if (container_of(ibqp, struct rdmanyk_qp, ibqp)->own_qpn)
		rdmanyk_qpn_give(dev, ibqp->qp_num);
	atomic_dec(&dev->qps);
	return 0;
}

/* Shared receive queues: records, as queue pairs are. The core refuses a destroy while queue pairs are attached (its
 * use count) and waits for the queue's events to be acknowledged. Basic queues only; no resize. */
static int rdmanyk_create_srq(struct ib_srq *ibsrq, struct ib_srq_init_attr *init, struct ib_udata *udata)
{
	struct rdmanyk_srq *srq = container_of(ibsrq, struct rdmanyk_srq, ibsrq);
	struct rdmanyk_ibdev *dev = to_rdev(ibsrq->device);

	if (!udata)
		return -EOPNOTSUPP;	/* the queue lives in a process: there is none for the kernel */
	if (udata->inlen && !ib_is_udata_cleared(udata, 0, udata->inlen))
		return -EINVAL;
	if (init->srq_type != IB_SRQT_BASIC)
		return -EOPNOTSUPP;
	if (!init->attr.max_wr || init->attr.max_wr > RDMANY_TB_MAX_WR || init->attr.max_sge > RDMANY_TB_MAX_SGE)
		return -EINVAL;
	if (atomic_inc_return(&dev->srqs) > RDMANY_TB_MAX_SRQ) {
		atomic_dec(&dev->srqs);
		return -ENOMEM;
	}
	spin_lock_init(&srq->lock);
	srq->max_wr = init->attr.max_wr;
	srq->max_sge = init->attr.max_sge ? init->attr.max_sge : 1;
	srq->limit = 0;			/* verbs ignores the limit at creation */
	init->attr.max_sge = srq->max_sge;
	init->attr.srq_limit = 0;
	return 0;
}

static int rdmanyk_modify_srq(struct ib_srq *ibsrq, struct ib_srq_attr *attr, enum ib_srq_attr_mask mask,
			  struct ib_udata *udata)
{
	struct rdmanyk_srq *srq = container_of(ibsrq, struct rdmanyk_srq, ibsrq);
	int ret = 0;

	if (mask & ~(IB_SRQ_MAX_WR | IB_SRQ_LIMIT))
		return -EOPNOTSUPP;
	if (mask & IB_SRQ_MAX_WR)
		return -EINVAL;		/* no resize */
	if (!(mask & IB_SRQ_LIMIT))
		return 0;
	spin_lock(&srq->lock);
	if (attr->srq_limit > srq->max_wr)
		ret = -EINVAL;
	else
		srq->limit = attr->srq_limit;
	spin_unlock(&srq->lock);
	return ret;
}

static int rdmanyk_query_srq(struct ib_srq *ibsrq, struct ib_srq_attr *attr)
{
	struct rdmanyk_srq *srq = container_of(ibsrq, struct rdmanyk_srq, ibsrq);

	spin_lock(&srq->lock);
	attr->max_wr = srq->max_wr;
	attr->max_sge = srq->max_sge;
	attr->srq_limit = srq->limit;
	spin_unlock(&srq->lock);
	return 0;
}

static int rdmanyk_destroy_srq(struct ib_srq *ibsrq, struct ib_udata *udata)
{
	atomic_dec(&to_rdev(ibsrq->device)->srqs);
	return 0;
}

/* ---- regions -------------------------------------------------------------------------- */

/*
 * The pages go, and their DMA mapping with them. A pin never outlives its position: what holds
 * it after the region's deregistration is a lane's orphan, given back at the latest when that
 * lane's rings stop (lcore_pos_destroy()).
 *
 * It may outlive the RDMA device, which the module's exit and an unbind unregister before the
 * position's end; unregistering frees the device once nothing holds its struct device
 * (dealloc_driver is set). ib_umem_release() reads the device (its DMA device, the host
 * interface's PCI function, which the position holds for its whole life; NULL on a software
 * cable), and nothing else of it that unregistering undoes: the pin holds a reference on the
 * device's struct device, dropped after the release, so that its memory stays until then. Not the
 * registration's count (ib_device_try_get()): unregistering waits for that one, and the pins go
 * after it. The last reference may go here, under the position's and the lane's locks or from
 * the slow work: the device's release takes none of this module's locks.
 */
static void rdmanyk_pin_put(struct rdmanyk_pin *pin)
{
	struct device *dev = pin->dev;

	if (!atomic_dec_and_test(&pin->refs))
		return;
	ib_umem_release(pin->umem);
	if (pin->high)
		atomic_dec(&pin->high->dma_high_mrs);
	kfree(pin);
	put_device(dev);
}

/* one of a region's mapped addresses is at or above 4 GiB: looked at once, when it is mapped */
static bool rdmanyk_umem_high(struct ib_umem *umem)
{
	struct scatterlist *sg;
	int i;

	for_each_sgtable_dma_sg(&umem->sgt_append.sgt, sg, i)
		if ((u64)sg_dma_address(sg) + sg_dma_len(sg) - 1 > U32_MAX)
			return true;
	return false;
}

static void rdmanyk_pin_orphan_release(struct lcore_orphan *o)
{
	rdmanyk_pin_put(container_of(o, struct rdmanyk_pin_ref, o)->pin);
}

/* A DMA handle argument exists from the kernel that added struct ib_dmah on (Kbuild's probe, RDMANYK_HAS_DMAH); this
 * device takes none. Before it (6.12, for example) the operation has no such argument. */
#ifdef RDMANYK_HAS_DMAH
static struct ib_mr *rdmanyk_reg_user_mr(struct ib_pd *pd, u64 start, u64 length, u64 virt, int access,
				     struct ib_dmah *dmah, struct ib_udata *udata)
#else
static struct ib_mr *rdmanyk_reg_user_mr(struct ib_pd *pd, u64 start, u64 length, u64 virt, int access,
				     struct ib_udata *udata)
#endif
{
	struct rdmanyk_ibdev *dev = to_rdev(pd->device);
	struct rdmanyk_ucontext *uc = rdma_udata_to_drv_context(udata, struct rdmanyk_ucontext, ibuc);
	struct rdmanyk_mr *mr;
	unsigned int i;
	u32 key;
	int ret;

#ifdef RDMANYK_HAS_DMAH
	if (dmah || !uc)
#else
	if (!uc)
#endif
		return ERR_PTR(-EOPNOTSUPP);
	if (!length || length > ((u64)rdmanyk_reg_max_mb << 20))
		return ERR_PTR(-EINVAL);
	if (access & IB_ACCESS_ON_DEMAND)
		return ERR_PTR(-EOPNOTSUPP);
	mr = kzalloc(sizeof(*mr), GFP_KERNEL);
	if (!mr)
		return ERR_PTR(-ENOMEM);
	mr->pin = kzalloc(sizeof(*mr->pin), GFP_KERNEL);
	if (!mr->pin) {
		kfree(mr);
		return ERR_PTR(-ENOMEM);
	}
#ifdef RDMANYK_HAS_UMEM_GET_VA
	mr->pin->umem = ib_umem_get_va(pd->device, start, length, access);
#else
	mr->pin->umem = ib_umem_get(pd->device, start, length, access);
#endif
	if (IS_ERR(mr->pin->umem)) {
		ret = PTR_ERR(mr->pin->umem);
		goto err_pin;
	}
	mr->pin->dev = get_device(&pd->device->dev);	/* until the pages go (rdmanyk_pin_put()) */
	atomic_set(&mr->pin->refs, 1);
	for (i = 0; i < RDMANY_TB_MAX_LANES; i++) {
		mr->pin->ref[i].pin = mr->pin;
		mr->pin->ref[i].o.release = rdmanyk_pin_orphan_release;
	}
	/* the provider's engine takes the kernel's key as its own (rdmanyk_key_new) */
	ret = rdmanyk_key_new(dev, &key);
	if (ret)
		goto err_umem;
	mr->uc = uc;
	mr->length = length;
	mr->access = access;
	mr->ibmr.lkey = key;
	mr->ibmr.rkey = key;
	/* on the context's list before any command can find it in the table (lcore_hand_regions()) */
	mutex_lock(&uc->lock);
	list_add_tail(&mr->node, &uc->mrs);
	mutex_unlock(&uc->lock);
	ret = xa_err(xa_store(&dev->mrs, rdmanyk_key_index(key), mr, GFP_KERNEL));
	if (ret) {
		mutex_lock(&uc->lock);
		list_del(&mr->node);
		mutex_unlock(&uc->lock);
		rdmanyk_key_free(dev, key);
		goto err_umem;
	}
	/* a software cable maps nothing for a controller (its addresses are the kernel's own) */
	if (!dev->pos->soft && rdmanyk_umem_high(mr->pin->umem)) {
		mr->pin->high = dev->pos;
		atomic_inc(&dev->pos->dma_high_mrs);
		rdmanyk_dma_high_say(dev->pos);
	}
	return &mr->ibmr;
err_umem:
	rdmanyk_pin_put(mr->pin);		/* the pages, and the device's reference */
	kfree(mr);
	return ERR_PTR(ret);
err_pin:
	kfree(mr->pin);
	kfree(mr);
	return ERR_PTR(ret);
}

static int rdmanyk_dereg_mr(struct ib_mr *ibmr, struct ib_udata *udata)
{
	struct rdmanyk_mr *mr = container_of(ibmr, struct rdmanyk_mr, ibmr);
	struct rdmanyk_ibdev *dev = to_rdev(ibmr->device);
	struct rdmanyk_ucontext *uc = mr->uc;
	unsigned int i;

	/* The order rdmanyk_mr_own() relies on: the key leaves the table under the table's lock first, then this
	 * context's uc->lock is taken before anything of the region is freed, so a command of this context
	 * that found the region has ended before the pages and the region go. */
	xa_erase(&dev->mrs, rdmanyk_key_index(ibmr->lkey));
	/* A descriptor of a running lane of this context may still point into the pages (a receive
	 * armed in place, a frame not yet sent): they stay pinned until that cannot be, whatever
	 * becomes of the process. */
	mutex_lock(&uc->lock);
	for (i = 0; i < RDMANY_TB_MAX_LANES; i++) {
		if (!uc->lanes[i])
			continue;
		atomic_inc(&mr->pin->refs);
		if (!lcore_orphan_add(uc->lanes[i]->ln, &mr->pin->ref[i].o))
			atomic_dec(&mr->pin->refs);
	}
	/* from here on a release of a lane of the context no longer hands this region over: it was
	 * handed to every lane the context holds just now, and to those it let go before */
	list_del(&mr->node);
	mutex_unlock(&uc->lock);
	rdmanyk_pin_put(mr->pin);
	rdmanyk_key_free(dev, ibmr->lkey);
	kfree(mr);
	return 0;
}

/* ---- attributes ----------------------------------------------------------------------- */

static const char *const rdmanyk_state_name[] = { "none", "setup", "rings", "quiet", "heard", "parked",
					      "stopped", "destroyed" };

static ssize_t lanes_show(struct device *d, struct device_attribute *a, char *buf)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	struct lcore_pos *pos = dev->pos;
	unsigned int delay = READ_ONCE(lcore_lost_teardown_ms);
	u64 now = lcore_env_now_ms();
	struct lcore_lane *ln;
	ssize_t n = 0;

	mutex_lock(&pos->lock);
	list_for_each_entry(ln, &pos->lanes, node) {
		struct rdmanyk_ulane *ul;

		mutex_lock(&ln->lock);
		ul = ln->front;
		n += sysfs_emit_at(buf, n, "lane %u hops %u/%u rings %u/%u size %u state %s%s tx_pending %u sunk %llu ",
				   ln->id, ln->hop_out, ln->hop_in, ln->tx_ring, ln->rx_ring, ln->ring_size,
				   rdmanyk_state_name[ln->state & 7], ln->lost ? " (peer lost)" : "",
				   lcore_tx_pending(ln), ln->status->sunk);
		n += sysfs_emit_at(buf, n, "orphans %u ", ln->norphans);
		if (ul)
			n += sysfs_emit_at(buf, n, "owner %s[%d] level %u", ul->comm, ul->pid,
					   ln->unlock & RDMANY_TB_UNLOCKED_REGS ? 2 :
					   ln->unlock & RDMANY_TB_UNLOCKED_DESC ? 1 : 0);
		else
			n += sysfs_emit_at(buf, n, "owner none");
		/* A lane its peer left: for how long its own host has been away (another host cabled in
		 * its place counts as away), or why it was not tied to it again, and, parked, when it
		 * will be torn down. An owned one waits for its owner to release it. */
		if (ln->lost) {
			bool own = pos->present && lcore_same_peer(ln);
			u64 gone = now - ln->lost_at;

			n += sysfs_emit_at(buf, n, " lost");
			if (!own)
				n += sysfs_emit_at(buf, n, " peer_gone_ms %llu%s", gone,
						   pos->present ? " another_host" : "");
			else if (!pos->revive)
				n += sysfs_emit_at(buf, n, " revive off");
			else if (ln->back_err)
				n += sysfs_emit_at(buf, n, " peer_back_err %d", ln->back_err);
			if (!ul && ln->state == RDMANY_TB_ST_PARKED && !(own && pos->revive)) {
				if (pos->drop_pending && delay)
					n += sysfs_emit_at(buf, n, " teardown_in_ms %llu", gone >= delay ? 0 : delay - gone);
				else
					n += sysfs_emit_at(buf, n, " teardown never");
			}
		}
		n += sysfs_emit_at(buf, n, "\n");
		mutex_unlock(&ln->lock);
	}
	mutex_unlock(&pos->lock);
	return n;
}
static DEVICE_ATTR_RO(lanes);

/*
 * One line per lane: the state of its transmit side (linkcore.c: lcore_stall_look()): "stalled",
 * transmit stalled toward a live peer (the verdict, with its kernel line); "waiting", waiting for
 * a peer with no receiver (no line); or "ok"; since how long it has been in that state's
 * candidate period (0 when ok), the transmit descriptors pending at the last look (0 from an
 * adoption until the next look), the stalls since the lane was made and how long the last one
 * that ended lasted (to within a look's period); the lane's end-to-end flow control as claimed
 * (bit 0: transmit ring, bit 1: receive ring); and the transmit and receive descriptors the
 * kernel has posted on the lane since it was made (its status page's counts: the posts of every
 * owner it had, an adopted lane's included, and none that a process wrote itself at a higher trust
 * level, nor the sink's). "none" when the position has no lane.
 */
static ssize_t stall_show(struct device *d, struct device_attribute *a, char *buf)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	struct lcore_pos *pos = dev->pos;
	u64 now = lcore_env_now_ms();
	struct lcore_lane *ln;
	ssize_t n = 0;

	mutex_lock(&pos->lock);
	list_for_each_entry(ln, &pos->lanes, node) {
		const char *state = "ok";
		unsigned long flags;
		u64 in = 0, tx_posted, rx_posted;

		mutex_lock(&ln->lock);
		if (ln->stalled || ln->stall_waiting) {
			state = ln->stalled ? "stalled" : "waiting";
			in = now - ln->stall_from;
		}
		/* counted under the bell (linkcore.c: lcore_ring_put()) */
		spin_lock_irqsave(&ln->bell, flags);
		tx_posted = ln->status->tx_posted;
		rx_posted = ln->status->rx_posted;
		spin_unlock_irqrestore(&ln->bell, flags);
		n += sysfs_emit_at(buf, n,
				   "lane %u state %s state_ms %llu pending %u stalls %u last_stall_ms %llu e2e %u tx_posted %llu rx_posted %llu\n",
				   ln->id, state, in, ln->stall_pending, ln->stalls,
				   ln->stall_last_ms, ln->e2e, tx_posted, rx_posted);
		mutex_unlock(&ln->lock);
	}
	mutex_unlock(&pos->lock);
	if (!n)
		n = sysfs_emit(buf, "none\n");
	return n;
}
static DEVICE_ATTR_RO(stall);

/*
 * One line per lane: the peer's last word on its receive ring, as an owner's provider passed it
 * with HEARD (linkcore.c: lcore_heard_peer()): 1, it keeps it across its processes, and a restart_tx at
 * this lane's next adoption is not made toward it; 0, it makes it anew, or nothing was said since
 * the peer's host came. "none" when the position has no lane.
 */
static ssize_t peer_keeps_rx_show(struct device *d, struct device_attribute *a, char *buf)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	struct lcore_pos *pos = dev->pos;
	struct lcore_lane *ln;
	ssize_t n = 0;

	mutex_lock(&pos->lock);
	list_for_each_entry(ln, &pos->lanes, node) {
		mutex_lock(&ln->lock);
		n += sysfs_emit_at(buf, n, "lane %u peer_keeps_rx %d\n", ln->id, ln->peer_keeps_rx);
		mutex_unlock(&ln->lock);
	}
	mutex_unlock(&pos->lock);
	if (!n)
		n = sysfs_emit(buf, "none\n");
	return n;
}
static DEVICE_ATTR_RO(peer_keeps_rx);

/*
 * DMA addresses at or above 4 GiB at this position: its lanes, how many of them have a ring or
 * buffer there (the back end says so when it makes a lane), and how many of the regions
 * registered through this device have a mapped address there now (counted when a region is
 * mapped and when its pages go, which may be after its deregistration while a lane can still
 * reach them).
 */
static ssize_t dma_show(struct device *d, struct device_attribute *a, char *buf)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	struct lcore_pos *pos = dev->pos;
	unsigned int lanes = 0, high = 0;
	struct lcore_lane *ln;

	mutex_lock(&pos->lock);
	list_for_each_entry(ln, &pos->lanes, node) {
		lanes++;
		if (ln->dma_high)
			high++;
	}
	mutex_unlock(&pos->lock);
	return sysfs_emit(buf, "lanes %u lanes_above_4g %u regions_above_4g %d\n", lanes, high,
			  atomic_read(&pos->dma_high_mrs));
}
static DEVICE_ATTR_RO(dma);

static ssize_t position_show(struct device *d, struct device_attribute *a, char *buf)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	struct lcore_pos *pos = dev->pos;
	static const char * const tbs[] = { "none", "first", "wait", "off" };
	const char *ctl = "none";
	bool keep;
	u8 peer[16];
	u64 dropped;
	u32 tb;

	tb = lcore_pos_tiebreak(pos);	/* takes the position's lock itself */
	mutex_lock(&pos->lock);
	keep = pos->keep_paths;		/* root may change it (keep_paths), under this lock */
	dropped = pos->lost_dropped;
	memcpy(peer, pos->remote_uuid, sizeof(peer));
	if (pos->ctl) {
		mutex_lock(&pos->ctl->lock);
		ctl = pos->ctl->stuck ? "stuck" : pos->ctl->suspect ? "suspect" : "ok";
		mutex_unlock(&pos->ctl->lock);
	}
	mutex_unlock(&pos->lock);
	/* controller: ok, suspect (deactivated over pending frames, watched until seen sending) or
	 * stuck (its transmit side has stopped: the log holds the recipe); tiebreak: R1's tie-break
	 * toward the host cabled now (linkcore.h: LCORE_TB_*), none where it does not apply */
	return sysfs_emit(buf, "%s present %d keep_paths %d send_first %d local %pUb peer %pUb drop_pending %d lost_dropped %llu revive %d controller %s tiebreak %s\n",
			  pos->where, pos->present, keep, pos->send_first, pos->local_uuid, peer,
			  pos->drop_pending, dropped, pos->revive, ctl, tb < 4 ? tbs[tb] : "?");
}
static DEVICE_ATTR_RO(position);

/* Software cables only (the attribute is absent elsewhere), for trials: "pull" makes both ends of
 * this device's cable see their peer go (nothing moves any more, transmit descriptors stay pending),
 * "plug" brings the peer back (each lane gets its paths again through the link core, and what was
 * pending leaves). Reading says "plugged" or "pulled". */
static ssize_t soft_cable_show(struct device *d, struct device_attribute *a, char *buf)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);

	if (!dev->pos->soft)
		return -EOPNOTSUPP;
	return sysfs_emit(buf, "%s\n",
			  soft_cable_plugged(container_of(dev->pos, struct soft_pos, pos)) ? "plugged" : "pulled");
}

static ssize_t soft_cable_store(struct device *d, struct device_attribute *a, const char *buf, size_t count)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	struct soft_pos *sp;

	if (!dev->pos->soft)
		return -EOPNOTSUPP;
	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	sp = container_of(dev->pos, struct soft_pos, pos);
	if (sysfs_streq(buf, "pull"))
		soft_cable_set(sp, false);
	else if (sysfs_streq(buf, "plug"))
		soft_cable_set(sp, true);
	else
		return -EINVAL;
	return count;
}
static DEVICE_ATTR_RW(soft_cable);

static ssize_t trust_max_show(struct device *d, struct device_attribute *a, char *buf)
{
	return sysfs_emit(buf, "%u\n", rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev)->trust_max);
}

static ssize_t trust_max_store(struct device *d, struct device_attribute *a, const char *buf, size_t count)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	unsigned int v;

	if (kstrtouint(buf, 0, &v) || v > 2)
		return -EINVAL;
	dev->trust_max = v;
	return count;
}
static DEVICE_ATTR_RW(trust_max);

/*
 * The position's policy keep_paths (a drained lane outlives its owner): 0 or 1. Root may change
 * it while the position holds no lane (-EBUSY otherwise); the module parameter is the default of
 * a new position only.
 */
static ssize_t keep_paths_show(struct device *d, struct device_attribute *a, char *buf)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(dev->pos->keep_paths));
}

static ssize_t keep_paths_store(struct device *d, struct device_attribute *a, const char *buf,
				size_t count)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	int ret;

	if (sysfs_streq(buf, "0"))
		ret = lcore_pos_set_keep_paths(dev->pos, false);
	else if (sysfs_streq(buf, "1"))
		ret = lcore_pos_set_keep_paths(dev->pos, true);
	else
		return -EINVAL;
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(keep_paths);

/*
 * The position's policy restart_tx (linkcore.c: lcore_tx_renew()): 0 or 1, by controller when the
 * position is made (1 on AMD's routers). Root may change it at any time: it is read at each
 * adoption. The module parameter restart_tx, when it is not "auto", decides at every position
 * instead.
 */
static ssize_t restart_tx_show(struct device *d, struct device_attribute *a, char *buf)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(dev->pos->restart_tx));
}

static ssize_t restart_tx_store(struct device *d, struct device_attribute *a, const char *buf,
				size_t count)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);

	if (sysfs_streq(buf, "0"))
		lcore_pos_set_restart_tx(dev->pos, false);
	else if (sysfs_streq(buf, "1"))
		lcore_pos_set_restart_tx(dev->pos, true);
	else
		return -EINVAL;
	return count;
}
static DEVICE_ATTR_RW(restart_tx);

/*
 * The position's policy keep_one (linkcore.c: lcore_release()): 0 or 1, by controller when the position
 * is made (1 on AMD's routers). Root may change it at any time: it is read at each release. The
 * module parameter keep_one, when it is not "auto", decides at every position instead; neither
 * does anything where drained lanes are not kept (keep_paths 0).
 */
static ssize_t keep_one_show(struct device *d, struct device_attribute *a, char *buf)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(dev->pos->keep_one));
}

static ssize_t keep_one_store(struct device *d, struct device_attribute *a, const char *buf,
			      size_t count)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);

	if (sysfs_streq(buf, "0"))
		lcore_pos_set_keep_one(dev->pos, false);
	else if (sysfs_streq(buf, "1"))
		lcore_pos_set_keep_one(dev->pos, true);
	else
		return -EINVAL;
	return count;
}
static DEVICE_ATTR_RW(keep_one);

/*
 * The position's policy lanes_max (linkcore.c: lcore_claim()): the most lanes it holds at once, 0 for no
 * cap, which is what every controller starts with. Root may change it at any
 * time: it is read at each claim, and lanes already made stay. The module parameter lanes_max,
 * when it is not -1, decides at every position instead.
 */
static ssize_t lanes_max_show(struct device *d, struct device_attribute *a, char *buf)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(dev->pos->lanes_max));
}

static ssize_t lanes_max_store(struct device *d, struct device_attribute *a, const char *buf,
			       size_t count)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	unsigned int n;

	if (kstrtouint(buf, 0, &n) || n > RDMANY_TB_MAX_LANES)
		return -EINVAL;
	lcore_pos_set_lanes_max(dev->pos, n);
	return count;
}
static DEVICE_ATTR_RW(lanes_max);

/*
 * The position's policy for the automatic reset of its host interface (linkcore.c, "the automatic
 * reset"): "0" off, "1" asked for (one kernel line and a uevent on this device), "2" run by the
 * module, each set by root from then on; "auto": the rule (0, or by what the host interface
 * carries where that decides: linkcore.c, lcore_ctl_carry()); the module parameter auto_reset when the
 * position was made. "clear": the host interface's mark, left by a failed attempt or by a reading
 * within the rate limit, is cleared (-EBUSY while a request is handled). Root only. Read: the policy,
 * then the host interface's state (idle, asked, users, back, control_watch, light, clear), its mark,
 * the time since its last reset began, whether the policy was set or is the default, and where the
 * default goes by what the host interface carries, its count of device routers (unknown: not counted
 * yet). The line's first character is the policy's digit, and stays so: the bench's scripts read it
 * with head -c1.
 */
static ssize_t auto_reset_show(struct device *d, struct device_attribute *a, char *buf)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	struct lcore_reset_info i;
	char since[24], carry[48];

	lcore_pos_reset_info(dev->pos, &i);
	if (i.reset_ever)
		snprintf(since, sizeof(since), "%llu", i.since_reset_ms);
	else
		snprintf(since, sizeof(since), "none");
	if (!i.set && i.carry >= 0)
		snprintf(carry, sizeof(carry), " device_routers %d", i.carry);
	else if (!i.set && READ_ONCE(dev->pos->ctl) && READ_ONCE(dev->pos->ctl->by_carry))
		snprintf(carry, sizeof(carry), " device_routers unknown");
	else
		carry[0] = 0;
	return sysfs_emit(buf, "%u state %s mark %d since_reset_ms %s policy %s%s\n", i.level, i.state,
			  i.mark, since, i.set ? "set" : "default", carry);
}

static ssize_t auto_reset_store(struct device *d, struct device_attribute *a, const char *buf,
				size_t count)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	int ret = 0;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (sysfs_streq(buf, "0"))
		ret = lcore_pos_set_auto_reset(dev->pos, 0);
	else if (sysfs_streq(buf, "1"))
		ret = lcore_pos_set_auto_reset(dev->pos, 1);
	else if (sysfs_streq(buf, "2"))
		ret = lcore_pos_set_auto_reset(dev->pos, 2);
	else if (sysfs_streq(buf, "auto"))
		lcore_pos_auto_reset_default(dev->pos);
	else if (sysfs_streq(buf, "clear"))
		ret = lcore_pos_reset_clear(dev->pos);
	else
		return -EINVAL;
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(auto_reset);

/*
 * Root's designations, one at a time: the position's copy (kept across the device's end) and the device's table
 * change together, so that two writers cannot leave them different. Taken alone, nothing under it but pos->lock (in
 * lcore_pos_designate()) and the table's gid_lock, one after the other.
 */
static DEFINE_MUTEX(rdmanyk_designate_lock);

/* "<index> <IPv4 address>": the address that stands for this cable in GID entry 1 to 3, as
 * ::ffff:a.b.c.d; "<index> none" clears it (an all-zero entry until the device is made anew, when entry 1 is the
 * synthetic address again, as on a device never designated). Kept on the position (a host interface and a route),
 * not on the host cabled there: a device made anew for it after a reset of its host interface has it again
 * (rdmanyk_gids_restore()), whatever host is then cabled at that position */
static ssize_t designated_store(struct device *d, struct device_attribute *a, const char *buf, size_t count)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	struct ib_event ev = { .device = &dev->ibdev, .event = IB_EVENT_GID_CHANGE, .element.port_num = 1 };
	unsigned int idx, b[4];
	union ib_gid gid = { };
	char word[8];
	bool none = false;
	int end = 0, ret;

	if (sscanf(buf, "%u %u.%u.%u.%u %n", &idx, &b[0], &b[1], &b[2], &b[3], &end) == 5 &&
	    end > 0 && !buf[end]) {
		if (b[0] > 255 || b[1] > 255 || b[2] > 255 || b[3] > 255)
			return -EINVAL;
		gid.raw[10] = 0xff;
		gid.raw[11] = 0xff;
		gid.raw[12] = b[0];
		gid.raw[13] = b[1];
		gid.raw[14] = b[2];
		gid.raw[15] = b[3];
	} else if (sscanf(buf, "%u %7s %n", &idx, word, &end) == 2 &&
		   !strcmp(word, "none") && end > 0 && !buf[end]) {
		none = true;
	} else {
		return -EINVAL;
	}
	if (idx < 1 || idx >= RDMANY_TB_GID_TBL_LEN)
		return -EINVAL;
	mutex_lock(&rdmanyk_designate_lock);
	ret = lcore_pos_designate(dev->pos, idx, none ? NULL : gid.raw);
	if (!ret) {
		mutex_lock(&dev->gid_lock);
		dev->gid[idx] = gid;
		mutex_unlock(&dev->gid_lock);
	}
	mutex_unlock(&rdmanyk_designate_lock);
	if (ret)
		return ret;
	ib_dispatch_event(&ev);
	return count;
}

static ssize_t designated_show(struct device *d, struct device_attribute *a, char *buf)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(d, struct rdmanyk_ibdev, ibdev);
	ssize_t n = 0;
	int i;

	mutex_lock(&dev->gid_lock);
	for (i = 0; i < RDMANY_TB_GID_TBL_LEN; i++)
		n += sysfs_emit_at(buf, n, "%d %pI6\n", i, dev->gid[i].raw);
	mutex_unlock(&dev->gid_lock);
	return n;
}
static DEVICE_ATTR_RW(designated);

static struct attribute *rdmanyk_dev_attrs[] = {
	&dev_attr_lanes.attr,
	&dev_attr_stall.attr,
	&dev_attr_peer_keeps_rx.attr,
	&dev_attr_dma.attr,
	&dev_attr_soft_cable.attr,
	&dev_attr_position.attr,
	&dev_attr_trust_max.attr,
	&dev_attr_keep_paths.attr,
	&dev_attr_restart_tx.attr,
	&dev_attr_keep_one.attr,
	&dev_attr_lanes_max.attr,
	&dev_attr_auto_reset.attr,
	&dev_attr_designated.attr,
	NULL,
};

static umode_t rdmanyk_dev_attr_visible(struct kobject *kobj, struct attribute *attr, int n)
{
	struct rdmanyk_ibdev *dev = rdma_device_to_drv_device(kobj_to_dev(kobj), struct rdmanyk_ibdev, ibdev);

	if (attr == &dev_attr_soft_cable.attr && !dev->pos->soft)
		return 0;
	return attr->mode;
}

static const struct attribute_group rdmanyk_dev_group = {
	.attrs = rdmanyk_dev_attrs,
	.is_visible = rdmanyk_dev_attr_visible,
};

/* The device's parent: a small device of ours that carries the modalias the
 * provider matches on (a match by name is discouraged by rdma-core, and a
 * parent that is not a PCI function keeps its renaming rule away). */
static ssize_t modalias_show(struct device *d, struct device_attribute *a, char *buf)
{
	return sysfs_emit(buf, "rdmany:tb\n");
}
static DEVICE_ATTR_RO(modalias);

static struct attribute *rdmanyk_parent_attrs[] = {
	&dev_attr_modalias.attr,
	NULL,
};
ATTRIBUTE_GROUPS(rdmanyk_parent);

static void rdmanyk_parent_release(struct device *d)
{
	kfree(container_of(d, struct rdmanyk_parent, dev));
}

/* ---- the device ----------------------------------------------------------------------- */

/*
 * A position's RDMA device as its port events see it (pos->front): published once the device is
 * registered, withdrawn before it is unregistered, under this lock, which an event holds while it
 * reads the pointer and hands the event over. ib_dispatch_event() only queues the event's work on
 * the RDMA core's queue (an allocation with GFP_ATOMIC), and unregistering flushes that queue
 * (ib_cache_cleanup_one()) before the device can go: an event that read the pointer has been
 * queued by the time the pointer is withdrawn, and its work has run before the device's memory or
 * its position's state can go. The events come from any position of the controller (a verdict,
 * from that position's slow work, under the controller's lock), from a position's peer coming or
 * going, and from a position's end. Nothing is taken under this lock.
 */
static DEFINE_SPINLOCK(rdmanyk_front_lock);

void lcore_env_port_event(struct lcore_pos *pos, bool up)
{
	struct ib_event ev = { .event = up ? IB_EVENT_PORT_ACTIVE : IB_EVENT_PORT_ERR, .element.port_num = 1 };
	struct rdmanyk_ibdev *dev;

	spin_lock(&rdmanyk_front_lock);
	dev = pos->front;
	if (dev) {
		ev.device = &dev->ibdev;
		ib_dispatch_event(&ev);
	}
	spin_unlock(&rdmanyk_front_lock);
}

/* the automatic reset: the users it awaits before an unbind, the contexts of the device */
unsigned int lcore_env_users(struct lcore_pos *pos)
{
	struct rdmanyk_ibdev *dev;
	unsigned int n = 0;

	spin_lock(&rdmanyk_front_lock);
	dev = pos->front;
	if (dev)
		n = atomic_read(&dev->contexts);
	spin_unlock(&rdmanyk_front_lock);
	return n;
}

/*
 * Policy 1: the request for a reset, as a change event of the position's RDMA device, for a helper
 * (a udev rule) to act on: RDMANY_RESET_REQUEST=<PCI function>, RDMANY_RESET_READING=<reading>. The
 * device is held by a reference while the event goes out, without the lock (it sleeps).
 */
bool lcore_env_reset_uevent(struct lcore_pos *pos, const char *function, const char *reading,
			  char *name, size_t len)
{
	char req[64], why[48], *envp[3];
	struct rdmanyk_ibdev *dev;
	struct device *d = NULL;

	spin_lock(&rdmanyk_front_lock);
	dev = pos->front;
	if (dev)
		d = get_device(&dev->ibdev.dev);
	spin_unlock(&rdmanyk_front_lock);
	if (!d)
		return false;
	snprintf(req, sizeof(req), "RDMANY_RESET_REQUEST=%s", function);
	snprintf(why, sizeof(why), "RDMANY_RESET_READING=%s", reading);
	snprintf(name, len, "%s", dev_name(d));
	envp[0] = req;
	envp[1] = why;
	envp[2] = NULL;
	kobject_uevent_env(&d->kobj, KOBJ_CHANGE, envp);
	put_device(d);
	return true;
}

/* The queue pair numbers' tables: by dealloc_driver once the device's operations are set, by
 * rdmanyk_ibdev_add's own unwinding before. */
static void rdmanyk_qpn_free(struct rdmanyk_ibdev *dev)
{
	bitmap_free(dev->qpn_used);
	bitmap_free(dev->qpn_genset);
	kvfree(dev->qpn_gen);
	dev->qpn_used = dev->qpn_genset = NULL;
	dev->qpn_gen = NULL;
}

static void rdmanyk_dealloc_driver(struct ib_device *ibdev)
{
	struct rdmanyk_ibdev *dev = to_rdev(ibdev);

	xa_destroy(&dev->mrs);
	rdmanyk_qpn_free(dev);
	if (dev->parent)
		device_unregister(&dev->parent->dev);
}

static const struct ib_device_ops rdmanyk_dev_ops = {
	.owner = THIS_MODULE,
	.driver_id = RDMA_DRIVER_UNKNOWN,
	.uverbs_abi_ver = RDMANY_TB_UVERBS_ABI_VERSION,
	.uverbs_no_driver_id_binding = 1,

	.alloc_pd = rdmanyk_alloc_pd,
	.alloc_ucontext = lcore_alloc_ucontext,
	.create_cq = rdmanyk_create_cq,
	.create_qp = rdmanyk_create_qp,
	.create_srq = rdmanyk_create_srq,
	.dealloc_driver = rdmanyk_dealloc_driver,
	.dealloc_pd = rdmanyk_dealloc_pd,
	.dealloc_ucontext = rdmanyk_dealloc_ucontext,
	.dereg_mr = rdmanyk_dereg_mr,
	.destroy_cq = rdmanyk_destroy_cq,
	.destroy_qp = rdmanyk_destroy_qp,
	.destroy_srq = rdmanyk_destroy_srq,
	.device_group = &rdmanyk_dev_group,
	.get_dev_fw_str = rdmanyk_fw_str,
	.get_port_immutable = rdmanyk_port_immutable,
	.mmap = rdmanyk_mmap,
	.mmap_free = rdmanyk_mmap_free,
	.modify_qp = rdmanyk_modify_qp,
	.modify_srq = rdmanyk_modify_srq,
	.query_device = rdmanyk_query_device,
	.query_gid = rdmanyk_query_gid,
	.query_pkey = rdmanyk_query_pkey,
	.query_port = rdmanyk_query_port,
	.query_qp = rdmanyk_query_qp,
	.query_srq = rdmanyk_query_srq,
	.reg_user_mr = rdmanyk_reg_user_mr,
	/* No post_send, post_recv, poll_cq, req_notify_cq or get_dma_mr, on purpose: the device is
	 * then closed to the kernel's own consumers. */

	INIT_RDMA_OBJ_SIZE(ib_cq, rdmanyk_cq, ibcq),
	INIT_RDMA_OBJ_SIZE(ib_pd, rdmanyk_pd, ibpd),
	INIT_RDMA_OBJ_SIZE(ib_qp, rdmanyk_qp, ibqp),
	INIT_RDMA_OBJ_SIZE(ib_srq, rdmanyk_srq, ibsrq),
	INIT_RDMA_OBJ_SIZE(ib_ucontext, rdmanyk_ucontext, ibuc),
};

/* a Thunderbolt position's registration under one name (main.c: rdmanyk_tb_devname_place()) */
struct rdmanyk_reg {
	struct ib_device *ibdev;
	struct device *dma_dev;
	const struct lcore_pos *pos;
};

/*
 * -ENFILE: the name is taken. The RDMA core's assign_name() says so before any other step of the registration and
 * leaves nothing behind but the name it set, so the same device may be registered again under another name. The
 * node GUID goes with the name tried (main.c, rdmanyk_ids).
 */
static int rdmanyk_reg_try(void *ctx, const char *name)
{
	struct rdmanyk_reg *r = ctx;

	r->ibdev->node_guid = (__force __be64)rdmanyk_pos_node_guid(r->pos, name);
	return ib_register_device(r->ibdev, name, r->dma_dev);
}

int rdmanyk_ibdev_add(struct lcore_pos *pos)
{
	struct device *dma_dev = pos->ops->dma_dev(pos);
	struct rdmanyk_ibdev *dev;
	int ret;

	dev = ib_alloc_device(rdmanyk_ibdev, ibdev);
	if (!dev)
		return -ENOMEM;
	dev->pos = pos;
	dev->trust_max = rdmanyk_trust_default;
	mutex_init(&dev->gid_lock);
	mutex_init(&dev->qpn_lock);
	atomic_set(&dev->nkeys, 0);
	xa_init(&dev->mrs);
	rdmanyk_gids_init(dev);
	rdmanyk_gids_restore(dev);
	dev->qpn_used = bitmap_zalloc(1U << RDMANY_TB_QPN_INDEX_BITS, GFP_KERNEL);
	dev->qpn_genset = bitmap_zalloc(1U << RDMANY_TB_QPN_INDEX_BITS, GFP_KERNEL);
	dev->qpn_gen = kvzalloc(1U << RDMANY_TB_QPN_INDEX_BITS, GFP_KERNEL);
	if (!dev->qpn_used || !dev->qpn_genset || !dev->qpn_gen) {
		rdmanyk_qpn_free(dev);			/* (no operations yet: no dealloc_driver) */
		ib_dealloc_device(&dev->ibdev);
		return -ENOMEM;
	}

	dev->parent = kzalloc(sizeof(*dev->parent), GFP_KERNEL);
	if (!dev->parent) {
		rdmanyk_qpn_free(dev);
		ib_dealloc_device(&dev->ibdev);
		return -ENOMEM;
	}
	device_initialize(&dev->parent->dev);
	dev->parent->dev.parent = dma_dev;
	dev->parent->dev.release = rdmanyk_parent_release;
	dev->parent->dev.groups = rdmanyk_parent_groups;
	dev_set_name(&dev->parent->dev, "rdmany_tb.%u", pos->index);
	ret = device_add(&dev->parent->dev);
	if (ret) {
		put_device(&dev->parent->dev);
		dev->parent = NULL;
		rdmanyk_qpn_free(dev);
		ib_dealloc_device(&dev->ibdev);
		return ret;
	}

	dev->ibdev.node_type = RDMA_NODE_UNSPECIFIED;
	dev->ibdev.phys_port_cnt = 1;
	dev->ibdev.num_comp_vectors = 1;
	dev->ibdev.dev.parent = &dev->parent->dev;
	dev->ibdev.driver_def = rdmanyk_uapi_defs;
	ib_set_device_ops(&dev->ibdev, &rdmanyk_dev_ops);
	ib_set_device_ops(&dev->ibdev, &rdmanyk_ud_ops);
	if (pos->soft) {
		/* the device's own node GUID: the load's host value and the position (main.c, rdmanyk_ids) */
		dev->ibdev.node_guid = (__force __be64)rdmanyk_pos_node_guid(pos, NULL);
		ret = ib_register_device(&dev->ibdev, rdmanyk_soft_devname(), dma_dev);
	} else {
		/* by its host interface's rank and its adapter, never by the order of the peers (main.c); the node GUID
		 * with the name (rdmanyk_reg_try) */
		struct rdmanyk_reg reg = { .ibdev = &dev->ibdev, .dma_dev = dma_dev, .pos = pos };

		ret = rdmanyk_tb_devname_place(dma_dev, pos->route, rdmanyk_reg_try, &reg);
	}
	if (ret) {
		/* dealloc_driver is set: it undoes the parent */
		ib_dealloc_device(&dev->ibdev);
		return ret;
	}
	/*
	 * Port events reach it from here on, not before: an event on a device the RDMA core has not
	 * set up yet, or that a failed registration frees, would be handled on what is not there.
	 * One that falls during the registration is not delivered; the port's state is reported
	 * whenever it is asked for (rdmanyk_query_port()).
	 */
	spin_lock(&rdmanyk_front_lock);
	pos->front = dev;
	spin_unlock(&rdmanyk_front_lock);
	lcore_log(pos, "RDMA device %s", dev_name(&dev->ibdev.dev));
	return 0;
}

void rdmanyk_ibdev_del(struct lcore_pos *pos)
{
	struct rdmanyk_ibdev *dev;

	spin_lock(&rdmanyk_front_lock);
	dev = pos->front;
	pos->front = NULL;		/* no port event reaches it from here on */
	spin_unlock(&rdmanyk_front_lock);
	if (!dev)
		return;
	/* with dealloc_driver set, unregistering also frees the device once nothing holds it */
	ib_unregister_device(&dev->ibdev);
}
