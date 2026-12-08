/* SPDX-License-Identifier: GPL-2.0 OR Linux-OpenIB */
/*
 * rdmany_tb_priv.h - private declarations of the Mac kernel extension
 * rdmany_tb (bundle rdmany_tb.kext, interface 4), shared by its two C++
 * files:
 *   rdmany_tb.cpp  the services (one per cable and channel), kernel-mediated
 *                  mode over the Thunderbolt family's commands, the user
 *                  client, the link core's environment, the module's start
 *                  and stop;
 *   hw_mac.cpp     ring mode: the link core's hardware functions (struct
 *                  lcore_hw_ops, linkcore.h) over the family's queues and paths,
 *                  with the kernel's own view of the two rings.
 *
 * Locks. Nothing in this extension runs in interrupt context, and every lock
 * below may sleep: the link core's locks (position, lane, controller, and the
 * lane's "bell", which the shim serves with the same blocking lock as the
 * others: kshim.h), the back end's rtbm_hw.lock (the same kind), and the
 * IOLocks. Order (a lock may be taken while holding those before it, never
 * the reverse):
 *   the client's fLock (one external method of a client at a time)
 *   fClaimLock (one ring-mode claim at a time); held across the claim's calls
 *     into the family (path activation); the termination thread never takes it
 *   the link core's locks: position, lane, controller; the lane's bell after
 *     the lane's lock; then rtbm_hw.lock (the lock of the register accesses
 *     and of the back end's flag `gone`; held only for a few loads or stores
 *     and never across a call into the family)
 *   fMapLock (the owner's map table and fOwner): taken alone or inside the
 *     link core's locks; held across the system's mapping calls
 *     (createMappingInTask, unmap) and, in MAP, around rtbm_hw_is_gone (so
 *     rtbm_hw.lock nests inside it); never across a call into the family, and
 *     no core lock and no gate is taken while it is held
 *   fJanLock (the janitor's deadline and arming): a leaf
 *   fPubLock (the registry properties as last published): a leaf, held across
 *     setProperty only; taken outside the gate and every lock of the core
 * The service's command gate (kernel-mediated mode) is never held together
 * with the link core's locks or with fMapLock. willTerminate and the sleep
 * notice take only rtbm_hw.lock and fMapLock, neither of which is ever held
 * across a call into the family: they cannot wait for a thread that is inside
 * one.
 */
#ifndef RDMANY_TB_PRIV_H
#define RDMANY_TB_PRIV_H

#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCommandGate.h>
#include <IOKit/IODMACommand.h>
#include <IOKit/IOMapper.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOSubMemoryDescriptor.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOLib.h>
#if defined(__MAC_OS_X_VERSION_MAX_ALLOWED) && __MAC_OS_X_VERSION_MAX_ALLOWED >= 270000
/* MacOSX 27.2 SDK omits these typedefs from IOPMAssertionTypes.h while
 * RootDomain.h still references them; older SDKs define them in RootDomain.h. */
typedef uint64_t IOPMDriverAssertionID;
typedef uint64_t IOPMDriverAssertionType;
typedef uint32_t IOPMDriverAssertionLevel;
#endif
#include <IOKit/pwr_mgt/RootDomain.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/OSAtomic.h>
#include <libkern/version.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <sys/kauth.h>
#include <kern/thread.h>
#include <mach/kmod.h>

#include "AppleTBFamily.h"      /* the project's declarations of the family's exported functions */

/* The link core through the Mac kernel's shim (NOTES.md 1): kshim.h first, then linkcore.h with C linkage. Every
 * IOKit header is included above, so that no macro of the shim (min, container_of, ...) reaches one. */
#include "kshim.h"
extern "C" {
#include "linkcore.h"
}
#include "rdmany_tb-macos-abi.h"
#include "kmed.h"

#define RTBM_LOG(fmt, ...)      IOLog("rdmany_tb: " fmt "\n", ##__VA_ARGS__)

/* ---- the values passed to the family, and what they mean for a caller ---------------------- */

#define RTBM_QFLAG_OUTSIDE      8u      /* queue flag: the ring is driven from outside the family: the family
					 * submits nothing on it and takes no interrupt for it */
#define RTBM_QFLAGS_TX_KMED     4u      /* kernel-mediated transmit queue flags when the claim leaves them unset */
#define RTBM_QFLAGS_RX_KMED     0u      /* kernel-mediated receive queue flags when the claim leaves them unset */
#define RTBM_QUEUE_TYPE         2u      /* queue type of a frame ring between hosts */
#define RTBM_RX_SOF_MASK        0x2u    /* receive: the start-of-frame codes that open a frame (a bit per code:
					 * code 1) */
#define RTBM_RX_EOF_MASK        0xCu    /* receive: the end-of-frame codes that close a frame (codes 2 and 3) */
#define RTBM_SOF_CODE           1u      /* the start-of-frame code of every frame sent */
#define RTBM_EOF_LAST           3u      /* the end-of-frame code of a message's last frame */
#define RTBM_EOF_MORE           2u      /* the end-of-frame code of the frames before it */
#define RTBM_CMD_MODE_DEFAULT   2u      /* transmit command interrupt and index-update modes: with 2 and 2 a
					 * submitted command leaves at once and completes on its own */
#define RTBM_PATH_ROUTING       0x11u   /* routing options of a host-to-host path */
#define RTBM_CREDITS_FAST       60u     /* path credits when the lane runs at link speed code 2 ... */
#define RTBM_CREDITS_SLOW       30u     /* ... and otherwise; never more than the host interface's "Max Credits" */
#define RTBM_CREDITS_END_LESS   2u      /* the credits at the path's host-interface end: the initial ones less 2 */
#define RTBM_ADAPTER_HOST_IF    2u      /* "Adapter Type" of the host interface adapter */
#define RTBM_USB4_VERSION_MIN   0x20u   /* a router whose "Thunderbolt Version" is this or above is USB4-class */

/* Rules of these controllers. */
#define RTBM_TD_WAIT_MS         3000u   /* teardown: the longest wait for the commands the kernel submitted */
#define RTBM_TD_SETTLE_MS       30u     /* teardown: the time left to the queues' own stop work after the stops */
#define RTBM_TERM_GATE_MS       5000u   /* once termination began: the longest wait for the service's gate */
#define RTBM_DETACH_WAIT_MS     5000u   /* stop(): the longest wait for a teardown on another thread (the
					 * janitor's included), and for a janitor pass inside the link core */
#define RTBM_IDX_WINDOW         8u      /* a ring's index may lead its descriptors' done marks by one or two
					 * positions: the back end looks this far behind the index */

/* register page words (32-bit, aligned; nothing else of the page is ever touched) */
#define RTBM_REG_CTRL           0x10u   /* ring control: bit 31 the ring is valid, bit 28 end-to-end flow control */
#define RTBM_REG_MASKS          0x14u   /* receive ring: the frame masks */
#define RTBM_REG_MIN            0x18u   /* a register page holds at least the words above */
#define RTBM_CTRL_VALID         (1u << 31)
#define RTBM_CTRL_E2E           (1u << 28)
RTBM_ASSERT(RTBM_INDEX_OFFSET % 4 == 0 && RTBM_REG_CTRL % 4 == 0 && RTBM_REG_MASKS % 4 == 0, "aligned words");
RTBM_ASSERT(sizeof(struct rtbm_post_entry) == sizeof(struct rdmany_tb_post_entry), "post entry layout");
RTBM_ASSERT(sizeof(struct rdmany_tb_desc) == 16, "descriptor layout");

/* who holds the service's one ring pair (rtbm_lane::fPairMode) */
enum { RTBM_PAIR_FREE = 0, RTBM_PAIR_KMED = 1, RTBM_PAIR_RING = 2 };

#define RTBM_MAX_CTLS           8u      /* controllers the module knows (struct lcore_ctl outlives positions) */

class ai_maurienne_rdma_anywhere_tb_Lane;
class ai_maurienne_rdma_anywhere_tb_Client;
typedef ai_maurienne_rdma_anywhere_tb_Lane rtbm_lane;
typedef ai_maurienne_rdma_anywhere_tb_Client rtbm_client;

/* ---- ring mode: the back end's state for the service's one ring pair (hw_mac.cpp) ----------- */

struct rtbm_hw {
	spinlock_t lock;                /* gone, kview, the indexes' pointers, seen: the register accesses */
	bool gone;                      /* no register access any more: the link went, or the Mac sleeps */
	bool kview;                     /* the kernel's views of both rings are mapped */
	uint32_t size;                  /* the holding lane's ring size */
	uint32_t txSeen, rxSeen;        /* the controller's halves reported last */
	uint32_t txSw;                  /* the transmit ring's software half (producer) seen or stored last */
	volatile uint32_t *txRegs, *rxRegs;     /* the kernel's views of the two register pages */
	struct rdmany_tb_desc *txDesc, *rxDesc; /* the kernel's views of the two descriptor rings */
	uint32_t txCtrl, rxCtrl, rxMasks;       /* read once the rings were started, for INFO */

	IOThunderboltTransmitQueue *txq;
	IOThunderboltReceiveQueue *rxq;
	IOThunderboltPath *txPath, *rxPath;
	bool txAlloc, rxAlloc;          /* queues allocated */
	bool txPathAlloc, rxPathAlloc;  /* paths allocated */
	bool txActive, rxActive;        /* paths activated */
	bool txStarted, rxStarted;      /* queues started */
	bool pathsFirst;                /* a queue refused to start before the paths, or started with control words
					 * not valid (or lacking the flow control asked): they were activated first for
					 * this lane (the paths-first order; INFO's RTBM_INFO_PATHS_FIRST) */
	uint16_t txRing, rxRing;        /* ring numbers (hop IDs at the host interface) */
	IOMapper *txMapper, *rxMapper;  /* the rings' mappers, retained */
	IOBufferMemoryDescriptor *txBuf, *rxBuf;
	IODMACommand *txDma, *rxDma;    /* the buffers mapped for the controller */
	uint64_t txDev, rxDev, txLen, rxLen;    /* their device addresses and lengths */
	IOMemoryDescriptor *txDescMd, *rxDescMd, *txRegsMd, *rxRegsMd;  /* the family's two copy calls, retained */
	IOMemoryMap *txDescMap, *rxDescMap, *txRegsMap, *rxRegsMap;     /* the kernel's views */
};

extern const struct lcore_hw_ops rtbm_mac_ops;
/* the index words as the kernel loads them now; false when the link is gone or the rings do not run */
bool rtbm_hw_raw_words(struct lcore_lane *ln, uint32_t *tx, uint32_t *rx);
/* the back end's flag: no register access from now on (taken under rtbm_hw.lock alone) */
void rtbm_hw_set_gone(struct rtbm_hw *hw);
bool rtbm_hw_is_gone(struct rtbm_hw *hw);
/* the transmit frames pending as the back end saw them last, with no register access (INFO, the status page) */
uint32_t rtbm_hw_seen_tx_pending(struct lcore_lane *ln);
/* RTBM_CLAIM_EAGER: the claim's receive descriptors written as the process would write them (descriptor d at slot d,
 * from `from`, `n` of them), before the paths; the caller stores the index. False: nothing written */
bool rtbm_hw_rx_fill(struct lcore_lane *ln, uint32_t from, uint32_t n);
/* map a buffer for the controller through a ring's mapper, as one range: the DMA command, or NULL */
IODMACommand *rtbm_map_for_controller(IOMapper *mapper, IOMemoryDescriptor *md, uint64_t len, uint64_t *dev);

/* ---- ring mode: a registration of caller memory (MEM_REG) ------------------------------------ */

struct rtbm_reg {
	struct lcore_orphan orphan;       /* held by the lane until no descriptor can reach the memory */
	IOMemoryDescriptor *md;         /* the caller's range, prepared (wired) */
	IODMACommand *dma;              /* its mapping for the controller */
	uint64_t len;
	struct rtbm_reg *next;          /* the client's list of registrations released after the lane stops */
};

/* an arbitrary router path (UNLOCK ROUTER), one table per client */
struct rtbm_free_path {
	IOThunderboltPath *path;
	bool active;
};

/* ---- the service: one per cable and channel ----------------------------------------------------- */

class ai_maurienne_rdma_anywhere_tb_Lane : public IOService {
	OSDeclareDefaultStructors(ai_maurienne_rdma_anywhere_tb_Lane)
public:
	bool start(IOService *provider) override;
	void stop(IOService *provider) override;
	bool willTerminate(IOService *provider, IOOptionBits options) override;
	void free() override;

	/* -- topology, kept at start: the port objects are retained, INFO reads only cached values -- */
	IOService *fLink = nullptr, *fLanePort = nullptr, *fSwitch = nullptr, *fNHIPort = nullptr, *fController = nullptr;
	bool fRetained = false;
	uint64_t fRouteString = 0;
	uint32_t fLanePortNo = 0, fNHIPortNo = 0, fNHIMaxCredits = 0, fLinkSpeed = 0, fLinkWidth = 0, fMaxHop = 0, fRouterVersion = 0;
	uint8_t fRemoteUUID[16] = {};

	/* -- the personality -- */
	uint32_t fChannel = 0, fTrustCeiling = 0, fRouterSwitch = 0, fRegLimitMB = 0;
	bool fGroupSet = false;                 /* the personality sets RTBM_PROP_GROUP: who may claim */
	bool fGroupOk = false;                  /* ... as a 32-bit group id (false with fGroupSet: administrators only) */
	uint32_t fGroup = 0;
	bool fUntested = false;             /* the running system is not in rtbm_tried_on (it attached all the same) */

	/* -- life -- */
	IOWorkLoop *fWorkLoop = nullptr;          /* kernel-mediated completions run here (the family's queues are made on it) */
	IOCommandGate *fGate = nullptr;
	IOWorkLoop *fJanitorLoop = nullptr;       /* the janitor's own work loop: never the lane's, so that a teardown run by
					 * the janitor can wait for completions delivered on the lane's */
	IOTimerEventSource *fJanitor = nullptr;
	bool fJanitorAdded = false;
	IOLock *fJanLock = nullptr;
	IOLock *fClaimLock = nullptr;       /* one ring-mode claim at a time */
	bool fJanArmed = false;             /* (fJanLock) a pass is armed, and holds one retain of the service */
	bool fJanStopped = false;           /* (fJanLock) stop() ran: nothing is armed any more */
	uint64_t fJanDeadline = 0;          /* absolute time of the armed pass */
	thread_t fPassThread = nullptr;     /* the thread of the pass that is releasing its retain */
	bool fInCore = false;               /* (fJanLock) a pass is inside the link core's slow work */
	bool fCoreToPass = false;           /* (fJanLock) stop() left the position's end to that pass */
	bool fJanTear = false;              /* (gate) the teardown in progress was taken by the janitor (for the log) */
	bool fGateLost = false;             /* the gate could not be had in time once termination began */
	volatile UInt32 fTerminating = 0;   /* willTerminate (or stop) began: the link is gone for good */
	volatile UInt32 fSleepWord = 0;     /* bit 0: asleep (between a sleep notice and its wake's work); bits
					     * 31:1: the generation of the last sleep notice */
	volatile UInt32 fWakeSeen = 0;      /* fSleepWord as the last wake notice found it */
	volatile UInt32 fWakePending = 0;   /* the wake notice came: the janitor runs the wake's work */
	bool fRegsGone = false;             /* a lost link or a sleep removed the ring owner's register-page maps */
	volatile UInt32 fLeakHeldWord = 0;  /* the service holds a retain of itself for good (leakHold) */
	volatile UInt32 fPairMode = 0;      /* RTBM_PAIR_*: who holds the service's ring pair */
	IONotifier *fSleepNote = nullptr;
	IOLock *fMapLock = nullptr;
	rtbm_client *fOwner = nullptr;            /* the client that owns the lane (fMapLock) */
	bool fLinkGone = false;                 /* (fMapLock) no ring memory is mapped any more */
	uint32_t fAdoptions = 0;            /* ring mode adoptions (kernel-mediated ones are counted by kmed) */
	uint32_t fLastMode = 0;             /* RTBM_MODE_* of the last lane, for the state shown with none */
	uint32_t fRingReason = 0;           /* RTBM_END_* of the last ring-mode lane, or why the present one is lost */
	IOLock *fPubLock = nullptr;         /* publish(): one at a time, the page read and the properties set together */
	uint32_t fPubState = 0, fPubPending = 0;        /* (fPubLock) the registry properties as last published */
	uint32_t fPubGen = 0;               /* (fPubLock) kmed's count of state changes when last published */
	bool fPubDone = false;

	/* -- the status page (interface 4, read-only to the owner) -- */
	IOBufferMemoryDescriptor *fStatusBuf = nullptr;
	struct rtbm_status *fStatus = nullptr;
	uint32_t *fRxLog = nullptr;

	/* -- kernel-mediated mode: the installed extension's state, kept as it was -- */
	struct kmed_lane fK = {};
	bool fDetached = false;                 /* our provider went away: no operation any more */
	bool fLeaked = false;                   /* a teardown gave up: nothing was freed, nothing may be used */
	bool fBusy = false;                     /* path activation runs outside the gate */
	bool fWaiting = false;                  /* the teardown sleeps on &fWaiting */
	uint32_t fTearWake = 0;             /* address a wait for a teardown in progress sleeps on */
	IOBufferMemoryDescriptor *fTxBuf = nullptr, *fRxBuf = nullptr;
	IOThunderboltTransmitQueue *fTxQ = nullptr;
	IOThunderboltReceiveQueue *fRxQ = nullptr;
	IOThunderboltPath *fTxPath = nullptr, *fRxPath = nullptr;
	uint16_t fTxRingHop = 0, fRxRingHop = 0, fTxWireHop = 0, fPeerWireHop = 0;
	bool fE2E = false, fTxActive = false, fRxActive = false, fRxStarted = false, fTxStarted = false, fRingsStarted = false, fSetupOK = false, fOpenTx = false, fOpenRx = false;
	uint32_t fRingSize = 0;
	IOThunderboltTransmitCommand *fTxCmd[RTBM_TX_SLOTS] = {};    /* one per transmit slot */
	IOSubMemoryDescriptor *fTxSub[RTBM_TX_SLOTS] = {};
	uint8_t fTxBusy[RTBM_TX_SLOTS] = {};                         /* submitted, not completed */
	IOThunderboltReceiveCommand *fRxCmd[RTBM_RX_SLOTS] = {};     /* one per receive slot in rotation */
	IOThunderboltTransmitCommand *fEchoCmd[RTBM_RX_SLOTS] = {};  /* sends a receive slot back */
	IOSubMemoryDescriptor *fRxSub[RTBM_RX_SLOTS] = {};
	uint8_t fEchoBusy[RTBM_RX_SLOTS] = {};
	uint32_t fRxCmdN = 0;
	bool fAdoptWaitSaid = false;            /* (gate) since the last park, a claim was told to wait for the previous
						 * owner's frames (logged once) */
	bool fEcho = false;
	uint32_t fEchoFrames = 1, fRxFramesInMsg = 0;
	/* the probe (NOTES.md 6): where the family runs our receive completions. Looked at only during a
	 * kernel-mediated claim's posting burst (fProbeOn, gate), from the early posting to the return of the commands
	 * held meanwhile: the submit marks are written under the gate around each of our receive submits then, the
	 * counts kept then (fProbeAll aside: every completion since the service started), and copied to the status
	 * page's probe words once at the end of the burst and at each claim */
	bool fProbeOn = false;                  /* (gate) a claim's posting burst is under way */
	thread_t fRxSubThread = nullptr;        /* the thread inside one of our marked receive submits */
	uint32_t fRxSubDepth = 0;               /* our marked receive submits in progress on it, nested */
	uint32_t fProbeAll = 0, fProbeInSubmit = 0, fProbeDepthMax = 0, fProbePosting = 0, fProbeUngated = 0,
		 fProbeOffLoop = 0;

	/* -- ring mode: the link core's position and the back end -- */
	struct lcore_pos fPos = {};
	bool fPosReady = false;
	struct rtbm_hw fHw = {};
	/* (fClaimLock, the janitor's pass) the bound on a park whose frames do not leave (ringParkBound): the
	 * parked lane watched (0: none), its pending count and since when it has not fallen; lanes torn down at it */
	uint32_t fParkLane = 0, fParkPending = 0, fParkExpired = 0;
	uint64_t fParkSince = 0;

	/* -- start -- */
	bool systemCheck();
	bool findTopology();
	void readPersonality();
	void cacheTopology();

	/* -- the family's paths (both modes) -- */
	uint32_t credits();
	void configurePath(IOThunderboltPath *p, bool transmit);

	/* -- gated operations (kernel-mediated mode and the router) -- */
	IOReturn runOp(uint32_t op, void *a = nullptr, void *b = nullptr, void *c = nullptr);
	IOReturn runOpBounded(uint32_t op, void *a, void *b, void *c);
	static IOReturn gatedOpBox(OSObject *o, void *box, void *, void *, void *);
	void leakHold(const char *why);
	static IOReturn gatedOp(OSObject *o, void *op, void *a, void *b, void *c);
	IOReturn kmedClaimL(const struct rtbm_claim *rq, uint32_t *kind);
	IOReturn setupL(const struct rtbm_claim *rq);
	IOReturn openTxL();
	IOReturn openRxL();
	IOReturn queuesStartL(const char **what);
	IOReturn postEarlyL();
	IOReturn startRingsL();
	IOReturn sendL(const uint64_t *in);
	IOReturn echoL(const uint64_t *in);

	IOReturn tdWaitL();
	void tdFreeL();
	void kmedStatusL();
	void kmedInfoL(struct rtbm_info *i);
	bool kmedBufs(struct kmed_bufs *b);
	void wakeIfDrained();
	static void txDone(void *target, void *param, int status, IOThunderboltTransmitCommand *cmd);
	static void echoDone(void *target, void *param, int status, IOThunderboltTransmitCommand *cmd);
	static void rxDone(void *target, void *param, int status, IOThunderboltReceiveCommand *cmd);
	IOReturn rxSubmitL(uint32_t slot);
	void probeRx();
	void probeEnd();
	void probeToPage();

	/* -- kernel-mediated mode, ungated -- */
	IOReturn kmedClaim(rtbm_client *c, const struct rtbm_claim *rq, struct rtbm_claim_out *out);
	IOReturn doActivate();
	void kmedTeardown();
	void kmedRelease(rtbm_client *c);

	/* -- the router (behind UNLOCK ROUTER): outside the gate, on the caller's thread -- */
	IOReturn routerCheck();
	IOReturn cfgCall(const uint64_t *in, uint64_t *out, bool write);
	IOReturn portsCall(struct rtbm_port *out, uint32_t *count);
	IOReturn pathOpenCall(struct rtbm_free_path *paths, const uint64_t *in, uint64_t *out);
	IOReturn pathCloseCall(struct rtbm_free_path *paths, uint64_t slot);
	void closeFreePaths(struct rtbm_free_path *paths);

	/* -- ring mode, ungated -- */
	IOReturn ringClaim(rtbm_client *c, const struct rtbm_claim *rq, struct rtbm_claim_out *out);
	IOReturn ringClaimL(rtbm_client *c, const struct rtbm_claim *rq, struct rtbm_claim_out *out, bool fresh,
			    bool noadopt);
	int ringClaimTry(rtbm_client *c, const struct rtbm_claim *rq, bool noadopt, struct lcore_lane **ln, bool *adopted);
	bool remakeParked(bool grace);
	unsigned int ringParkBound();
	void ringLostAgain();
	int postRx(struct lcore_lane *ln, uint32_t first, uint32_t count);
	bool ringSnap(struct lcore_lane *mine, struct rdmany_tb_lane_info *li, bool *lost, uint64_t core[4], bool live);
	void ringRelease(rtbm_client *c);

	/* -- both modes -- */
	IOReturn info(rtbm_client *c, struct rtbm_info *i);
	void statusFresh(uint32_t mode, uint32_t flags, bool fresh);
	void statusRefresh(rtbm_client *c);
	bool asleep() const { return (fSleepWord & 1u) != 0; }
	void publish(bool stateOnly = false);
	void linkGone(uint32_t reason);
	void linkLostBook(uint32_t reason);
	void removeSleepNote();
	void dropMapsL(rtbm_client *c, bool regsOnly, bool dead);
	void zapOwner(struct lcore_lane *ln, bool all);
	void dropRingMaps();

	/* -- the janitor, sleep and wake -- */
	void janitorArm(unsigned int ms, bool force = false);
	void janitorStop();
	static void janitorFire(OSObject *owner, IOTimerEventSource *sender);
	void janitorPass();
	void doWake(UInt32 seen);
	static IOReturn powerNote(void *target, void *ref, UInt32 msg, IOService *provider, void *arg, vm_size_t size);
	void sleepNotice();
	void wakeNotice();
};

/* the two services of a cable: empty subclasses, siblings (a lookup of one class finds one service per
 * cable); the channel number comes with the personality */
class ai_maurienne_rdma_anywhere_tb_Lane0 : public ai_maurienne_rdma_anywhere_tb_Lane {
	OSDeclareDefaultStructors(ai_maurienne_rdma_anywhere_tb_Lane0)
};
class ai_maurienne_rdma_anywhere_tb_Lane1 : public ai_maurienne_rdma_anywhere_tb_Lane {
	OSDeclareDefaultStructors(ai_maurienne_rdma_anywhere_tb_Lane1)
};

/* ---- the user client ------------------------------------------------------------------------------- */

class ai_maurienne_rdma_anywhere_tb_Client : public IOUserClient {
	OSDeclareDefaultStructors(ai_maurienne_rdma_anywhere_tb_Client)
public:
	bool initWithTask(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties) override;
	bool start(IOService *provider) override;
	void stop(IOService *provider) override;
	void free() override;
	IOReturn clientClose() override;
	IOReturn clientDied() override;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
				OSObject *target, void *reference) override;
	IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override;

	rtbm_lane *fSvc = nullptr;                /* retained from start to free */
	task_t fTask = 0;
	bool fAdmin = false;                    /* the opening task is an administrator */
	IOLock *fLock = nullptr;                  /* one external method of this client at a time; the release */
	bool fReleased = false;                 /* the release ran (close, death, stop): idempotent */
	volatile UInt32 fDead = 0;          /* the owning process died: its maps are released, not unmapped */
	bool fOwns = false;                     /* this client owns the service's lane */
	uint32_t fMode = 0;                 /* RTBM_MODE_* of the lane it owns */
	uint32_t fClaimFlags = 0;
	uint32_t fUnlock = 0;               /* RTBM_UNLOCKED_* */
	bool fRevoked = false;                  /* REVOKE_REGS ran */
	struct lcore_lane *fLane = nullptr;         /* ring mode */
	uint32_t fHopOut = 0, fHopIn = 0;
	IOMemoryMap *fMaps[RTBM_MEM_TYPES] = {};     /* the owner's mappings (the service's fMapLock) */
	struct rtbm_reg *fRegs[RTBM_MAX_REGS] = {};
	uint32_t fRegCount = 0;
	uint64_t fRegBytes = 0;
	struct rtbm_reg *fRetired = nullptr;      /* given up while the link was gone: released once the lane stopped */
	struct rtbm_free_path fPaths[RTBM_MAX_PATHS] = {};

	void releaseAll();
	IOReturn doClaim(IOExternalMethodArguments *a);
	IOReturn doMap(uint32_t type, uint64_t *addr, uint64_t *len);
	IOReturn doUnmap(uint32_t type);
	IOReturn doPost(IOExternalMethodArguments *a);
	IOReturn doUnlock(uint64_t key, IOExternalMethodArguments *a);
	IOReturn doMemReg(const uint64_t *in, uint64_t *out);
	IOReturn doMemUnreg(uint64_t id);
	IOReturn doTeardown(uint64_t *pending);
	IOReturn doRevoke();
	IOReturn doCheck(IOExternalMethodArguments *a);
	IOReturn doKeep(uint64_t keep);
};

/* errno of the link core, and kmed's answers, as IOReturn (NOTES.md 2) */
IOReturn rtbm_errno_ret(int err);
IOReturn rtbm_kmed_ret(enum kmed_res r);
void rtbm_reg_free(struct rtbm_reg *r);

#endif /* RDMANY_TB_PRIV_H */
