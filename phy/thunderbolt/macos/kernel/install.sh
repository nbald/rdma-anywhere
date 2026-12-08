#!/bin/sh
# SPDX-License-Identifier: GPL-2.0 OR Linux-OpenIB
#
# install.sh - install the kernel extension rdmany_tb (bundle rdmany_tb.kext) on this Mac, with a way back to the
# rdmany_tb.kext installed before it.
#
# Run by the user, by hand, in Terminal on the Mac (it asks for the administrator's password), with this Mac's
# cables to other hosts unplugged, from the folder that holds the built bundle and its checksum file (or whose
# build/ folder holds them):
#     sudo sh install.sh               install rdmany_tb.kext, saving the one installed now first (once)
#     sudo sh install.sh keep-bridge   the same, leaving macOS's Thunderbolt Bridge as it is
#     sudo sh install.sh back          put the saved rdmany_tb.kext back in place of the one installed
# Then: System Settings > Privacy & Security > allow the extension, and restart when asked.
#
# What it does, in order, stopping at the first thing that is not as expected:
#   - refuses unless run as root; refuses while any process holds a user client of the extension, and while the
#     extension has a service (a service exists only while a cable to another host is up: unplug first);
#   - install: checks the bundle against its recorded checksum (the SHA-256 of its executable: the first word of
#     rdmany_tb.sha256 beside the bundle), its signature (codesign --verify) and its bundle identifier;
#   - saves the rdmany_tb.kext installed now, once, as it is on disk (ditto), into previous-installed/ beside this
#     script, with the checksum of its executable: the way back reinstalls exactly those bytes, never a rebuild.
#     The checksum of every bundle this script installs is kept there too (installed.sha256): a later install
#     replaces that bundle and keeps the saved one; an installed bundle that is neither the saved one nor the one
#     this script installed last is refused (nothing done: decide first which is the way back);
#   - puts the new extension in /Library/Extensions, owned by root and writable by root only, and checks its
#     checksum there;
#   - asks the system to load it (kmutil load): a refusal before the user's approval is expected, not an error;
#   - takes this Mac's Thunderbolt ports out of macOS's Thunderbolt Bridge, unless called with keep-bridge: the
#     separate tool rdmany_tb_bridge does it ("free"), when it is found beside this script, in build/ or in PATH.
#     Why: macOS puts every Thunderbolt port into one bridge that runs no spanning tree, so two cables between two
#     Macs, three Macs in a triangle or a cable between two ports of one Mac circulate broadcast packets without
#     end (several processor cores, every timing spoiled), and destroying the bridge by hand does not last. What it
#     changes: the system's network preferences only (the bridge's stored member list loses the Thunderbolt ports,
#     each port gets a network service of its own), in one commit, with a record; "sudo rdmany_tb_bridge restore"
#     puts it back exactly. It never touches Wi-Fi, Ethernet or a VPN, and refuses what it does not recognise; a
#     refusal or a failure there does not undo the extension's install. The extension itself does nothing about
#     the bridge, and uninstall.sh does not put the ports back (it says how): the change is the tool's, and it also
#     serves a Mac that has no extension.
# It never unloads a running extension, never restarts the Mac, and touches nothing else.
#
# How it reads the user clients: the I/O registry's service plane (ioreg -l). Every service the extension's
# personalities matched carries its "CFBundleIdentifier"; a user client opened on a service is its child, and the
# system records in it "IOUserClientCreator" (the process id and name). The script lists every such child under a
# service of the extension's bundle identifier, and every service of its classes.
#
# Test only: RDMANY_TB_TEST_ROOT=<folder> stands for the system's root in the three absolute paths the scripts use,
# <folder>/Library/Extensions, <folder>/usr/libexec/PlistBuddy and the bridge tool's record under <folder>/Library
# (tests/install-test.sh, which also puts stand-ins for id, chown, ioreg, codesign and kmutil first on PATH, and one
# for rdmany_tb_bridge in the package's build/); with it, rdmany_tb_bridge is looked for beside the script and in
# build/ only, never in PATH, so that a test never runs the system's. Never set it otherwise.
#
# Sourced with RDMANY_TB_LIB=1 (uninstall.sh does), it only defines the names and functions below.
set -eu

BUNDLE=rdmany_tb.kext
ID=ai.maurienne.rdma-anywhere.tb
CLASS_PREFIX=ai_maurienne_rdma_anywhere_tb_
SUM_FILE=rdmany_tb.sha256
LAST_FILE=installed.sha256	# in previous-installed/: the executable's checksum of the bundle this script installed last
ROOT=${RDMANY_TB_TEST_ROOT:-}
EXT=$ROOT/Library/Extensions
PB=$ROOT/usr/libexec/PlistBuddy
BRIDGE_RECORD="$ROOT/Library/Application Support/rdma-anywhere/tb-bridge/record.plist"	# rdmany_tb_bridge's, after a free
ME=$(basename "$0")

die() {
	echo "$ME: $*" >&2
	exit 1
}

plist_get() {	# <plist> <key>
	"$PB" -c "Print :$2" "$1" 2>/dev/null
}

sum_of() {	# the SHA-256 of a file, alone
	shasum -a 256 "$1" | cut -d' ' -f1
}

exe_sum() {	# <bundle>: the SHA-256 of its executable
	sum_of "$1/Contents/MacOS/$(plist_get "$1/Contents/Info.plist" CFBundleExecutable)"
}

# One line per service ("service <bundle id> <class>") and per user client ("client <bundle id>: pid N, name") of
# the extension, from the registry. Status 1 when the registry could not be read.
registry_scan() {
	out=$(ioreg -l -w0 -p IOService 2>/dev/null) || return 1
	[ -n "$out" ] || return 1
	printf '%s\n' "$out" | LC_ALL=C awk -v a="$ID" -v p="$CLASS_PREFIX" '
		/\+-o / {
			d = index($0, "+-o")
			if (own && d <= od)
				own = 0
			cur = d
			cls = $0
			sub(/.*<class /, "", cls)
			sub(/,.*/, "", cls)
			if (!own && index(cls, p) == 1 && cls !~ /Client$/) {
				own = 1; od = cur
				print "service " a " " cls
			}
			next
		}
		/"CFBundleIdentifier" = "/ {
			v = $0
			sub(/.*"CFBundleIdentifier" = "/, "", v)
			sub(/".*/, "", v)
			if (!own && v == a) {
				own = 1; od = cur
				print "service " v " " cls
			}
			next
		}
		own && cur > od && /"IOUserClientCreator" = "/ {
			v = $0
			sub(/.*"IOUserClientCreator" = "/, "", v)
			sub(/".*/, "", v)
			print "client " a ": " v
		}'
}

# Stops the script while a process holds a user client of the extension, and says which.
refuse_if_clients() {
	scan=$(registry_scan) || die "the I/O registry could not be read (ioreg): nothing done"
	held=$(printf '%s\n' "$scan" | LC_ALL=C awk '/^client /') ||
		die "could not filter I/O registry clients: nothing done"
	if [ -n "$held" ]; then
		echo "$ME: processes hold user clients of the extension; nothing done:" >&2
		printf '%s\n' "$held" | LC_ALL=C sed 's/^client /  /' >&2
		exit 1
	fi
}

# Stops the script while the extension has a service: a cable to another host is up.
refuse_if_links() {
	svc=$(printf '%s\n' "$scan" | LC_ALL=C awk '/^service /') ||
		die "could not filter I/O registry services: nothing done"
	if [ -n "$svc" ]; then
		echo "$ME: the extension has services, so a cable to another host is up; unplug this Mac's cables to" >&2
		echo "other hosts (at the Mac's end), then run this again. Nothing done. Services:" >&2
		printf '%s\n' "$svc" | LC_ALL=C sort -u | LC_ALL=C sed 's/^service /  /' >&2
		exit 1
	fi
}

props() {	# <bundle>: the three properties of its personalities, as it carries them
	x=$(plutil -convert xml1 -o - "$1/Contents/Info.plist" 2>/dev/null | awk '
		/<key>rdmany_tb (Trust Ceiling|Router Access|Registration Limit MiB)<\/key>/ {
			k = $0
			sub(/^[ \t]*<key>/, "", k)
			sub(/<\/key>.*$/, "", k)
			getline v
			if (v ~ /<true\/>/) v = "true"
			else if (v ~ /<false\/>/) v = "false"
			else { gsub(/<[^>]*>/, "", v); gsub(/[ \t]/, "", v) }
			print "  " k " = " v
		}' | sort -u)
	if [ -n "$x" ]; then
		printf '%s\n' "$x"
	else
		echo "  none of the three is set: trust ceiling 0 (kernel-mediated only), router access off, registration bound 1024 MiB"
	fi
}

put() {	# <source bundle> <destination bundle>: copied as it is, owned by root, writable by root only
	rm -rf "$2"
	ditto "$1" "$2"
	chown -R root:wheel "$2"
	chmod -R go-w "$2"
}

saved_sum() {	# the checksum recorded with the saved copy; stops the script if there is none
	s=$(cut -d' ' -f1 2>/dev/null < "$SAVE/$BUNDLE.sha256" || true)
	[ -n "$s" ] || die "the copy saved in $SAVE/$BUNDLE has no recorded checksum ($SAVE/$BUNDLE.sha256): nothing done"
	printf '%s\n' "$s"
}

describe() {	# <bundle>: "<identifier> <version>", the version as people read it (CFBundleShortVersionString)
	echo "$(plist_get "$1/Contents/Info.plist" CFBundleIdentifier) $(plist_get "$1/Contents/Info.plist" CFBundleShortVersionString)"
}

# The tool that takes the Thunderbolt ports out of macOS's bridge, where it is found; status 1 when it is not.
bridge_tool() {
	inpath=""
	[ -n "$ROOT" ] || inpath=$(command -v rdmany_tb_bridge 2>/dev/null || true)
	for t in "$HERE/rdmany_tb_bridge" "$HERE/build/rdmany_tb_bridge" "$inpath"; do
		if [ -n "$t" ] && [ -x "$t" ]; then
			echo "$t"
			return 0
		fi
	done
	return 1
}

bridge_step() {	# <keep-bridge or nothing>
	if [ "${1:-}" = keep-bridge ]; then
		echo "macOS's Thunderbolt Bridge is left as it is (keep-bridge)"
		return 0
	fi
	if ! t=$(bridge_tool); then
		echo "rdmany_tb_bridge is not beside this script nor in PATH: macOS's Thunderbolt Bridge is left as it is"
		return 0
	fi
	echo "taking this Mac's Thunderbolt ports out of macOS's Thunderbolt Bridge ($t free);"
	echo "to undo: sudo $t restore; to skip this at an install: sudo sh install.sh keep-bridge"
	"$t" free || echo "$ME: rdmany_tb_bridge did not free the ports (its lines are above); the extension is installed all the same"
}

next_steps() {	# <bundle name>
	echo "next, on this Mac:"
	echo "  1. System Settings > Privacy & Security: allow the system software named for $1 if it is offered,"
	echo "     enter the password;"
	echo "  2. restart when asked (and in any case), with the cables to other hosts still unplugged;"
	echo "  3. log in; the cables go back one at a time, as the install note says."
}

if [ -n "$ROOT" ]; then
	[ -d "$ROOT" ] && [ "$(cd "$ROOT" && pwd -P)" != / ] || die "RDMANY_TB_TEST_ROOT=$ROOT is not a test folder: nothing done"
	echo "$ME: test run: $EXT and $PB stand for the system's (RDMANY_TB_TEST_ROOT)"
fi
HERE=$(cd "$(dirname "$0")" && pwd)
SAVE="$HERE/previous-installed"

if [ "${RDMANY_TB_LIB:-0}" = 1 ]; then
	return 0
fi

[ "$(id -u)" = 0 ] || die "run with sudo"
refuse_if_clients
refuse_if_links

if [ "${1:-}" = back ]; then
	[ -d "$SAVE/$BUNDLE" ] || die "no saved $BUNDLE in $SAVE: nothing to put back"
	want=$(saved_sum)
	have=$(exe_sum "$SAVE/$BUNDLE")
	[ "$want" = "$have" ] || die "the saved copy no longer matches the checksum recorded when it was saved"
	[ "$(plist_get "$SAVE/$BUNDLE/Contents/Info.plist" CFBundleIdentifier)" = "$ID" ] ||
		die "$SAVE/$BUNDLE is not the bundle $ID: nothing done"
	put "$SAVE/$BUNDLE" "$EXT/$BUNDLE"
	[ "$(exe_sum "$EXT/$BUNDLE")" = "$want" ] || die "the copy in $EXT does not match the saved checksum: run this again"
	rm -f "$SAVE/$LAST_FILE"
	echo "put back the saved $BUNDLE ($(describe "$EXT/$BUNDLE"), executable SHA-256 $want) in $EXT; the copy in $SAVE stays"
	echo "asking the system to load it (a refusal until the approval below is expected)"
	kmutil load -p "$EXT/$BUNDLE" || true
	next_steps "$BUNDLE"
	exit 0
fi
[ -z "${1:-}" ] || [ "$1" = keep-bridge ] || die "usage: sudo sh install.sh [keep-bridge | back]"

SRC=""
for d in "$HERE" "$HERE/build"; do
	if [ -d "$d/$BUNDLE" ]; then
		SRC="$d/$BUNDLE"
		SUM="$d/$SUM_FILE"
		break
	fi
done
[ -n "$SRC" ] || die "no $BUNDLE beside this script or in build/"
[ "$(plist_get "$SRC/Contents/Info.plist" CFBundleIdentifier)" = "$ID" ] ||
	die "$SRC is not the bundle $ID"
want=$(cut -d' ' -f1 2>/dev/null < "$SUM" || true)
have=$(exe_sum "$SRC")
[ -n "$want" ] && [ "$want" = "$have" ] ||
	die "the bundle does not match its recorded checksum (recorded: ${want:-none}; the executable: $have): not installing"
codesign --verify "$SRC" || die "the bundle signature does not verify: not installing"
echo "bundle $SRC: $(describe "$SRC"), executable SHA-256 $have; its properties:"
props "$SRC"

# the rdmany_tb.kext installed now: saved once as it is on disk, then replaced
if [ -d "$EXT/$BUNDLE" ]; then
	[ "$(plist_get "$EXT/$BUNDLE/Contents/Info.plist" CFBundleIdentifier)" = "$ID" ] ||
		die "$EXT/$BUNDLE is not $ID: nothing done"
	cur=$(exe_sum "$EXT/$BUNDLE")
	last=$(cut -d' ' -f1 2>/dev/null < "$SAVE/$LAST_FILE" || true)
	if [ ! -d "$SAVE/$BUNDLE" ]; then
		mkdir -p "$SAVE"
		ditto "$EXT/$BUNDLE" "$SAVE/$BUNDLE"
		[ "$(exe_sum "$SAVE/$BUNDLE")" = "$cur" ] || die "the saved copy differs from the installed one: nothing replaced"
		echo "$cur" > "$SAVE/$BUNDLE.sha256"
		echo "saved the installed $BUNDLE ($(describe "$SAVE/$BUNDLE"), executable SHA-256 $cur) to $SAVE: the way back"
	else
		sv=$(saved_sum)
		if [ "$cur" = "$sv" ]; then
			echo "the installed $BUNDLE is the copy saved in $SAVE, which stays the way back"
		elif [ -n "$last" ] && [ "$cur" = "$last" ]; then
			echo "the installed $BUNDLE ($(describe "$EXT/$BUNDLE"), executable SHA-256 $cur) is the one this script" \
				"installed last: replaced; the copy saved in $SAVE stays the way back"
		else
			die "the installed $BUNDLE ($(describe "$EXT/$BUNDLE"), executable SHA-256 $cur) is neither the copy saved" \
				"in $SAVE nor the one this script installed last: nothing done; decide first which is the way back (to" \
				"keep the installed one instead, move $SAVE away and run this again)"
		fi
	fi
elif [ -d "$SAVE/$BUNDLE" ]; then
	echo "no $BUNDLE in $EXT; the copy saved in $SAVE stays the way back"
else
	echo "no $BUNDLE in $EXT and none saved: 'install.sh back' will have nothing to put back"
fi

put "$SRC" "$EXT/$BUNDLE"
[ "$(exe_sum "$EXT/$BUNDLE")" = "$have" ] || die "the copy in $EXT does not match the checksum: run this again"
mkdir -p "$SAVE"
echo "$have" > "$SAVE/$LAST_FILE"
echo "installed $(describe "$EXT/$BUNDLE") in $EXT/$BUNDLE"
echo "asking the system to load it (a refusal until the approval below is expected)"
kmutil load -p "$EXT/$BUNDLE" || true
bridge_step "${1:-}"
next_steps "$BUNDLE"
