#!/bin/sh
# SPDX-License-Identifier: GPL-2.0 OR Linux-OpenIB
#
# install-test.sh - install.sh and uninstall.sh run against a fake system, never the real one: no root, nothing of
# /Library/Extensions, the I/O registry or the kernel touched. On a Mac or on Linux, as a user:
#     sh tests/install-test.sh            (from the extension's folder, or anywhere: it finds the scripts beside it)
# One line per check ("PASS ..." or "FAIL ..."), a summary, status 0 when every check passed.
#
# The fake system, in a temporary folder:
#   root/                     RDMANY_TB_TEST_ROOT: root/Library/Extensions stands for /Library/Extensions, and
#                             root/usr/libexec/PlistBuddy for /usr/libexec/PlistBuddy (on a Mac a link to the
#                             system's; elsewhere a stand-in that reads a property list with python3)
#   bin/                      first on PATH: id (-u answers $FAKE_UID, 0 unless a check sets it), chown (nothing),
#                             ioreg (prints the file $IOREG: a registry with no service, with a service, or with a
#                             user client), codesign (fails when $CODESIGN_FAIL is set), kmutil (records its
#                             arguments); elsewhere than on a Mac also ditto (cp -R), shasum (sha256sum) and plutil
#                             (prints the property list as it is)
#   pkg/                      copies of install.sh and uninstall.sh, the bundle to install in pkg/build/ with its
#                             checksum file; pkg/previous-installed/ is where install.sh saves; from check 8 on,
#                             pkg/build/rdmany_tb_bridge, a stand-in for the bridge tool (records its arguments in
#                             $BRIDGE_LOG, answers $BRIDGE_RC, 0 unless a check sets it)
# Bundles are folders with an Info.plist and an executable of a few random bytes; the checks compare checksums.
# install.sh never looks for rdmany_tb_bridge in PATH in a test run, so the system's, if any, is never run.
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
SRCDIR=$(cd "$HERE/../../../../phy/thunderbolt/macos/kernel" && pwd)
tmp=${TMPDIR:-/tmp}
T=$(mktemp -d "${tmp%/}/rdmany_tb-install-test.XXXXXX")	# a TMPDIR ending in / (a Mac's) would make "T//...", which the
							# scripts print as "T/..." and the expected lines would miss
trap 'rm -rf "$T"' EXIT
ROOT=$T/root
EXT=$ROOT/Library/Extensions
P=$T/pkg
B=$T/bin
mkdir -p "$EXT" "$ROOT/usr/libexec" "$P/build" "$B"
cp "$SRCDIR/install.sh" "$SRCDIR/uninstall.sh" "$P/"
pass=0
fail=0

ok() {
	pass=$((pass + 1))
	echo "PASS $*"
}
bad() {
	fail=$((fail + 1))
	echo "FAIL $*"
}
check() {	# <description> <command...>: the command's status decides
	what=$1
	shift
	if "$@"; then ok "$what"; else bad "$what"; fi
}

# ---- the stand-ins
if [ "$(uname -s)" = Darwin ]; then
	ln -s /usr/libexec/PlistBuddy "$ROOT/usr/libexec/PlistBuddy"
	SUMCMD="shasum -a 256"
else
	cat > "$ROOT/usr/libexec/PlistBuddy" <<'EOF'
#!/bin/sh
# stand-in: PlistBuddy -c "Print :<key>" <plist>
[ "$1" = -c ] || exit 2
key=${2#Print :}
exec python3 -I -c 'import plistlib, sys
d = plistlib.load(open(sys.argv[2], "rb"))
k = sys.argv[1]
if k not in d:
    sys.exit(1)
print(d[k])' "$key" "$3"
EOF
	cat > "$B/ditto" <<'EOF'
#!/bin/sh
exec cp -R "$1" "$2"
EOF
	cat > "$B/shasum" <<'EOF'
#!/bin/sh
# stand-in: shasum -a 256 <file>
[ "$1" = -a ] && [ "$2" = 256 ] || exit 2
exec sha256sum "$3"
EOF
	cat > "$B/plutil" <<'EOF'
#!/bin/sh
# stand-in: plutil -convert xml1 -o - <plist> (the test's lists are XML already)
exec cat "$5"
EOF
	SUMCMD="sha256sum"
fi
chmod +x "$ROOT/usr/libexec/PlistBuddy" 2>/dev/null || true
cat > "$B/id" <<'EOF'
#!/bin/sh
if [ "${1:-}" = -u ]; then echo "${FAKE_UID:-0}"; exit 0; fi
exec /usr/bin/id "$@"
EOF
cat > "$B/chown" <<'EOF'
#!/bin/sh
exit 0
EOF
cat > "$B/ioreg" <<'EOF'
#!/bin/sh
exec cat "$IOREG"
EOF
cat > "$B/codesign" <<'EOF'
#!/bin/sh
[ -z "${CODESIGN_FAIL:-}" ]
EOF
cat > "$B/kmutil" <<'EOF'
#!/bin/sh
echo "kmutil $*" >> "$KMUTIL_LOG"
EOF
chmod +x "$B"/*
PATH=$B:$PATH
export PATH
KMUTIL_LOG=$T/kmutil.log
export KMUTIL_LOG
: > "$KMUTIL_LOG"

# ---- the registries ioreg prints
IOREG_NONE=$T/ioreg-none
IOREG_SERVICE=$T/ioreg-service
IOREG_CLIENT=$T/ioreg-client
cat > "$IOREG_NONE" <<'EOF'
+-o Root  <class IORegistryEntry, id 0x100000100, retain 25>
  +-o J274AP  <class IOPlatformExpertDevice, id 0x100000110, registered, matched, active, busy 0, retain 30>
EOF
# Include a raw non-UTF-8 byte as ioreg -l can emit on macOS so UTF-8 locales exercise LC_ALL=C handling
printf '      "sample-property" = "\377"\n' >> "$IOREG_NONE"
cat "$IOREG_NONE" > "$IOREG_SERVICE"
cat >> "$IOREG_SERVICE" <<'EOF'
    +-o ai_maurienne_rdma_anywhere_tb_Lane0  <class ai_maurienne_rdma_anywhere_tb_Lane0, id 0x100000a00, registered, matched, active, busy 0, retain 8>
        {
          "CFBundleIdentifier" = "ai.maurienne.rdma-anywhere.tb"
        }
EOF
cat "$IOREG_SERVICE" > "$IOREG_CLIENT"
cat >> "$IOREG_CLIENT" <<'EOF'
      +-o ai_maurienne_rdma_anywhere_tb_Client  <class ai_maurienne_rdma_anywhere_tb_Client, id 0x100000a10, !registered, !matched, active, busy 0, retain 6>
          {
            "IOUserClientCreator" = "pid 4242, rtbm_tool"
          }
EOF
IOREG=$IOREG_NONE

# ---- bundles
bundle() {	# <folder> <identifier> <short version> <bundle version>: a bundle with a fresh executable
	rm -rf "$1"
	mkdir -p "$1/Contents/MacOS"
	cat > "$1/Contents/Info.plist" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
	<key>CFBundleExecutable</key>
	<string>rdmany_tb</string>
	<key>CFBundleIdentifier</key>
	<string>$2</string>
	<key>CFBundleShortVersionString</key>
	<string>$3</string>
	<key>CFBundleVersion</key>
	<string>$4</string>
	<key>rdmany_tb Trust Ceiling</key>
	<integer>2</integer>
</dict>
</plist>
EOF
	od -An -N64 -tx1 /dev/urandom > "$1/Contents/MacOS/rdmany_tb"
}
exe() {	# <bundle>: its executable's checksum, or "none"
	if [ -f "$1/Contents/MacOS/rdmany_tb" ]; then $SUMCMD "$1/Contents/MacOS/rdmany_tb" | cut -d' ' -f1; else echo none; fi
}
build() {	# <short version> <bundle version>: a new bundle to install, in pkg/build/, with its checksum file
	bundle "$P/build/rdmany_tb.kext" ai.maurienne.rdma-anywhere.tb "$1" "$2"
	exe "$P/build/rdmany_tb.kext" > "$P/build/rdmany_tb.sha256"
}
run() {	# [VAR=value ...] <script> [args]: run it in the fake system; its output in $OUT, its status in $RC
	envs=""
	while [ $# -gt 0 ]; do
		case $1 in
		*=*) envs="$envs $1"; shift ;;
		*) break ;;
		esac
	done
	s=$1
	shift
	# shellcheck disable=SC2086 # $envs: VAR=value words with no space in them
	OUT=$(env RDMANY_TB_TEST_ROOT="$ROOT" IOREG="$IOREG" $envs sh "$P/$s" "$@" 2>&1)
	RC=$?
	printf '%s\n' "$OUT" | sed 's/^/    | /'
}
says() {	# <text>: the last run's output holds it
	printf '%s\n' "$OUT" | grep -qF -- "$1"
}
before() {	# <text a> <text b>: the last run's output holds both, a first
	printf '%s\n' "$OUT" | awk -v a="$1" -v b="$2" '
		!x && index($0, a) { x = NR }
		!y && index($0, b) { y = NR }
		END { exit !(x && y && x < y) }'
}

INST=$EXT/rdmany_tb.kext
SAVED=$P/previous-installed/rdmany_tb.kext

echo "-- 1. a Mac with no rdmany_tb.kext: installed, nothing saved"
build 0.2.0 0.4.5
NEW1=$(exe "$P/build/rdmany_tb.kext")
run install.sh
check "install answered 0" [ "$RC" = 0 ]
check "the new bundle is installed" [ "$(exe "$INST")" = "$NEW1" ]
check "nothing is saved" [ ! -e "$SAVED" ]
check "the checksum of what was installed is kept" [ "$(cat "$P/previous-installed/installed.sha256")" = "$NEW1" ]
check "it says there is no way back" says "none saved: 'install.sh back' will have nothing to put back"
check "it shows the release's version" says "ai.maurienne.rdma-anywhere.tb 0.2.0"
check "kmutil was asked to load it" grep -qF "kmutil load -p $INST" "$KMUTIL_LOG"
check "no bridge tool: the bridge is left as it is" says "rdmany_tb_bridge is not beside this script nor in PATH"

echo "-- 2. an earlier rdmany_tb.kext installed: saved once, then replaced"
rm -rf "$P/previous-installed"
bundle "$INST" ai.maurienne.rdma-anywhere.tb 0.4.3 0.4.3
OLD=$(exe "$INST")
run install.sh
check "install answered 0" [ "$RC" = 0 ]
check "the earlier bundle is saved, its bytes" [ "$(exe "$SAVED")" = "$OLD" ]
check "the saved checksum is recorded" [ "$(cat "$SAVED.sha256")" = "$OLD" ]
check "the new bundle is installed" [ "$(exe "$INST")" = "$NEW1" ]
check "it says it saved the earlier one" says "saved the installed rdmany_tb.kext (ai.maurienne.rdma-anywhere.tb 0.4.3"

echo "-- 3. a rebuilt bundle over the one install.sh installed: replaced, the saved one kept"
build 0.2.0 0.4.5
NEW2=$(exe "$P/build/rdmany_tb.kext")
run install.sh
check "install answered 0" [ "$RC" = 0 ]
check "the rebuilt bundle is installed" [ "$(exe "$INST")" = "$NEW2" ]
check "the saved one is still the earlier bundle" [ "$(exe "$SAVED")" = "$OLD" ]
check "it says the installed one was its own" says "is the one this script installed last: replaced"

echo "-- 4. an installed bundle that is neither saved nor installed by the script: refused, nothing changed"
bundle "$INST" ai.maurienne.rdma-anywhere.tb 0.2.0 0.4.5
OTHER=$(exe "$INST")
run install.sh
check "install refused" [ "$RC" != 0 ]
check "the installed bundle is untouched" [ "$(exe "$INST")" = "$OTHER" ]
check "the saved one is untouched" [ "$(exe "$SAVED")" = "$OLD" ]
check "it says to decide first" says "decide first which is the way back"

echo "-- 5. back: the saved bundle put back in place"
: > "$KMUTIL_LOG"
run install.sh back
check "back answered 0" [ "$RC" = 0 ]
check "the saved bundle is installed" [ "$(exe "$INST")" = "$OLD" ]
check "the saved copy stays" [ "$(exe "$SAVED")" = "$OLD" ]
check "the record of the last install is gone" [ ! -e "$P/previous-installed/installed.sha256" ]
check "kmutil was asked to load it" grep -qF "kmutil load -p $INST" "$KMUTIL_LOG"

echo "-- 6. install over the saved bundle: replaced, the saved copy kept"
run install.sh
check "install answered 0" [ "$RC" = 0 ]
check "it says the installed one is the saved one" says "is the copy saved in"
check "the new bundle is installed" [ "$(exe "$INST")" = "$NEW2" ]
check "the saved one is still the earlier bundle" [ "$(exe "$SAVED")" = "$OLD" ]

echo "-- 7. refusals before anything is touched"
run IOREG="$IOREG_SERVICE" install.sh
check "a service up: refused" [ "$RC" != 0 ]
check "a service up: it says to unplug" says "a cable to another host is up"
run IOREG="$IOREG_CLIENT" install.sh
check "a user client open: refused" [ "$RC" != 0 ]
check "a user client open: it names the process" says "pid 4242, rtbm_tool"
run FAKE_UID=501 install.sh
check "not root: refused" [ "$RC" != 0 ]
check "not root: it says so" says "run with sudo"
build 0.2.0 0.4.5
echo 0000 > "$P/build/rdmany_tb.sha256"
run install.sh
check "a checksum that does not match: refused" [ "$RC" != 0 ]
check "the installed bundle is untouched" [ "$(exe "$INST")" = "$NEW2" ]
build 0.2.0 0.4.5
run CODESIGN_FAIL=1 install.sh
check "a signature that does not verify: refused" [ "$RC" != 0 ]
bundle "$P/build/rdmany_tb.kext" ai.example.other 0.2.0 0.4.5
exe "$P/build/rdmany_tb.kext" > "$P/build/rdmany_tb.sha256"
run install.sh
check "another bundle identifier: refused" [ "$RC" != 0 ]
check "the installed bundle is still untouched" [ "$(exe "$INST")" = "$NEW2" ]
printf 'x' >> "$SAVED/Contents/MacOS/rdmany_tb"
run install.sh back
check "back with a saved copy that changed: refused" [ "$RC" != 0 ]
check "the installed bundle is untouched by it" [ "$(exe "$INST")" = "$NEW2" ]
# sourced as uninstall.sh does: were the guard to let "/" through, the script would stop at its library end and the
# line below would print, nothing of the system touched either way
OUT=$(RDMANY_TB_TEST_ROOT=/ RDMANY_TB_LIB=1 sh -c '. "$1/install.sh"; echo "past the guard"' sh "$P" 2>&1)
RC=$?
check "a test root of / is refused" [ "$RC" != 0 ]
check "a test root of / goes no further" eval '! says "past the guard"' 

echo "-- 8. the bridge step: rdmany_tb_bridge free after the load, unless keep-bridge; its failure undoes nothing"
BRIDGE_LOG=$T/bridge.log
export BRIDGE_LOG
TOOL=$P/build/rdmany_tb_bridge
cat > "$TOOL" <<'EOF'
#!/bin/sh
echo "rdmany_tb_bridge $*" >> "$BRIDGE_LOG"
exit "${BRIDGE_RC:-0}"
EOF
chmod +x "$TOOL"
: > "$BRIDGE_LOG"
build 0.2.0 0.4.5
NEW3=$(exe "$P/build/rdmany_tb.kext")
run install.sh
check "install answered 0" [ "$RC" = 0 ]
check "the new bundle is installed" [ "$(exe "$INST")" = "$NEW3" ]
check "the tool in build/ was asked to free the ports, once" [ "$(cat "$BRIDGE_LOG")" = "rdmany_tb_bridge free" ]
check "after the load" before "asking the system to load it" "taking this Mac's Thunderbolt ports out"
check "it says how to undo" says "to undo: sudo $TOOL restore"
: > "$BRIDGE_LOG"
build 0.2.0 0.4.5
NEW4=$(exe "$P/build/rdmany_tb.kext")
run install.sh keep-bridge
check "keep-bridge: install answered 0" [ "$RC" = 0 ]
check "keep-bridge: the new bundle is installed" [ "$(exe "$INST")" = "$NEW4" ]
check "keep-bridge: the tool was not run" [ ! -s "$BRIDGE_LOG" ]
check "keep-bridge: it says the bridge is left as it is" says "left as it is (keep-bridge)"
build 0.2.0 0.4.5
NEW5=$(exe "$P/build/rdmany_tb.kext")
run BRIDGE_RC=1 install.sh
check "the tool failing: install answered 0" [ "$RC" = 0 ]
check "the tool failing: the new bundle stays installed" [ "$(exe "$INST")" = "$NEW5" ]
check "the tool failing: it says so" says "the extension is installed all the same"
cp "$TOOL" "$P/rdmany_tb_bridge"
build 0.2.0 0.4.5
NEW6=$(exe "$P/build/rdmany_tb.kext")
run install.sh
check "a tool beside the script: that one is run" says "($P/rdmany_tb_bridge free)"
rm -f "$P/rdmany_tb_bridge"
build 0.2.0 0.4.5
run install.sh frob
check "an unknown argument: refused" [ "$RC" != 0 ]
check "an unknown argument: it gives the usage" says "usage: sudo sh install.sh [keep-bridge | back]"
check "an unknown argument: the installed bundle is untouched" [ "$(exe "$INST")" = "$NEW6" ]

echo "-- 9. uninstall: removed, the saved copy kept; the bridge left out, with the way back when the tool's record exists"
run uninstall.sh
check "uninstall answered 0" [ "$RC" = 0 ]
check "nothing installed" [ ! -e "$INST" ]
check "the saved copy stays" [ -d "$SAVED" ]
check "it says how to put it back" says "sudo sh install.sh back"
check "no record of the tool: nothing said of the bridge" eval '! says "Thunderbolt Bridge"'
run uninstall.sh
check "a second uninstall: nothing to remove" says "nothing to remove"
run IOREG="$IOREG_CLIENT" uninstall.sh
check "uninstall with a user client open: refused" [ "$RC" != 0 ]
REC="$ROOT/Library/Application Support/rdma-anywhere/tb-bridge/record.plist"
mkdir -p "$(dirname "$REC")"
: > "$REC"
run install.sh keep-bridge
run uninstall.sh
check "a record of the tool: uninstall answered 0" [ "$RC" = 0 ]
check "a record of the tool: it says the ports stay out" says "they stay so"
check "a record of the tool: it gives the tool's restore" says "to put the bridge back as it was: sudo $TOOL restore"
rm -f "$TOOL"
run install.sh keep-bridge
run uninstall.sh
check "a record, no tool: it gives the restore by name" says "sudo rdmany_tb_bridge restore (the tool is not beside this script)"

echo "install-test: $pass passed, $fail failed"
[ "$fail" = 0 ]
