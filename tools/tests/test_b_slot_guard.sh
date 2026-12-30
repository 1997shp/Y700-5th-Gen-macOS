#!/bin/sh
# Simulate the KernelSU entry point as well as the firmware reads.
set -eu
cd "$(dirname "$0")"
out=$(mktemp -d)
trap 'cd / && rm -rf "$out"' EXIT
"${CC:-cc}" -O2 -Wall -Wextra -Werror b_slot_guard_host.c -o "$out/check"
sed 's|/data/adb/|./|g' ../baldur-boot-gui/ksu_module/dualboot_bootmenu/service.sh > "$out/service.sh"
cd "$out"
cat > baldur-set-tries1 <<'EOF'
#!/bin/sh
case "$1" in
  --check-b-slot) exec ./check "$@" ;;
  /dev/block/sdf) ;;
  *) exit 1 ;;
esac
echo "tries $*" >> calls
if [ "$2" = --dry ]; then echo "DRY RUN OK"; else echo "SET_TRIES1_OK!"; fi
EOF
chmod +x baldur-set-tries1
getprop() { echo _a; }
service() {
  if [ "$1" = check ]; then echo "IBootControl: found"; else echo "$*" >> calls; fi
}
blockdev() { echo "$*" >> calls; }
sync() { :; }
export FIXTURE
for device in /dev/block/sdf /dev/block/sdg; do
  status=0
  MSYS2_ARG_CONV_EXCL=/dev/block/ FIXTURE=xbl_b ./check "$device" 2>error || status=$?
  [ "$status" = 2 ]
  case "$device" in
    /dev/block/sdf) grep -q 'xbl_b.*blank' error ;;
    /dev/block/sdg) grep -q 'expected boot LUN' error ;;
  esac
done
echo "PASS: direct write refused for blank firmware or wrong LUN"
for FIXTURE in missing tiny read-error short erased split alias xbl_b xbl_config_b uefi_b abl_b tz_b init_boot_b; do
  if (. ./service.sh) || [ -e calls ] || ! grep -q 'Slots unchanged' dualboot_bootmenu.log; then
    echo "FAIL: $FIXTURE should stop before any slot change" >&2
    exit 1
  fi
  echo "PASS: $FIXTURE refused before IBootControl"
done
FIXTURE=populated
(. ./service.sh)
grep -q '^ARMED_OK:' dualboot_bootmenu.log
diff -u - calls <<'EOF'
call android.hardware.boot.IBootControl/default 9 i32 1
--flushbufs /dev/block/sdf
tries /dev/block/sdf --dry
tries /dev/block/sdf
--flushbufs /dev/block/sdf
EOF
echo "PASS: populated B, resolved boot LUN and dry-run before write"
