#!/system/bin/sh
# Shared by the manual ESP update and the KernelSU boot menu. Never reboot here.
hal=android.hardware.boot.IBootControl/default
case "$1" in
  --update-esp-stdin) tool=/data/local/tmp/baldur-set-tries1 ;;
  --menu) tool=/data/adb/baldur-set-tries1 ;;
  *) echo "Usage: $0 --update-esp-stdin < image.gz | --menu" >&2; exit 1 ;;
esac

preflight() {
  if ! slot=$(getprop ro.boot.slot_suffix) || [ "$slot" != _a ]; then
    echo "ERROR: Expected Android Slot A. Slots unchanged." >&2
    return 1
  fi
  if ! lun=$("$tool" --check-b-slot --require-sync); then
    echo "ERROR: Check Slot B firmware and update baldur-set-tries1. Slots unchanged." >&2
    return 1
  fi
  case "$lun" in
    /dev/block/sd[a-z]) ;;
    *) echo "ERROR: Unexpected boot LUN: $lun. Slots unchanged." >&2; return 1 ;;
  esac
}

run_tries() {
  expected=$1
  shift
  result=$("$tool" "$lun" "$@")
  status=$?
  printf '%s\n' "$result"
  if [ "$status" != 0 ] || ! printf '%s\n' "$result" | grep "^$expected" >/dev/null; then
    echo "ERROR: baldur-set-tries1 failed or missing '$expected' (exit $status)." >&2
    return 1
  fi
}

rollback() {
  echo "ERROR: Failed to arm Slot B. Do not reboot. Requesting Slot A." >&2
  failed=0
  service call "$hal" 9 i32 0 || failed=1
  sync || failed=1
  # A successful service command alone does not prove the HAL changed slots.
  # ro.boot.slot_suffix describes this boot, not the next one.
  active=$(bootctl get-active-boot-slot 2>/dev/null) || active=unknown
  if [ "$failed" = 1 ] || [ "$active" = 1 ]; then
    echo "ROLLBACK_FAILED: Check BootControl and verify the next slot before reboot." >&2
  elif [ "$active" = 0 ]; then
    echo "ROLLBACK_CONFIRMED: BootControl reports Slot A for the next boot." >&2
  else
    echo "ROLLBACK_UNVERIFIED: Cannot confirm the next boot slot. Do not reboot." >&2
  fi
}

# Both entry points own the same lock through the last flush or rollback.
# Only its creator may remove it. Never reclaim another process's directory.
lock=/data/adb/baldur-arm-once.lock
image=$lock/esp.img.gz
needs_rollback=0
finish() {
  trap '' HUP INT TERM PIPE
  trap - EXIT
  if [ "$needs_rollback" = 1 ]; then
    rollback
  fi
  if ! rm -f "$image" || ! rmdir "$lock"; then
    echo "ERROR: Could not release $lock. Check the update before retrying." >&2
    exit 1
  fi
}

umask 077
if ! mkdir "$lock"; then
  echo "ERROR: Cannot acquire $lock. Check for an update in progress. Slots unchanged." >&2
  exit 1
fi
trap 'finish' EXIT
trap 'exit 1' HUP INT TERM PIPE

if [ "$1" = --update-esp-stdin ]; then
  set -o pipefail || exit 1
  preflight || exit 1
  # adb shell -T streams this invocation's upload. Open two independent read
  # offsets on the private copy, then unlink it before either gzip pass.
  if [ -t 0 ] || ! cat > "$image"; then
    echo "ERROR: Expected a gzip image on stdin. Slots unchanged." >&2
    exit 1
  fi
  exec 3<"$image" 4<"$image" || exit 1
  rm -f "$image" || exit 1
  esp=/dev/block/by-name/macos_esp
  # Check the complete gzip stream before opening the ESP for writing.
  # pack-baldur-esp.py produces a 1 GiB image, even for larger partitions.
  esp_bytes=1073741824
  if ! capacity=$(blockdev --getsize64 "$esp") || ! [ "$capacity" -ge "$esp_bytes" ] ||
     ! bytes=$(gzip -dc <&3 | wc -c) || ! [ "$bytes" -eq "$esp_bytes" ]; then
    echo "ERROR: Expected a complete 1 GiB ESP image and sufficient space. Slots unchanged." >&2
    exit 1
  fi
  if ! gzip -dc <&4 | dd of="$esp" bs=4M conv=fsync || ! sync; then
    echo "ERROR: ESP update failed. Slots unchanged." >&2
    exit 1
  fi
  exec 3<&- 4<&-
fi

# Finish all read-only checks before the first attempt to change slots.
preflight || exit 1
echo "Boot LUN: $lun"
needs_rollback=1
if service call "$hal" 9 i32 1 &&
   blockdev --flushbufs "$lun" &&
   run_tries "DRY RUN OK" --dry &&
   run_tries "SET_TRIES1_OK!" &&
   sync && blockdev --flushbufs "$lun"; then
  needs_rollback=0
  finish
  if [ "$1" = --menu ]; then
    echo "ARMED_OK: Next reboot/power-on will launch BaldurBootGui.efi (Android / macOS)."
  else
    echo "ARMED_OK: Slot B armed for one boot."
  fi
  exit 0
fi
exit 1
