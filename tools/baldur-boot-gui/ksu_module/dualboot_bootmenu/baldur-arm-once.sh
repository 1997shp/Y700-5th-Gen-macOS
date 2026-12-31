#!/system/bin/sh
# Shared by the manual ESP update and the KernelSU boot menu. Never reboot here.
hal=android.hardware.boot.IBootControl/default
case "$1" in
  --update-esp) tool=/data/local/tmp/baldur-set-tries1 ;;
  --menu) tool=/data/adb/baldur-set-tries1 ;;
  *) echo "Usage: $0 --update-esp | --menu" >&2; exit 1 ;;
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
  trap - EXIT
  trap '' HUP INT TERM PIPE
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
  exit 1
}

if [ "$1" = --update-esp ]; then
  set -o pipefail || exit 1
  preflight || exit 1
  image=/data/local/tmp/baldur-macos-esp.img.gz
  esp=/dev/block/by-name/macos_esp
  # Check the complete gzip stream before opening the ESP for writing.
  # pack-baldur-esp.py produces a 1 GiB image, even for larger partitions.
  esp_bytes=1073741824
  if ! capacity=$(blockdev --getsize64 "$esp") || ! [ "$capacity" -ge "$esp_bytes" ] ||
     ! bytes=$(gzip -dc "$image" | wc -c) || ! [ "$bytes" -eq "$esp_bytes" ]; then
    echo "ERROR: Expected a complete 1 GiB ESP image and sufficient space. Slots unchanged." >&2
    exit 1
  fi
  if ! gzip -dc "$image" | dd of="$esp" bs=4M conv=fsync ||
     ! sync || ! rm -f "$image"; then
    echo "ERROR: ESP update failed. Slots unchanged." >&2
    exit 1
  fi
fi

# Finish all read-only checks before the first attempt to change slots.
preflight || exit 1
echo "Boot LUN: $lun"
trap 'rollback' EXIT
trap 'exit 1' HUP INT TERM PIPE
if service call "$hal" 9 i32 1 &&
   blockdev --flushbufs "$lun" &&
   run_tries "DRY RUN OK" --dry &&
   run_tries "SET_TRIES1_OK!" &&
   sync && blockdev --flushbufs "$lun"; then
  trap - EXIT HUP INT TERM PIPE
  if [ "$1" = --menu ]; then
    echo "ARMED_OK: Next reboot/power-on will launch BaldurBootGui.efi (Android / macOS)."
  else
    echo "ARMED_OK: Slot B armed for one boot."
  fi
  exit 0
fi
rollback
