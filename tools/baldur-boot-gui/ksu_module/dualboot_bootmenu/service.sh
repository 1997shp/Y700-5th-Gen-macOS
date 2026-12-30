#!/system/bin/sh
# Wait for IBootControl HAL instead of sleeping 8s after boot_completed, so even
# an immediate reboot from Android lockscreen reliably launches BaldurBootGui.efi.
LOG=/data/adb/dualboot_bootmenu.log
{
  echo "=== $(date) dualboot_bootmenu service.sh ==="
  if [ -f /data/adb/dualboot_bootmenu_disable ]; then
    echo "Disabled by /data/adb/dualboot_bootmenu_disable; skipping."
    exit 0
  fi

  SLOT=$(getprop ro.boot.slot_suffix)
  if [ "$SLOT" != "_a" ]; then
    echo "Current slot is '$SLOT' (not '_a'); refusing to touch slots."
    exit 0
  fi

  if [ ! -x /data/adb/baldur-set-tries1 ]; then
    echo "ERROR: /data/adb/baldur-set-tries1 missing!"
    exit 1
  fi

  # Wait up to 30s for IBootControl HAL to be registered (usually ready in 1-2s).
  TRIES=0
  while ! service check android.hardware.boot.IBootControl/default 2>/dev/null | grep -q ": found"; do
    TRIES=$((TRIES + 1))
    if [ "$TRIES" -ge 30 ]; then
      echo "ERROR: IBootControl HAL not ready after 30s"
      exit 1
    fi
    sleep 1
  done

  # Keep preflight outside rollback: no slot change, even to A, on failure.
  if ! lun=$(/data/adb/baldur-set-tries1 --check-b-slot); then
    echo "ERROR: Check Slot B firmware and update baldur-set-tries1. Slots unchanged."
    exit 1
  fi
  case "$lun" in
    /dev/block/sd[a-z]) ;;
    *) echo "ERROR: Unexpected boot LUN: $lun"; exit 1 ;;
  esac
  echo "Boot LUN: $lun"

  run_tries() {
    expected=$1
    shift
    result=$(/data/adb/baldur-set-tries1 "$lun" "$@" 2>&1)
    status=$?
    echo "$result"
    [ "$status" = 0 ] && echo "$result" | grep -q "^$expected"
  }
  if ! service call android.hardware.boot.IBootControl/default 9 i32 1 ||
     ! blockdev --flushbufs "$lun" ||
     ! run_tries "DRY RUN OK" --dry ||
     ! run_tries "SET_TRIES1_OK!" ||
     ! sync || ! blockdev --flushbufs "$lun"; then
    echo "ERROR: Failed to arm Slot B, requesting rollback to Slot A"
    service call android.hardware.boot.IBootControl/default 9 i32 0
    sync
    exit 1
  fi

  echo "ARMED_OK: Next reboot/power-on will launch BaldurBootGui.efi (Android / macOS)."
} >"$LOG" 2>&1
