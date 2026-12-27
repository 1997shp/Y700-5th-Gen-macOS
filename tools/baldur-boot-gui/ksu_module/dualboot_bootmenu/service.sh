#!/system/bin/sh
while [ "$(getprop sys.boot_completed)" != "1" ]; do
  sleep 2
done
sleep 8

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

  BOOT_A_DEV=$(readlink -f /dev/block/by-name/boot_a)
  BOOT_LUN=$(echo "$BOOT_A_DEV" | sed 's/[0-9]*$//')
  echo "Resolved boot_a=$BOOT_A_DEV -> BOOT_LUN=$BOOT_LUN"
  if [ -z "$BOOT_LUN" ] || [ ! -b "$BOOT_LUN" ]; then
    echo "ERROR: Invalid BOOT_LUN='$BOOT_LUN'!"
    exit 1
  fi

  service call android.hardware.boot.IBootControl/default 9 i32 1
  blockdev --flushbufs "$BOOT_LUN"

  DRY_OUT=$(/data/adb/baldur-set-tries1 "$BOOT_LUN" --dry 2>&1)
  echo "$DRY_OUT"
  if ! echo "$DRY_OUT" | grep -q "DRY RUN OK"; then
    echo "ERROR: --dry gate failed; reverting active slot to 0!"
    service call android.hardware.boot.IBootControl/default 9 i32 0
    exit 1
  fi

  SET_OUT=$(/data/adb/baldur-set-tries1 "$BOOT_LUN" 2>&1)
  echo "$SET_OUT"
  if ! echo "$SET_OUT" | grep -q "SET_TRIES1_OK!"; then
    echo "ERROR: baldur-set-tries1 failed; reverting active slot to 0!"
    service call android.hardware.boot.IBootControl/default 9 i32 0
    exit 1
  fi
  blockdev --flushbufs "$BOOT_LUN"
  echo "ARMED_OK: Next reboot/power-on will launch BaldurBootGui.efi (Android / macOS)."
} >"$LOG" 2>&1
