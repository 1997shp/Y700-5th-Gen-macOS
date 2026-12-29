#!/bin/bash
# Host tests of package/Sm8750Dwc3: the gadget core against a DWC3 model (2 and 3 ports, each without and with the CDC-NCM network
# function; the ACM-only descriptors against their bytes from before it), NTB16 framing, the frame queue and the TX FIFO plan, the
# SMMU planner against an SMMU model, the input port's command parser and its reports against BaldurKeyboard's HID descriptors, the
# USB thread's wait tiers and the interrupt handler's decision (UsbIdle.h), the system sleep's steps and the QSCRATCH guard (UsbSleep.h),
# the controller hand-off's decisions (UsbHandoff.h), the cold start against a model of the USB hardware (UsbCold.h), the console's
# reader of the kernel log ring against racing writers (LogCursor.h).
#   package/Sm8750Dwc3/tests/run.sh [v]     v: print the gadget core's notes (the event trace) and the cold start's lines
set -euo pipefail
P=$(cd "$(dirname "$0")/.." && pwd)
X=$(cd "$P/../../../.." && pwd)
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
python3 -c '
import re, pathlib, sys
txt = pathlib.Path(sys.argv[1]).read_text()
m = re.search(r"(?ms)^\[usb\.repeater\].*?^tuning\s*=\s*(\[\[.*?\]\])", txt)
pairs = re.findall(r"\[(\s*0x[0-9a-fA-F]+|\d+)\s*,\s*(0x[0-9a-fA-F]+|\d+)\s*\]", m.group(1))
for r, v in pairs:
    print(f"{{{int(r, 0):#x},{int(v, 0):#x}}},")
' "$X/boards/baldur/board.toml" > "$T/BaldurUsbRepeater.inc"
for t in usb_gadget_host ncm_host smmu_stream_host hid_input_host usb_idle_host usb_sleep_host usb_handoff_host usb_cold_host log_cursor_host; do
  if [ "$t" = "hid_input_host" ] && [ ! -f "$P/../BaldurKeyboard/Wn8030Touchpad.h" ]; then
    echo "SKIP $t (Wn8030Touchpad.h not present in baldur xnu-kit)"
    continue
  fi
  c++ -std=c++20 -Wall -Wextra -Werror -I "$T" -I "$P" -I "$P/../BaldurKeyboard" -I "$P/../../../common/hid" "$P/tests/$t.cpp" -o "$T/$t"
  "$T/$t" "$@"
done
