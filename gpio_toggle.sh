#!/bin/bash
# Switch the relay outputs on GPIO 23, 24 and 25 by typing commands.
#   23 1   -> GPIO 23 ON        23 0   -> GPIO 23 OFF
#   24 1 / 24 0  (ALARM)        25 1 / 25 0  (UNCLAMP - table unclamps!)
#   all 0  -> all OFF           s      -> show state      q -> quit
#   auto   -> all ON 10 s / all OFF 10 s, repeating until Ctrl+C
#   auto 5 3 -> all ON 5 s / all OFF 3 s
# Start straight in auto mode:  ./gpio_toggle.sh auto   (or: auto 5 3)
# The relay board is active-LOW: "dl" = relay ON, "dh" = relay OFF.
# Stop jamun first (sudo systemctl stop jamun) - it owns the pins otherwise.

PINS="23 24 25"
declare -A NAME=([23]="FINISH" [24]="ALARM" [25]="UNCLAMP")
declare -A STATE

if command -v pinctrl >/dev/null 2>&1; then
  TOOL=pinctrl
else
  TOOL=raspi-gpio
fi

set_pin() {   # $1 = pin, $2 = 1/0
  if [ "$2" = "1" ]; then
    $TOOL set "$1" op dl; STATE[$1]=ON
  else
    $TOOL set "$1" op dh; STATE[$1]=OFF
  fi
  echo "$(date +%T)  GPIO $1 (${NAME[$1]}) ${STATE[$1]}"
}

show() {
  for p in $PINS; do echo "  GPIO $p (${NAME[$p]}): ${STATE[$p]}"; done
}

auto_cycle() {   # $1 = seconds ON, $2 = seconds OFF
  local on=${1:-10} off=${2:-10} n=0
  echo "AUTO: all ON ${on}s / all OFF ${off}s, repeating. Ctrl+C to stop (all OFF)."
  while true; do
    n=$((n + 1))
    echo "--- cycle $n"
    for p in $PINS; do set_pin "$p" 1; done
    sleep "$on"
    for p in $PINS; do set_pin "$p" 0; done
    sleep "$off"
  done
}

safe_off() {
  for p in $PINS; do
    $TOOL set "$p" op dh      # relay OFF
    $TOOL set "$p" ip pu      # input with pull-up (stays OFF)
  done
  echo
  echo "GPIO $PINS left OFF. Bye."
  exit 0
}
trap safe_off INT TERM

for p in $PINS; do $TOOL set "$p" op dh; STATE[$p]=OFF; done
echo "GPIO 23 (FINISH), 24 (ALARM), 25 (UNCLAMP) ready - all OFF."
if [ "$1" = "auto" ]; then
  auto_cycle "$2" "$3"
fi
echo "Type: <pin> <1|0>  e.g. '23 1', 'all 0', 'auto', 's' = state, 'q' = quit."
while true; do
  read -r -p "> " pin val extra || safe_off
  case "$pin" in
    q|Q) safe_off ;;
    s|S) show ;;
    auto) auto_cycle "$val" "$extra" ;;
    "") ;;
    all)
      if [ "$val" = "0" ] || [ "$val" = "1" ]; then
        for p in $PINS; do set_pin "$p" "$val"; done
      else
        echo "Type 'all 1' or 'all 0'"
      fi ;;
    23|24|25)
      if [ "$val" = "0" ] || [ "$val" = "1" ]; then
        set_pin "$pin" "$val"
      else
        echo "Type '$pin 1' or '$pin 0'"
      fi ;;
    *) echo "Pins: 23, 24, 25 (or 'all'). Example: 23 1" ;;
  esac
done