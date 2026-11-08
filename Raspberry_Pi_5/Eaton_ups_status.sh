#!/usr/bin/env bash
# Eaton_ups_status.sh — UPS battery status, battery health indicators, power-outage history
# PI-HTA · Eaton 3S700F Gen2 via NUT (UPS name: eaton3s)
#
# Read-only. Run as your normal user — no sudo needed:
#   Eaton_ups_status.sh        # shows the last 10 power events
#   Eaton_ups_status.sh 30     # shows the last 30
# From Windows:  ssh pi "~/scripts/Eaton_ups_status.sh"   (full path: ~/scripts is not on PATH for ssh commands)

set -uo pipefail

UPS="eaton3s@localhost"
BATTERY_INSTALLED="2026-06-10"   # date the current battery went into service, YYYY-MM-DD — fill in once
MAX_EVENTS="${1:-10}"

hr() { printf '\n== %s ==\n' "$1"; }

# ---------------------------------------------------------------------------
# Read all UPS variables once
# ---------------------------------------------------------------------------
DUMP=$(upsc "$UPS" 2>/dev/null)
if [[ -z "$DUMP" ]]; then
  echo "ERROR: no data from 'upsc $UPS'."
  echo "       Check: systemctl is-active nut-driver@eaton3s nut-server nut-monitor"
  exit 1
fi

get()  { awk -F': ' -v k="$1" '$1==k {print $2; exit}' <<<"$DUMP"; }
line() { printf '  %-22s %s\n' "$1" "$2"; }
show() { local v; v=$(get "$2"); [[ -n "$v" ]] && line "$1" "$v${3:-}"; return 0; }

# ---------------------------------------------------------------------------
# 1. Battery status
# ---------------------------------------------------------------------------
hr "Battery status  ($(date '+%Y-%m-%d %H:%M'))"

STATUS=$(get ups.status)
desc=""
for f in $STATUS; do
  case $f in
    OL)      d="on mains" ;;
    OB)      d="ON BATTERY" ;;
    LB)      d="LOW BATTERY" ;;
    RB)      d="REPLACE BATTERY" ;;
    CHRG)    d="charging" ;;
    DISCHRG) d="discharging" ;;
    FSD)     d="forced shutdown in progress" ;;
    OVER)    d="OVERLOAD" ;;
    TRIM)    d="trimming high mains voltage" ;;
    BOOST)   d="boosting low mains voltage" ;;
    BYPASS)  d="on bypass" ;;
    CAL)     d="calibrating" ;;
    OFF)     d="output off" ;;
    *)       d="$f" ;;
  esac
  desc+="${desc:+, }$d"
done
line "Status" "$STATUS  ($desc)"

show "Charge"             battery.charge     " %"
show "Shutdown threshold" battery.charge.low " %"
rt=$(get battery.runtime)
if [[ "$rt" =~ ^[0-9]+$ ]]; then
  line "Runtime estimate" "$((rt / 60)) min to empty at current load (UPS's own estimate)"
fi
show "Load"            ups.load        " %"
show "Real power"      ups.realpower   " W"
show "Battery voltage" battery.voltage " V"
show "Input voltage"   input.voltage   " V"
show "Output voltage"  output.voltage  " V"

# ---------------------------------------------------------------------------
# 2. Battery health
# ---------------------------------------------------------------------------
hr "Battery health"

if [[ " $STATUS " == *" RB "* ]]; then
  line "Replace-battery flag" "!! SET — the UPS itself says the battery needs replacing"
else
  line "Replace-battery flag" "not set (OK)"
fi

charge=$(get battery.charge)
if [[ " $STATUS " == *" OL "* && "$charge" =~ ^[0-9]+$ && "$charge" -lt 100 ]]; then
  # The 3S never reports CHRG, so judge by how recently mains came back instead.
  now=$(date +%s)
  boot=$(( now - $(cut -d. -f1 /proc/uptime) ))
  back=$(journalctl -u nut-monitor -o short-unix -q --no-pager 2>/dev/null \
         | grep 'on line power' | tail -n 1 | cut -d' ' -f1)
  back=${back%%.*}
  if [[ -n "$back" ]] && (( now - back < 86400 )); then
    line "Charge on mains" "$charge % — recharging after the outage that ended $(date -d "@$back" '+%d/%m %H:%M') (normal)"
  elif (( now - boot < 86400 )); then
    line "Charge on mains" "$charge % — recharging since the Pi booted $(date -d "@$boot" '+%d/%m %H:%M') (normal)"
  else
    line "Charge on mains" "$charge % with no outage or reboot in the last 24 h — worth watching"
  fi
fi

show "Self-test result" ups.test.result
show "Battery mfr date" battery.mfr.date
show "Battery date"     battery.date
show "Battery type"     battery.type

if [[ -n "$BATTERY_INSTALLED" ]]; then
  if inst=$(date -d "$BATTERY_INSTALLED" +%s 2>/dev/null); then
    months=$(( ($(date +%s) - inst) / 2629746 ))
    line "Battery in service" "since $BATTERY_INSTALLED ($months months; lead-acid UPS batteries typically last 3-5 years)"
  else
    line "Battery in service" "BATTERY_INSTALLED='$BATTERY_INSTALLED' is not a valid date (use YYYY-MM-DD)"
  fi
else
  line "Battery in service" "not set — edit BATTERY_INSTALLED at the top of this script"
fi

# ---------------------------------------------------------------------------
# 3. Power-event history (from upsmon's lines in the system journal)
# ---------------------------------------------------------------------------
hr "Power events (newest first)"

if ! id -nG | grep -qwE 'adm|systemd-journal|root'; then
  echo "  Cannot read the system journal as $(id -un) — run with sudo."
  exit 0
fi

fmt() { date -d "@$1" '+%Y-%m-%d %H:%M:%S'; }
dur() {
  local s=$1
  if   (( s < 60 ));   then printf '%d s' "$s"
  elif (( s < 3600 )); then printf '%d min %02d s' $((s / 60)) $((s % 60))
  else                      printf '%d h %02d min' $((s / 3600)) $((s % 3600 / 60))
  fi
}

EVENTS=$(journalctl -u nut-monitor -o short-unix --no-pager -q 2>/dev/null \
         | grep -E 'on battery|on line power|battery is low|power-fail shutdown|needs to be replaced')

out=()        # one entry per event, oldest first
start=""      # epoch of the "on battery" that is still open
low=""        # was "battery is low" seen during the open outage?
shut=""       # did a shutdown happen during the open outage?

close_open() {   # close an outage whose "on line power" never got logged
  local how="end not logged (Pi was off or restarted)"
  [[ -n "$shut" ]] && how="ended in a UPS-triggered shutdown"
  out+=("$(fmt "$start")  outage — $how${low:+, battery reached threshold}")
  start=""; low=""; shut=""
}

while read -r ts rest; do
  [[ -z "${ts:-}" ]] && continue
  t=${ts%%.*}
  case "$rest" in
    *"on battery"*)
      [[ -n "$start" ]] && close_open
      start=$t ;;
    *"on line power"*)
      if [[ -n "$start" ]]; then
        out+=("$(fmt "$start")  outage, $(dur $((t - start)))${low:+ — battery reached threshold}")
        start=""; low=""; shut=""
      fi ;;
    *"battery is low"*)
      [[ -n "$start" ]] && low=1 ;;
    *"power-fail shutdown"*)
      if [[ -n "$start" ]]; then shut=1
      else out+=("$(fmt "$t")  forced shutdown with mains present (e.g. 'upsmon -c fsd' test)")
      fi ;;
    *"needs to be replaced"*)
      out+=("$(fmt "$t")  UPS reported: battery needs to be replaced") ;;
  esac
done <<<"$EVENTS"

if [[ -n "$start" ]]; then
  if [[ " $STATUS " == *" OB "* ]]; then
    out+=("$(fmt "$start")  outage IN PROGRESS, $(dur $(( $(date +%s) - start ))) so far")
    start=""
  else
    close_open
  fi
fi

if (( ${#out[@]} == 0 )); then
  echo "  none recorded"
else
  for (( i = ${#out[@]} - 1, n = 0; i >= 0 && n < MAX_EVENTS; i--, n++ )); do
    echo "  ${out[i]}"
  done
  (( ${#out[@]} > MAX_EVENTS )) && echo "  ... ${#out[@]} events in total — run with a larger number to see more"
fi

# How far back does that history reach?
first=$(journalctl -q --no-pager -o short-unix 2>/dev/null | head -n 1 | cut -d' ' -f1)
boots=$(journalctl --list-boots --no-pager -q 2>/dev/null | wc -l)
echo
if [[ -n "$first" ]]; then
  echo "  History reaches back to $(fmt "${first%%.*}") ($boots boot(s) in the journal)."
fi
[[ -d /var/log/journal ]] || echo "  !! Journal is not persistent — history is lost at every reboot (NUT cheatsheet §10)."
echo "  Not seen: outages while the Pi was already off, and blips shorter than ~5 s (upsmon's poll interval)."
