#!/bin/bash
# pi_healthcheck.sh — verify the home automation stack is healthy.
# Pure read-only diagnostics. Safe to run any time, including from cron.
#
# Optional: create ~/.pi_healthcheck.env with one MQTT credential so the
# script can run authenticated tests (broker auth + Z2M bridge state).
#   chmod 600 ~/.pi_healthcheck.env
#   contents:
#     MQTT_TEST_USER="herwig"
#     MQTT_TEST_PASS="<your-herwig-mqtt-password>"
# Without this file, auth-requiring checks are skipped (not failed).
#
# Exit code: 0 if all checks PASS or WARN/SKIP, non-zero == number of FAILs.

set -uo pipefail

# ============================================================
# Colors and counters
# ============================================================
if [ -t 1 ]; then
    RED=$(tput setaf 1)
    GREEN=$(tput setaf 2)
    YELLOW=$(tput setaf 3)
    GRAY=$(tput setaf 8 2>/dev/null || tput setaf 7)
    BOLD=$(tput bold)
    RESET=$(tput sgr0)
else
    RED= GREEN= YELLOW= GRAY= BOLD= RESET=
fi

PASS_COUNT=0
FAIL_COUNT=0
WARN_COUNT=0
SKIP_COUNT=0

pass() { echo "  ${GREEN}[ PASS ]${RESET} $1"; PASS_COUNT=$((PASS_COUNT+1)); }
fail() {
    echo "  ${RED}[ FAIL ]${RESET} $1"
    [ -n "${2:-}" ] && echo "           ${GRAY}$2${RESET}"
    FAIL_COUNT=$((FAIL_COUNT+1))
}
warn() {
    echo "  ${YELLOW}[ WARN ]${RESET} $1"
    [ -n "${2:-}" ] && echo "           ${GRAY}$2${RESET}"
    WARN_COUNT=$((WARN_COUNT+1))
}
skip() {
    echo "  ${GRAY}[ SKIP ]${RESET} $1"
    [ -n "${2:-}" ] && echo "           ${GRAY}$2${RESET}"
    SKIP_COUNT=$((SKIP_COUNT+1))
}
section() { echo ""; echo "${BOLD}── $1 ──${RESET}"; }

# Helper: check a systemd unit is active AND enabled
check_service() {
    local unit="$1"
    local active enabled
    active=$(systemctl is-active "$unit" 2>&1)
    enabled=$(systemctl is-enabled "$unit" 2>&1)

    if [ "$active" = "active" ]; then
        pass "$unit is running"
    else
        fail "$unit is NOT running" "is-active = $active"
        return 1
    fi

    if [ "$enabled" = "enabled" ]; then
        pass "$unit is enabled (auto-start on boot)"
    else
        warn "$unit is NOT enabled" "is-enabled = $enabled  →  won't auto-start after reboot"
    fi
    return 0
}

# Helper: check something is listening on a TCP port
check_port() {
    local port="$1"
    local label="$2"
    if ss -tlnH 2>/dev/null | awk '{print $4}' | grep -qE ":${port}\$"; then
        pass "$label is listening on port $port"
    else
        fail "$label is NOT listening on port $port"
    fi
}

# ============================================================
# Header + optional credentials
# ============================================================
echo ""
echo "${BOLD}Pi-HTA health check — $(date)${RESET}"
echo "Host: $(hostname)   User: $(whoami)"

CREDS_FILE="$HOME/.pi_healthcheck.env"
MQTT_TEST_USER=""
MQTT_TEST_PASS=""
if [ -f "$CREDS_FILE" ]; then
    # shellcheck disable=SC1090
    source "$CREDS_FILE"
fi
HAVE_CREDS=0
if [ -n "$MQTT_TEST_USER" ] && [ -n "$MQTT_TEST_PASS" ]; then
    HAVE_CREDS=1
fi

# ============================================================
# 1. System health
# ============================================================
section "1. System health"

# Throttling history (Pi-specific). 0x0 = no PSU/thermal events ever.
if command -v vcgencmd >/dev/null 2>&1; then
    throttled=$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)
    if [ "$throttled" = "0x0" ]; then
        pass "No throttling events since boot (get_throttled = 0x0)"
    else
        warn "Throttling history present" "get_throttled = $throttled  →  PSU under-voltage or thermal event has occurred"
    fi

    temp=$(vcgencmd measure_temp 2>/dev/null | sed "s/temp=//;s/'C//")
    temp_int=${temp%.*}
    if [ -z "$temp_int" ]; then
        warn "Could not read CPU temperature" "vcgencmd measure_temp returned nothing"
    elif [ "$temp_int" -lt 70 ]; then
        pass "CPU temperature OK (${temp}°C)"
    elif [ "${temp_int:-0}" -lt 80 ]; then
        warn "CPU temperature elevated" "${temp}°C  →  check fan / airflow"
    else
        fail "CPU temperature too high" "${temp}°C  →  thermal throttling imminent"
    fi
else
    skip "vcgencmd not available (not a Pi?)"
fi

# Disk free on root
disk_avail_kb=$(df -k / | awk 'NR==2 {print $4}')
disk_avail_gb=$((disk_avail_kb / 1024 / 1024))
if [ "$disk_avail_gb" -ge 5 ]; then
    pass "Root filesystem has ${disk_avail_gb} GB free"
elif [ "$disk_avail_gb" -ge 1 ]; then
    warn "Root filesystem low on space" "${disk_avail_gb} GB free"
else
    fail "Root filesystem critically full" "${disk_avail_gb} GB free"
fi

# Critical kernel errors since boot
err_count=$(journalctl -p err -b --no-pager 2>/dev/null | wc -l)
# journalctl prints a header line even on empty output; treat <=2 lines as clean
if [ "$err_count" -le 2 ]; then
    pass "No critical errors in journal since boot"
else
    warn "Journal contains $err_count error-level lines since boot" "review with: journalctl -p err -b --no-pager"
fi

# ============================================================
# 2. Tailscale
# ============================================================
section "2. Tailscale"

check_service tailscaled

if command -v tailscale >/dev/null 2>&1; then
    if tailscale status >/dev/null 2>&1; then
        ts_ip=$(tailscale ip -4 2>/dev/null | head -1)
        if [ -n "$ts_ip" ]; then
            pass "Tailscale logged in, tailnet IP = $ts_ip"
        else
            warn "Tailscale running but no IPv4 address"
        fi
    else
        fail "Tailscale not logged in" "run: sudo tailscale up"
    fi
else
    fail "tailscale CLI not found"
fi

# ============================================================
# 3. Mosquitto
# ============================================================
section "3. Mosquitto"

check_service mosquitto
check_port 1883 "Mosquitto"

# Three expected MQTT users
if [ -r /etc/mosquitto/passwd ] || sudo -n cat /etc/mosquitto/passwd >/dev/null 2>&1; then
    if users=$(sudo -n cat /etc/mosquitto/passwd 2>/dev/null | cut -d: -f1 | sort | tr '\n' ' '); then
        for expected in herwig spinning_globe zigbee2mqtt homeassistant; do
            if echo " $users " | grep -q " $expected "; then
                pass "MQTT user '$expected' exists"
            else
                fail "MQTT user '$expected' missing from /etc/mosquitto/passwd"
            fi
        done
    else
        skip "Cannot read /etc/mosquitto/passwd" \
             "grant: herwig ALL=(root) NOPASSWD: /bin/cat /etc/mosquitto/passwd"
    fi
else
    skip "Cannot read /etc/mosquitto/passwd (need sudo)"
fi

# Live auth test
if [ "$HAVE_CREDS" = "1" ]; then
    if out=$(timeout 3 mosquitto_sub -h localhost -t '$SYS/broker/version' \
                -u "$MQTT_TEST_USER" -P "$MQTT_TEST_PASS" -C 1 2>&1); then
        if echo "$out" | grep -qi mosquitto; then
            pass "MQTT auth works ($MQTT_TEST_USER) — broker reports: $out"
        else
            warn "MQTT auth returned unexpected output" "$out"
        fi
    else
        fail "MQTT auth failed for user '$MQTT_TEST_USER'" "$out"
    fi
else
    skip "MQTT auth test (no credentials in $CREDS_FILE)"
fi

# ============================================================
# 4. Node-RED
# ============================================================
section "4. Node-RED"

check_service nodered
check_port 1880 "Node-RED"

SETTINGS="$HOME/.node-red/settings.js"
if [ -r "$SETTINGS" ]; then
    # A directive is "set" if the line is uncommented and contains a value
    is_set() {
        # match a line starting (after optional whitespace) with the key — not //
        grep -E "^[[:space:]]*$1[[:space:]]*:" "$SETTINGS" | grep -vqE "^[[:space:]]*//"
    }
    if is_set credentialSecret; then
        pass "Node-RED credentialSecret is set"
    else
        fail "Node-RED credentialSecret is NOT set" "flow credentials are unencrypted"
    fi
    if is_set adminAuth; then
        pass "Node-RED adminAuth is set (login required)"
    else
        fail "Node-RED adminAuth is NOT set" "editor is open to the network"
    fi
    if is_set contextStorage; then
        pass "Node-RED contextStorage is set (persistence enabled)"
    else
        warn "Node-RED contextStorage is NOT set" "context vars lost on restart"
    fi
else
    fail "Cannot read $SETTINGS"
fi

# ============================================================
# 5. Zigbee2MQTT (and Sonoff dongle)
# ============================================================
section "5. Zigbee2MQTT"

# Dongle present on USB (Sonoff ZBDongle-E uses Silicon Labs CP2102N, 10c4:ea60)
if dongle_line=$(lsusb -d 10c4:ea60 2>/dev/null) && [ -n "$dongle_line" ]; then
    pass "Sonoff dongle detected on USB ($dongle_line)"
else
    fail "Sonoff dongle NOT detected on USB" "no device with USB ID 10c4:ea60"
fi

# Stable serial path
sonoff_link=$(ls /dev/serial/by-id/ 2>/dev/null | grep -i sonoff | head -1)
if [ -n "$sonoff_link" ]; then
    pass "Stable serial path exists: /dev/serial/by-id/$sonoff_link"
else
    fail "No stable serial path for the dongle" "expected: /dev/serial/by-id/usb-Itead_Sonoff_*"
fi

check_service zigbee2mqtt
check_port 8080 "Z2M frontend"

# Watchdog (Type=notify) — check via systemd properties, not status text
notify_state=$(systemctl show -p NotifyAccess --value zigbee2mqtt 2>/dev/null)
if [ "$notify_state" = "main" ] || [ "$notify_state" = "all" ]; then
    pass "Z2M is using systemd notify protocol (watchdog active)"
else
    skip "Z2M not configured for systemd notify (NotifyAccess=$notify_state)"
fi

# End-to-end pipeline test (two stages)
if [ "$HAVE_CREDS" = "1" ]; then
    # Stage A — retained bridge/state should be "online"
    bridge_state=$(timeout 3 mosquitto_sub -h localhost -t 'zigbee2mqtt/bridge/state' \
                       -u "$MQTT_TEST_USER" -P "$MQTT_TEST_PASS" -C 1 2>/dev/null)
    if echo "$bridge_state" | grep -q '"online"'; then
        pass "Z2M retained bridge/state = online"
    else
        warn "Z2M retained bridge/state is not 'online'" "received: ${bridge_state:-<empty>}"
    fi

    # Stage B — request a live health_check, prove Z2M is actively responding NOW
    # Subscribe in background, then publish the request, then wait for response
    response_file=$(mktemp)
    timeout 5 mosquitto_sub -h localhost -t 'zigbee2mqtt/bridge/response/health_check' \
        -u "$MQTT_TEST_USER" -P "$MQTT_TEST_PASS" -C 1 > "$response_file" 2>/dev/null &
    sub_pid=$!
    sleep 0.5  # give the subscriber time to connect before we publish
    mosquitto_pub -h localhost -t 'zigbee2mqtt/bridge/request/health_check' -m '' \
        -u "$MQTT_TEST_USER" -P "$MQTT_TEST_PASS" 2>/dev/null
    wait "$sub_pid" 2>/dev/null
    response=$(cat "$response_file")
    rm -f "$response_file"

    if echo "$response" | grep -q '"healthy":true'; then
        pass "Z2M responded to live health_check (end-to-end pipeline OK)"
    elif [ -n "$response" ]; then
        warn "Z2M responded but not healthy" "$response"
    else
        fail "Z2M did not respond to health_check within 5s" "process may be hung or not connected to broker"
    fi
else
    skip "Z2M end-to-end pipeline test (no credentials in $CREDS_FILE)"
fi

# ============================================================
# 6. Docker + Home Assistant
# ============================================================
section "6. Docker + Home Assistant"

# Docker daemon running
if command -v docker >/dev/null 2>&1; then
    if docker info >/dev/null 2>&1; then
        pass "Docker daemon is running"
        docker_ver=$(docker version --format '{{.Server.Version}}' 2>/dev/null)
        pass "Docker version: $docker_ver"
    else
        fail "Docker daemon is not responding" "try: sudo systemctl start docker"
    fi
else
    fail "docker CLI not found"
fi

# Docker service enabled at boot
check_service docker

# HA container running
if command -v docker >/dev/null 2>&1; then
    ha_status=$(docker inspect --format '{{.State.Status}}' homeassistant 2>/dev/null)
    ha_restart=$(docker inspect --format '{{.RestartCount}}' homeassistant 2>/dev/null)
    if [ "$ha_status" = "running" ]; then
        pass "Home Assistant container is running"
        if [ "${ha_restart:-0}" -gt 5 ]; then
            warn "HA container has restarted ${ha_restart} times" "check logs: docker logs homeassistant --tail 50"
        elif [ "${ha_restart:-0}" -gt 0 ]; then
            pass "HA container restart count: ${ha_restart} (acceptable)"
        else
            pass "HA container restart count: 0"
        fi
    elif [ -z "$ha_status" ]; then
        fail "Home Assistant container not found" "run: cd /opt/homeassistant && docker compose up -d"
    else
        fail "Home Assistant container status: $ha_status" "run: docker logs homeassistant --tail 50"
    fi
fi

# HA API responding (deeper than just HTTP — confirms backend is functional)
# NOTE: no -f here. /api/ returns HTTP 401 without a token, which is a *healthy*
# response: it proves the API is listening and rejecting unauthenticated calls.
# With -f, curl would treat that 401 as an error and discard the body, so this
# check warned permanently on a perfectly working system.
# Accepts either response as proof the API is alive:
#   "401: Unauthorized"        — no token supplied (this is the normal case)
#   {"message":"API running."} — a token was supplied and accepted
if api_response=$(curl -s --max-time 5 http://localhost:8123/api/ 2>/dev/null) \
   && [ -n "$api_response" ]; then
    if echo "$api_response" | grep -qiE '401|"message"'; then
        pass "Home Assistant API responding on port 8123"
    else
        warn "Home Assistant HTTP up but API response unexpected" "got: $api_response"
    fi
else
    warn "Home Assistant API not responding on port 8123" "no response from /api/ within 5s"
fi

# docker-compose.yml present
if [ -f /opt/homeassistant/docker-compose.yml ]; then
    pass "docker-compose.yml found at /opt/homeassistant/docker-compose.yml"
else
    fail "docker-compose.yml missing" "expected: /opt/homeassistant/docker-compose.yml"
fi

# ha-composite-tracker present (required for presence detection)
if [ -d "/opt/homeassistant/config/custom_components/composite" ]; then
    pass "custom_components: ha-composite-tracker present"
else
    fail "custom_components: ha-composite-tracker MISSING" \
         "presence detection will not work — reinstall via HACS"
fi

# ============================================================
# 7. NUT / UPS (Eaton 3S700F Gen2)
# ============================================================
section "7. NUT / UPS (Eaton 3S)"

UPS="eaton3s"

if ! command -v upsc >/dev/null 2>&1; then
    skip "NUT not installed (upsc not found) — skipping UPS checks"
else
    # --- The three layers: active AND enabled (boot-persistent) ---
    check_service "nut-driver@${UPS}"
    check_service nut-server
    check_service nut-monitor

    # --- Live data path: driver -> upsd -> upsc (read-only, unauthenticated) ---
    # Fetch the whole variable set once, parse fields from it.
    ups_dump=$(upsc "$UPS" 2>/dev/null)
    upsval() { echo "$ups_dump" | awk -F': ' -v k="$1" '$1==k {print $2; exit}'; }

    if [ -z "$ups_dump" ]; then
        fail "Cannot read any data from $UPS" "upsd unreachable or driver down — try: upsc $UPS"
    else
        status=$(upsval ups.status)
        if echo "$status" | grep -qw LB; then
            warn "UPS reports LOW BATTERY (ups.status = $status)" "at/over shutdown threshold — verify mains"
        elif echo "$status" | grep -qw OB; then
            warn "UPS is ON BATTERY (ups.status = $status)" "mains is out right now"
        elif echo "$status" | grep -qw OL; then
            pass "UPS on line power (ups.status = $status)"
        else
            warn "UPS status unrecognized" "ups.status = ${status:-<empty>}"
        fi

        # Battery charge (informational)
        charge=$(upsval battery.charge)
        if [ -n "$charge" ]; then
            if [ "$charge" -ge 50 ] 2>/dev/null; then
                pass "Battery charge ${charge}%"
            else
                warn "Battery charge only ${charge}%" "recharging after an outage, or a degrading battery if it stays here"
            fi
        fi

        # --- Shutdown policy intact (config-drift guard) ---
        # Without ignorelb, the 50% override is silently ignored and the
        # UPS's 20% hardware limit governs instead — so check all three.
        ilb=$(upsval driver.flag.ignorelb)
        clow=$(upsval battery.charge.low)
        rlow=$(upsval battery.runtime.low)
        if [ "$ilb" = "enabled" ] && [ "$clow" = "50" ] && [ "$rlow" = "-1" ]; then
            pass "Shutdown policy intact (ignorelb on, charge.low=50, runtime.low=-1)"
        else
            warn "Shutdown policy drift" \
                 "ignorelb=$ilb charge.low=$clow runtime.low=$rlow (expected enabled / 50 / -1)"
        fi
    fi

    # --- upsmon process pair (privileged parent + polling child) ---
    upsmon_n=$(pgrep -x upsmon | wc -l)
    if [ "$upsmon_n" -ge 2 ]; then
        pass "upsmon running as a pair (parent + polling child)"
    elif [ "$upsmon_n" -eq 1 ]; then
        warn "Only one upsmon process running" "polling child may have died — check: journalctl -u nut-monitor -b"
    else
        fail "upsmon not running"
    fi

    # --- upsmon authenticated to upsd (server-side proof) ---
    # check_service can't catch a bad password: upsmon stays "active" and just
    # retries. The server's login record is what actually proves auth works.
    nutsrv_log=$(journalctl -u nut-server -b --no-pager 2>/dev/null)
    if [ -z "$nutsrv_log" ]; then
        skip "Cannot read nut-server journal to confirm upsmon login"
    elif echo "$nutsrv_log" | grep -q 'logged into UPS'; then
        pass "upsmon authenticated to upsd (login recorded this boot)"
    else
        warn "No upsmon login recorded by upsd this boot" \
             "possible auth drift — check: journalctl -u nut-monitor -b | tail"
    fi

    # --- Killpower hand-off hook present ---
    hook=/usr/lib/systemd/system-shutdown/nutshutdown
    if [ -x "$hook" ]; then
        pass "Killpower hook present and executable"
    elif [ -e "$hook" ]; then
        warn "Killpower hook present but NOT executable" "$hook"
    else
        fail "Killpower hook MISSING" "UPS won't be told to cut power at shutdown — expected $hook"
    fi

    # --- Stale killpower flag (NUT clears it on boot; presence is abnormal) ---
    if [ -e /etc/killpower ]; then
        warn "Stale /etc/killpower flag present" \
             "NUT clears it on boot, so this is abnormal; if running normally, remove: sudo rm /etc/killpower"
    else
        pass "No stale /etc/killpower flag"
    fi

    # --- Persistent journal (so power-event logs survive the reboot) ---
    if [ -d /var/log/journal ] && [ -n "$(ls -A /var/log/journal 2>/dev/null)" ]; then
        pass "Journald is persistent (power-event logs survive reboot)"
    else
        warn "Journald is volatile (RAM only)" \
             "previous-boot logs lost on reboot — enable persistence (see NUT cheatsheet §10)"
    fi
fi

# ============================================================
# 8. Network / WiFi watchdog
# ============================================================
# Added 20 Oct 2026. On 18 Oct a router restart made a WPA handshake time
# out; NetworkManager treated it as a wrong password ("no secrets") and
# never retried — wlan0 stayed down for two days without anything noticing.
# These checks would have caught it. See PI-HTA_wifi-watchdog_cheatsheet.md.
section "8. Network / WiFi"

# --- wlan0 associated? ---
# WARN, not FAIL: in home 1 eth0 can carry the traffic. (In home 2 WiFi is
# the ONLY link — but then this check couldn't be read remotely anyway.)
wlan_state=$(nmcli -t -f DEVICE,STATE dev 2>/dev/null | awk -F: '$1=="wlan0"{print $2}')
if [ "$wlan_state" = "connected" ]; then
    wlan_conn=$(nmcli -t -f DEVICE,CONNECTION dev 2>/dev/null | awk -F: '$1=="wlan0"{print $2}')
    wlan_ip=$(ip -4 -br addr show wlan0 2>/dev/null | awk '{print $3}')
    pass "wlan0 connected to '$wlan_conn' (${wlan_ip:-no IPv4})"
else
    warn "wlan0 is ${wlan_state:-<not found>}" \
         "watchdog retries every 5 min — check: journalctl -t wifi-watchdog --no-pager"
fi

# --- The watchdog itself: timer active + enabled, script present ---
check_service wifi-watchdog.timer

# The script must exist, be executable, AND be the file the service actually
# runs (ExecStart). One check, so a rename that misses one side is caught.
wd_script=/usr/local/sbin/wifi-watchdog-auto.sh
wd_exec=$(systemctl cat wifi-watchdog.service 2>/dev/null | awk -F= '/^ExecStart=/{print $2; exit}')
if [ ! -e "$wd_script" ]; then
    fail "WiFi watchdog script MISSING ($wd_script)" "timer fires but does nothing"
elif [ ! -x "$wd_script" ]; then
    warn "WiFi watchdog script NOT executable ($wd_script)" "fix: sudo chmod 755 $wd_script"
elif [ "$wd_exec" != "$wd_script" ]; then
    fail "WiFi watchdog service runs the wrong file" \
         "ExecStart = ${wd_exec:-<none>}, expected $wd_script — see PI-HTA_wifi-watchdog_cheatsheet.md §5"
else
    pass "WiFi watchdog script present, executable and run by the service ($wd_script)"
fi

# --- WiFi passwords stored in the profiles (config-drift guard) ---
# psk-flags 0 = password kept in the profile. Anything else means NM expects
# an agent to supply it — and a headless Pi has none, so it can never join.
for prof in homeNet1 homeNet2; do
    flags=$(nmcli -g 802-11-wireless-security.psk-flags con show "$prof" 2>/dev/null)
    if [ "$flags" = "0" ]; then
        pass "WiFi profile '$prof' stores its password (psk-flags=0)"
    elif [ -z "$flags" ]; then
        fail "WiFi profile '$prof' not found" "without it the Pi cannot join that home's WiFi"
    else
        warn "WiFi profile '$prof' does not store its password (psk-flags=$flags)" \
             "a headless Pi has no agent to supply it — see PI-HTA_wifi-watchdog_cheatsheet.md §8"
    fi
done

# ============================================================
# Summary
# ============================================================
echo ""
echo "${BOLD}── Summary ──${RESET}"
echo "  ${GREEN}PASS${RESET}: $PASS_COUNT"
echo "  ${RED}FAIL${RESET}: $FAIL_COUNT"
echo "  ${YELLOW}WARN${RESET}: $WARN_COUNT"
echo "  ${GRAY}SKIP${RESET}: $SKIP_COUNT"
echo ""

if [ "$FAIL_COUNT" -eq 0 ]; then
    echo "${GREEN}${BOLD}Stack is healthy.${RESET}"
    exit 0
else
    echo "${RED}${BOLD}$FAIL_COUNT check(s) FAILED — see details above.${RESET}"
    # Cap exit code at 255 (POSIX limit)
    [ "$FAIL_COUNT" -gt 255 ] && FAIL_COUNT=255
    exit "$FAIL_COUNT"
fi
