#!/bin/bash
# ============================================================
# pi_snapshot.sh — capture current state of the Raspberry Pi
# ============================================================
# Records system info, network config, service status, and 
# selected configuration files into a snapshot folder.
# 
# Usage:
#   ./scripts/pi_snapshot.sh           → saves to ~/pi_snapshot/
#   ./scripts/pi_snapshot.sh /tmp/foo  → saves to /tmp/foo/
#
# Designed to be re-run periodically. Each run overwrites
# the previous snapshot in the same folder.
# 
# To extend (e.g., when Zigbee2MQTT is added), add new sections
# below following the same pattern.
# ============================================================

OUTDIR="${1:-$HOME/pi_snapshot}"

# Defensive: refuse to wipe dangerous paths
if [ -z "$OUTDIR" ] || [ "$OUTDIR" = "/" ] || [ "$OUTDIR" = "$HOME" ]; then
    echo "ERROR: refusing to clear suspicious OUTDIR='$OUTDIR'"
    exit 1
fi

# Clear any previous snapshot to ensure no stale files
if [ -d "$OUTDIR" ]; then
    sudo rm -rf "$OUTDIR"
fi
mkdir -p "$OUTDIR"

# ============================================================
# Helper functions
# ============================================================
# Capture a directory listing (ls -la) into the corresponding
# snapshot subfolder. Useful as a "what files were present at
# snapshot time" diagnostic.
# Usage: snapshot_listing <source-dir> <snapshot-subfolder>
snapshot_listing() {
    local src="$1"
    local dest="$2"
    if [ -d "$src" ]; then
        ls -la "$src" > "$OUTDIR/$dest/_directory_listing.txt" 2>&1
    else
        echo "Directory does not exist: $src" > "$OUTDIR/$dest/_directory_listing.txt"
    fi
}

# ============================================================
# Snapshot metadata
# ============================================================
echo "Snapshot created: $(date)" > "$OUTDIR/_snapshot_info.txt"
echo "Hostname: $(hostname)" >> "$OUTDIR/_snapshot_info.txt"

echo ""
echo "Capturing system info..."

# ============================================================
# System info
# ============================================================
{
    echo "=== /etc/os-release ==="
    cat /etc/os-release
    echo ""
    echo "=== uname -a ==="
    uname -a
    echo ""
    echo "=== hostnamectl ==="
    hostnamectl
    echo ""
    echo "=== Memory (free -h) ==="
    free -h
    echo ""
    echo "=== Disk (df -h) ==="
    df -h
    echo ""
    echo "=== Uptime ==="
    uptime
    echo ""
    echo "=== Docker version ==="
    docker version 2>/dev/null || echo "Docker not installed"
} > "$OUTDIR/system_info.txt"

# ============================================================
# Network config (no passwords)
# ============================================================
echo "Capturing network config..."
{
    echo "=== Known connections (nmcli) ==="
    nmcli connection show
    echo ""
    echo "=== Active connections ==="
    nmcli connection show --active
    echo ""
    echo "=== IP addresses ==="
    ip addr show
    echo ""
    echo "=== Routes ==="
    ip route show
    echo ""
    echo "=== /etc/hosts ==="
    cat /etc/hosts
    echo ""
    echo "=== /etc/netplan (listing only — NM stores netplan-eth0 here) ==="
    ls -l /etc/netplan/ 2>&1
} > "$OUTDIR/network_config.txt"

# ============================================================
# WiFi watchdog (reconnects wlan0 when NetworkManager gives up)
# ============================================================
# Added 20 Oct 2026 after the 18 Oct incident: a router restart caused a
# WPA handshake timeout, NM treated it as a wrong password ("no secrets")
# and never retried. See PI-HTA_wifi-watchdog_cheatsheet.md.
# All three files are world-readable — no sudo needed. A missing file is
# reported on screen rather than silently skipped.
echo "Capturing WiFi watchdog..."
mkdir -p "$OUTDIR/wifi-watchdog"
for f in /usr/local/sbin/wifi-watchdog-auto.sh \
         /etc/systemd/system/wifi-watchdog.service \
         /etc/systemd/system/wifi-watchdog.timer; do
    if [ -f "$f" ]; then
        cp "$f" "$OUTDIR/wifi-watchdog/"
    else
        echo "  WARNING: $f not found — not captured"
    fi
done
{
    echo "=== wifi-watchdog.timer ==="
    echo "is-enabled: $(systemctl is-enabled wifi-watchdog.timer 2>&1)"
    echo "is-active:  $(systemctl is-active wifi-watchdog.timer 2>&1)"
    echo ""
    echo "=== Last / next run ==="
    systemctl list-timers wifi-watchdog.timer --no-pager 2>&1
    echo ""
    echo "=== Recent watchdog actions (journal, last 20) ==="
    journalctl -t wifi-watchdog -n 20 --no-pager 2>&1
    echo ""
    echo "=== WiFi profiles: password stored in profile? (psk-flags 0 = yes) ==="
    for prof in homeNet1 homeNet2; do
        echo "$prof: psk-flags=$(nmcli -g 802-11-wireless-security.psk-flags con show "$prof" 2>&1)"
    done
} > "$OUTDIR/wifi-watchdog/status.txt"

# ============================================================
# Tailscale
# ============================================================
echo "Capturing Tailscale status..."
{
    echo "=== tailscale status ==="
    tailscale status 2>&1
    echo ""
    echo "=== tailscale ip -4 ==="
    tailscale ip -4 2>&1
} > "$OUTDIR/tailscale_status.txt"

# ============================================================
# systemd services we care about
# ============================================================
echo "Capturing service status..."
SERVICES="tailscaled mosquitto nodered zigbee2mqtt nut-server nut-monitor nut-driver@eaton3s wifi-watchdog.timer"
{
    for svc in $SERVICES; do
        echo "=== $svc ==="
        echo "is-enabled: $(systemctl is-enabled $svc 2>&1)"
        echo "is-active:  $(systemctl is-active $svc 2>&1)"
        echo ""
    done
} > "$OUTDIR/services_status.txt"

# ============================================================
# Mosquitto config
# ============================================================
echo "Capturing Mosquitto config..."
mkdir -p "$OUTDIR/mosquitto"
snapshot_listing "/etc/mosquitto" "mosquitto"
sudo cat /etc/mosquitto/mosquitto.conf > "$OUTDIR/mosquitto/mosquitto.conf" 2>/dev/null
sudo cp /etc/mosquitto/conf.d/*.conf "$OUTDIR/mosquitto/" 2>/dev/null

# ============================================================
# Node-RED config
# ============================================================
echo "Capturing Node-RED config..."
mkdir -p "$OUTDIR/nodered"
snapshot_listing "$HOME/.node-red" "nodered"

cp "$HOME/.node-red/Spinning globe flows.json" "$OUTDIR/nodered/" 2>/dev/null
cp "$HOME/.node-red/package.json" "$OUTDIR/nodered/" 2>/dev/null
cp "$HOME/.node-red/package-lock.json" "$OUTDIR/nodered/" 2>/dev/null

# Selected non-secret excerpts from settings.js (don't commit the whole file)
{
    echo "=== Relevant non-secret settings.js excerpts ==="
    echo ""
    grep -E "^\s*(uiHost|contextStorage|credentialSecret|adminAuth)" ~/.node-red/settings.js 2>/dev/null \
        | sed 's/credentialSecret:.*/credentialSecret: <REDACTED>/' \
        | sed 's/password:.*/password: <REDACTED>/'
    echo ""
    echo "(Note: full settings.js is NOT exported because it contains secrets.)"
} > "$OUTDIR/nodered/settings_excerpts.txt"

# ============================================================
# Zigbee2MQTT config and state
# ============================================================
# NOTE: coordinator_backup.json contains the Zigbee network key
# required to restore the network's identity (PAN ID, encryption).
# Treat the snapshot folder as sensitive — review `git status`
# before committing.
echo "Capturing Zigbee2MQTT state..."
mkdir -p "$OUTDIR/zigbee2mqtt"
snapshot_listing "/opt/zigbee2mqtt/data" "zigbee2mqtt"

# Coordinator backup — critical for full Zigbee network restoration
cp /opt/zigbee2mqtt/data/coordinator_backup.json "$OUTDIR/zigbee2mqtt/" 2>/dev/null

# Device database — paired devices list (empty until first pairing)
cp /opt/zigbee2mqtt/data/database.db "$OUTDIR/zigbee2mqtt/" 2>/dev/null

# configuration.yaml with MQTT password, web page token and Zigbee network key redacted
sed -e 's/^\(\s*password:\).*/\1 <REDACTED>/' \
    -e 's/^\(\s*auth_token:\).*/\1 <REDACTED>/' \
    -e '/^\s*network_key:/,/^\s*[a-z_]\+:/ s/^\(\s*-\).*/\1 <REDACTED>/' \
    /opt/zigbee2mqtt/data/configuration.yaml \
    > "$OUTDIR/zigbee2mqtt/configuration.yaml" 2>/dev/null
	
# Z2M version + service status (self-contained — does not require
# modifying the SERVICES list in the section above)
{
    echo "=== Z2M version (from package.json) ==="
    grep '"version"' /opt/zigbee2mqtt/package.json | head -1
    echo ""
    echo "=== zigbee2mqtt.service ==="
    echo "is-enabled: $(systemctl is-enabled zigbee2mqtt 2>&1)"
    echo "is-active:  $(systemctl is-active zigbee2mqtt 2>&1)"
} > "$OUTDIR/zigbee2mqtt/service_status.txt"

# ============================================================
# Home Assistant (Docker)
# ============================================================
echo "Capturing Home Assistant config..."
mkdir -p "$OUTDIR/homeassistant"
snapshot_listing "/opt/homeassistant" "homeassistant"

# docker-compose.yml (no secrets in this file)
cp /opt/homeassistant/docker-compose.yml "$OUTDIR/homeassistant/" 2>/dev/null

# HA config directory listing (don't copy actual config — may contain tokens/secrets)
snapshot_listing "/opt/homeassistant/config" "homeassistant"

# Container status
{
    echo "=== Docker container status ==="
    docker ps -a --filter name=homeassistant 2>/dev/null
    echo ""
    echo "=== HA container inspect (state only) ==="
    docker inspect --format '{{.State}}' homeassistant 2>/dev/null
    echo ""
    echo "=== HA image ==="
    docker inspect --format '{{.Config.Image}}' homeassistant 2>/dev/null
    echo ""
    echo "=== HA restart count ==="
    docker inspect --format 'RestartCount: {{.RestartCount}}' homeassistant 2>/dev/null
} > "$OUTDIR/homeassistant/container_status.txt"

# ============================================================
# Installed packages
# ============================================================
echo "Capturing installed packages list..."
apt list --installed 2>/dev/null > "$OUTDIR/apt_packages.txt"

# ============================================================
# Listening ports (useful for "what's actually running")
# ============================================================
echo "Capturing listening ports..."
sudo ss -tlnp > "$OUTDIR/listening_ports.txt" 2>&1

# ============================================================
# Done
# ============================================================
echo ""
echo "Snapshot saved to: $OUTDIR"
echo ""
ls -la "$OUTDIR"