#!/bin/bash
# ============================================================
# nut_snapshot.sh — capture NUT (UPS) configuration & state
# ============================================================
# PURPOSE: Back up the Network UPS Tools setup for the Eaton 3S:
#   - /etc/nut/*.conf  (driver, server, monitor config)
#   - /etc/nut/upsd.users  (monitoring account)
#   - Live UPS variables (upsc dump) — documents the effective
#     shutdown policy (ignorelb, battery.charge.low, delays)
#     and current status, so a restore is verifiable against
#     the NUT cheatsheet
#   - systemd unit state (active/enabled) + the killpower hook
#
# SCOPE: NUT application config & state only — NOT the OS,
#   NOT the UPS firmware, NOT other stack services
#   (those are in pi_snapshot.sh / the per-component scripts).
#
# SENSITIVITY: upsd.users and the MONITOR line in upsmon.conf
#   contain the upsmon password. These are REDACTED in the
#   snapshot (the real password lives in Bitwarden). Treat the
#   snapshot folder as sensitive regardless.
#
# NOTE: reads root-owned files under /etc/nut, so it uses sudo
#   internally and may prompt for your password.
#
# Usage:
#   ./scripts/nut_snapshot.sh           → saves to ~/nut_snapshot/
#   ./scripts/nut_snapshot.sh /tmp/foo  → saves to /tmp/foo/
#
# Designed to be re-run before any NUT change. Each run
# overwrites the previous snapshot in the same folder.
# ============================================================

NUT_DIR="/etc/nut"
UPS_NAME="eaton3s"
OUTDIR="${1:-$HOME/nut_snapshot}"

# Defensive: refuse to wipe dangerous paths
if [ -z "$OUTDIR" ] || [ "$OUTDIR" = "/" ] || [ "$OUTDIR" = "$HOME" ]; then
    echo "ERROR: refusing to clear suspicious OUTDIR='$OUTDIR'"
    exit 1
fi

# Verify NUT config directory exists
if [ ! -d "$NUT_DIR" ]; then
    echo "ERROR: NUT config directory not found at $NUT_DIR"
    exit 1
fi

# Clear any previous snapshot to ensure no stale files
if [ -d "$OUTDIR" ]; then
    rm -rf "$OUTDIR"
fi
mkdir -p "$OUTDIR"

# ============================================================
# Redaction helper
# ============================================================
# Strips the two places a password can appear in NUT config:
#   - "password = ..."         (upsd.users)
#   - the 4th field of a MONITOR line (upsmon.conf):
#       MONITOR <sys> <pwrval> <user> <PASSWORD> <type>
# Harmless on files that contain neither.
redact() {
    sed -E \
        -e 's/^([[:space:]]*password[[:space:]]*=[[:space:]]*).*/\1<REDACTED>/I' \
        -e 's/^(MONITOR[[:space:]]+[^[:space:]]+[[:space:]]+[^[:space:]]+[[:space:]]+[^[:space:]]+[[:space:]]+)[^[:space:]]+/\1<REDACTED>/'
}

# ============================================================
# Snapshot metadata
# ============================================================
{
    echo "Snapshot created: $(date)"
    echo "Hostname: $(hostname)"
    echo "NUT config source: $NUT_DIR"
    echo "NUT package version: $(dpkg-query -W -f='${Version}' nut 2>/dev/null || echo 'unknown')"
    echo "UPS name: $UPS_NAME"
    echo "UPS model: $(upsc "$UPS_NAME" device.model 2>/dev/null || echo 'unknown')"
    echo "UPS status: $(upsc "$UPS_NAME" ups.status 2>/dev/null || echo 'unknown')"
    echo "Services: driver=$(systemctl is-active "nut-driver@${UPS_NAME}" 2>/dev/null) server=$(systemctl is-active nut-server 2>/dev/null) monitor=$(systemctl is-active nut-monitor 2>/dev/null)"
} > "$OUTDIR/_snapshot_info.txt"

# ============================================================
# /etc/nut config files (passwords redacted)
# ============================================================
# These are the files needed to rebuild the NUT setup:
#   nut.conf     — MODE (standalone)
#   ups.conf     — driver + overrides (ignorelb, charge.low, etc.)
#   upsd.conf    — server listen/access
#   upsd.users   — monitoring account (password REDACTED)
#   upsmon.conf  — MONITOR line + shutdown behaviour (pw REDACTED)
#   upssched.conf — scheduler (if used)
echo "Capturing /etc/nut config files (redacted)..."
mkdir -p "$OUTDIR/etc-nut"

for f in nut.conf ups.conf upsd.conf upsd.users upsmon.conf upssched.conf; do
    if sudo test -f "$NUT_DIR/$f"; then
        sudo cat "$NUT_DIR/$f" | redact > "$OUTDIR/etc-nut/$f"
        echo "  captured (redacted): $f"
    else
        echo "  not present: $f"
    fi
done

# ============================================================
# Live UPS variables (upsc) — no secrets
# ============================================================
# Full read-only dump. Documents the EFFECTIVE state the driver
# is serving: ignorelb flag, battery.charge.low, runtime.low,
# ups.delay.shutdown/start, plus live status. This is the
# reference to verify a restore against the cheatsheet.
echo "Capturing live UPS variables (upsc)..."
if command -v upsc >/dev/null 2>&1; then
    upsc "$UPS_NAME" > "$OUTDIR/upsc_${UPS_NAME}.txt" 2>&1
    echo "  captured: upsc_${UPS_NAME}.txt"
else
    echo "  upsc not available — skipping"
fi

# ============================================================
# systemd unit state + killpower hook
# ============================================================
# Records boot-persistence (active/enabled) of all three layers
# and confirms the killpower shutdown hook is in place, so a
# restore can be checked against this baseline.
echo "Capturing systemd unit state..."
{
    echo "=== NUT systemd units (active / enabled) ==="
    for u in "nut-driver@${UPS_NAME}" nut-server nut-monitor nut-driver-enumerator.path; do
        printf '%-34s active=%-10s enabled=%s\n' "$u" \
            "$(systemctl is-active "$u" 2>/dev/null)" \
            "$(systemctl is-enabled "$u" 2>/dev/null)"
    done
    echo ""
    echo "=== Killpower shutdown hook ==="
    ls -l /usr/lib/systemd/system-shutdown/nutshutdown 2>&1
} > "$OUTDIR/systemd_units.txt"
echo "  captured: systemd_units.txt"

# ============================================================
# Directory listing of /etc/nut (for reference)
# ============================================================
sudo ls -la "$NUT_DIR" > "$OUTDIR/_nut_dir_listing.txt" 2>&1

# ============================================================
# Done
# ============================================================
echo ""
echo "NUT snapshot saved to: $OUTDIR"
echo ""
ls -la "$OUTDIR"
