# PI-HTA — Backup & Restore Cheatsheet

---

## Backup strategy overview

| Type | Tool | What it captures | Size | How often |
|------|------|-----------------|------|-----------|
| Config snapshots | `pi_snapshot.sh`, `nut_snapshot.sh`, `HA_snapshot.sh`, `Node-RED_snapshot.sh` | Per-component config, service state, device DB, UPS policy | ~150 KB – few MB | Before any change |
| Full SSD image | `dd` over SSH | Everything — OS, data, Docker, all configs | ~5–6 GB compressed | Before major changes |

Both are **complementary** — the snapshot is fast and readable; the image is the ultimate safety net.

---

## Taking a backup

### A. Config snapshot (fast, ~10 seconds)

There are four snapshot scripts, each writing to its own folder on the Pi:

| Script (in `~/scripts/`) | Output folder | Captures |
|---|---|---|
| `pi_snapshot.sh` | `~/pi_snapshot` | System baseline: OS, network, services, Mosquitto, Z2M (incl. `coordinator_backup.json`), HA shell |
| `nut_snapshot.sh` | `~/nut_snapshot` | NUT/UPS config + live policy + systemd state |
| `HA_snapshot.sh` | `~/ha_snapshot` | Deep Home Assistant config (`.storage`, custom_components, dashboards) |
| `Node-RED_snapshot.sh` | `~/nr_snapshot` | All Node-RED flows, context, installed nodes |

They're independent and read-only, so the order doesn't matter. Each uses `sudo` internally to read root-owned config, so it needs a **terminal** to prompt for your password — which is exactly why a plain `ssh pi "…"` (no terminal) won't do.

**Step 1 – run the snapshots on the Pi** — pick one method:

**Option A – one command from PowerShell.** The `-t` gives sudo a terminal; running all four in a single session means you type your password just once, near the start:
```powershell
ssh -t pi "~/scripts/pi_snapshot.sh; ~/scripts/nut_snapshot.sh; ~/scripts/HA_snapshot.sh; ~/scripts/Node-RED_snapshot.sh"
```

**Option B – within an SSH session.** Log in first, then run them (sudo prompts once, then caches for the rest):
```bash
ssh pi
~/scripts/pi_snapshot.sh
~/scripts/nut_snapshot.sh
~/scripts/HA_snapshot.sh
~/scripts/Node-RED_snapshot.sh
```

> ⚠️ Do **not** use `ssh pi "~/scripts/pi_snapshot.sh"` without `-t`. With no terminal, the internal `sudo` calls can't prompt, fail, and are swallowed by the scripts' `2>/dev/null` — leaving a snapshot that *looks* complete but is silently missing every root-owned file (for `nut_snapshot.sh`, that's **all** of `/etc/nut`).

**Step 2 – copy all four snapshots to OneDrive**

Windows `scp.exe` cannot handle spaces in the destination path, so we stage each via a temp folder. Note the folder names differ from the script names (`HA_snapshot.sh` → `ha_snapshot`, `Node-RED_snapshot.sh` → `nr_snapshot`):
```powershell
$snaps = "pi_snapshot","nut_snapshot","ha_snapshot","nr_snapshot"
$dest  = "D:\herwig\cloud\OneDrive\Onedrive Documents\myLab\Arduino\spinning_globe\Raspberry_Pi_5"
foreach ($s in $snaps) {
    Remove-Item -Recurse -Force "D:\${s}_tmp" -ErrorAction SilentlyContinue
    scp -r "pi:~/$s" "D:\${s}_tmp"
    robocopy "D:\${s}_tmp" "$dest\$s" /E /PURGE
    Remove-Item -Recurse -Force "D:\${s}_tmp"
}
```
`/E` copies all subfolders; `/PURGE` removes stale files at the destination — no manual delete needed. Each snapshot lands in its own OneDrive subfolder.

Note: paste all 'foreach ($s in $snaps) {...}' lines in one go — ignore PowerShell's warning about multi-line statements. Press Enter once after pasting to run.


### B. Full SSD image (slow, 60 min)

**Step 1 — Zero-fill free space first** (makes image compress well):
```bash
dd if=/dev/zero of=/home/herwig/zero.tmp bs=4M status=progress; rm /home/herwig/zero.tmp
```
Expected output: fills ~200+ GB, ends with "No space left on device" — normal.

**Step 2 — Stream image to Windows** (from PowerShell)

This pipes the raw disk image back over SSH. `sudo` must run **without** a password prompt for this to work non-interactively — and you **cannot** use `-t` here: a pseudo-terminal would corrupt the binary stream (CR/LF translation, plus the password-prompt bytes injected straight into your `.img.gz`).

So grant a **narrowly-scoped, password-less** sudo for exactly this one read-only `dd` command — a one-time setup on the Pi:
```bash
command -v dd                      # confirm the path (Bookworm: /usr/bin/dd)
echo 'herwig ALL=(root) NOPASSWD: /usr/bin/dd if=/dev/sda bs=4M status=none' \
  | sudo tee /etc/sudoers.d/herwig-ddimage
sudo chmod 0440 /etc/sudoers.d/herwig-ddimage
sudo visudo -c                     # must end with "... parsed OK"
```
This entry permits *only* that exact read-only command — it can't be used to write to any disk, and every other `dd` invocation still requires your password.

Then the stream works non-interactively:
```powershell
mkdir D:\herwig\pi-backup-YYYYMMDD
ssh pi "sudo dd if=/dev/sda bs=4M status=none | gzip" > "D:\herwig\pi-backup-YYYYMMDD\pi-hta-LABEL.img.gz"
```
Replace `YYYYMMDD` and `LABEL` (e.g. `pre-docker`, `post-docker`).
Expected output file size: ~5–6 GB.

Alternatively, use 'ssh pi-etc or ssh pi-lan1' when on home 1 LAN

> ⚠️ The `dd` flags must match the `sudoers` line **exactly** (`if=/dev/sda bs=4M status=none`). Change them and sudo will prompt again — which silently corrupts the pipe. If you ever need different flags, update `/etc/sudoers.d/herwig-ddimage` to match.

**Verify size when done:**
```powershell
(Get-Item "D:\herwig\pi-backup-YYYYMMDD\pi-hta-LABEL.img.gz").length / 1GB
```

---

## Restoring from backup

### Scenario 1 — Single config file gone wrong

**Step 1 — Copy the snapshot back from OneDrive to the Pi** (from PowerShell):
```powershell
scp -r "D:\herwig\cloud\OneDrive\Onedrive Documents\myLab\Arduino\spinning_globe\Raspberry_Pi_5\pi_snapshot" pi:~/pi_snapshot_restore
```
> Spaces in the *source* path are fine — the scp mkdir issue only affects the *destination*. Here the destination is the Pi, which has no spaces.
>
> The same copy-back works for any snapshot — swap `pi_snapshot` for `nut_snapshot`, `ha_snapshot`, or `nr_snapshot` (e.g. to recover `/etc/nut`, pull `nut_snapshot`).

**Step 2 — Copy the file you need back into place** (on the Pi):
```bash
# Example: restore Mosquitto config
sudo cp ~/pi_snapshot_restore/mosquitto/local.conf /etc/mosquitto/conf.d/
sudo systemctl restart mosquitto
```
Same pattern for any other service config — just adjust the source path and destination.

#### Restore map — snapshot path → destination → restart

| Snapshot path | Restore to (on Pi) | Restart command |
|---|---|---|
| `pi_snapshot/mosquitto/mosquitto.conf` | `/etc/mosquitto/mosquitto.conf` | `sudo systemctl restart mosquitto` |
| `pi_snapshot/mosquitto/*.conf` | `/etc/mosquitto/conf.d/` | `sudo systemctl restart mosquitto` |
| `pi_snapshot/zigbee2mqtt/configuration.yaml` | `/opt/zigbee2mqtt/data/configuration.yaml` | `sudo systemctl restart zigbee2mqtt` |
| `pi_snapshot/zigbee2mqtt/coordinator_backup.json` | `/opt/zigbee2mqtt/data/coordinator_backup.json` | `sudo systemctl restart zigbee2mqtt` |
| `pi_snapshot/zigbee2mqtt/database.db` | `/opt/zigbee2mqtt/data/database.db` | `sudo systemctl restart zigbee2mqtt` |
| `pi_snapshot/homeassistant/docker-compose.yml` | `/opt/homeassistant/docker-compose.yml` | `cd /opt/homeassistant && docker compose restart` |
| `nut_snapshot/etc-nut/nut.conf` | `/etc/nut/nut.conf` | `sudo systemctl restart nut-server` |
| `nut_snapshot/etc-nut/ups.conf` | `/etc/nut/ups.conf` | `sudo systemctl restart nut-driver@eaton3s` |
| `nut_snapshot/etc-nut/upsd.conf` | `/etc/nut/upsd.conf` | `sudo systemctl reload nut-server` |
| `nut_snapshot/etc-nut/upsd.users` | `/etc/nut/upsd.users` ⚠️ re-enter password from Bitwarden (redacted in snapshot) | `sudo systemctl reload nut-server` |
| `nut_snapshot/etc-nut/upsmon.conf` | `/etc/nut/upsmon.conf` ⚠️ re-enter password in `MONITOR` line from Bitwarden (redacted in snapshot) | `sudo systemctl restart nut-monitor` |
| `ha_snapshot/yaml/*.yaml` | `/opt/homeassistant/config/` | `cd /opt/homeassistant && docker compose restart` |
| `ha_snapshot/storage/` | `/opt/homeassistant/config/.storage/` | `cd /opt/homeassistant && docker compose restart` |
| `ha_snapshot/custom_components/` | `/opt/homeassistant/config/custom_components/` | `cd /opt/homeassistant && docker compose restart` |
| `nr_snapshot/flows/*.json` | `~/.node-red/` | `sudo systemctl restart nodered` |
| `nr_snapshot/context/` | `~/.node-red/context/` | `sudo systemctl restart nodered` |
| `nr_snapshot/package.json` | `~/.node-red/` then `cd ~/.node-red && npm install` | `sudo systemctl restart nodered` |

> ⚠️ NUT password files (`upsd.users`, `upsmon.conf`) are **redacted** in the snapshot — passwords must be re-entered from Bitwarden. The same password goes in both files; see NUT cheatsheet §6.

### Scenario 2 — Service broken, OS intact

1. Run healthcheck to identify what's broken: `pi_healthcheck.sh`
2. Restore the snapshot from OneDrive to the Pi (see Scenario 1, Step 1)
3. Restore relevant config files from `~/pi_snapshot_restore/` (see Scenario 1, Step 2)
4. If Docker/HA broken: `cd /opt/homeassistant && docker compose down && docker compose up -d`
5. If Z2M broken: restore `configuration.yaml` and `coordinator_backup.json` from the snapshot, then `sudo systemctl restart zigbee2mqtt`
6. If NUT/UPS broken: restore `/etc/nut/*.conf` from `nut_snapshot` (re-enter the redacted `upsmon` password from Bitwarden in `upsd.users` **and** the `MONITOR` line), then `sudo systemctl restart nut-server nut-monitor`

> ⚠️ The `coordinator_backup.json` contains the Zigbee network key.
> Without it, all paired devices must be re-paired from scratch.
> Always keep a recent snapshot.

### Scenario 3 — Full disaster (dead SSD or total corruption)

**What you need:**
- A new SSD (same or larger — Philips 250GB USB-C portable SSD)
- The `.img.gz` file from Windows
- A Windows PC with WSL or Win32DiskImager

**Option A — Write image with `dd` in WSL (recommended):**
```bash
# In WSL on Windows — find the new SSD device
lsblk
# Write image (replace /dev/sdX with correct device — TRIPLE CHECK this)
gunzip -c /mnt/d/herwig/pi-backup-YYYYMMDD/pi-hta-LABEL.img.gz | sudo dd of=/dev/sdX bs=4M status=progress
sync
```
> ⚠️ `dd` will overwrite whatever disk you point it at with no confirmation.
> Double-check the device letter before running.

**Option B — Win32DiskImager (GUI, safer for beginners):**
1. Decompress the `.img.gz` to `.img` first (use 7-Zip)
2. Open Win32DiskImager
3. Select the `.img` file and the correct drive letter
4. Click Write

**After writing:**
1. Insert SSD into Pi, power on
2. SSH in via Tailscale: `ssh pi`
3. Run healthcheck: `pi_healthcheck.sh`
4. Verify all services: `sudo systemctl is-active mosquitto zigbee2mqtt nodered nut-server nut-monitor && docker ps`

---

## Backup file inventory

| File/Location | Contents | Sensitivity |
|---------------|----------|-------------|
| `~/pi_snapshot/`, `~/nut_snapshot/`, `~/ha_snapshot/`, `~/nr_snapshot/` (on Pi) | Per-component config & service state | Medium — contains configs |
| `~/pi_snapshot/zigbee2mqtt/coordinator_backup.json` | Zigbee network key | 🔴 High — keep secure |
| `...\raspberry_Pi_5\pi_snapshot\` (OneDrive) | Config snapshot folder | Medium |
| `D:\herwig\pi-backup-YYYYMMDD\*.img.gz` | Full SSD image | 🔴 High — contains all secrets |

---

## SSH access reminder

| Alias | When to use | Address |
|-------|-------------|---------|
| `ssh pi` | Always works (via Tailscale) | 100.66.121.78 |
| `ssh pi-eth`  | When on same LAN as Pi (ethernet) | 192.168.0.119 |
| `ssh pi-lan1` | When on same LAN as Pi (homeNet1) | 192.168.0.120 |
| `ssh pi-lan2` | When on same LAN as Pi (homeNet2) | 192.168.1.120 |

- Key-based auth only — **password login is disabled**
- Private key lives on Windows at default SSH key location
- `scp` uses same aliases: `scp myfile.txt pi:~/destination/`

---

## Quick reference — useful commands

```bash
# Health check
pi_healthcheck.sh

# Config snapshots (run as your user — they sudo internally; never via `sudo script.sh`)
~/scripts/pi_snapshot.sh
~/scripts/nut_snapshot.sh
~/scripts/HA_snapshot.sh
~/scripts/Node-RED_snapshot.sh

# Check all services at a glance
sudo systemctl is-active mosquitto zigbee2mqtt nodered nut-server nut-monitor && docker ps

# HA container logs
docker logs homeassistant --tail 50

# Restart HA
cd /opt/homeassistant && docker compose restart

# Restart Z2M
sudo systemctl restart zigbee2mqtt

# Restart Mosquitto
sudo systemctl restart mosquitto

# Restart Node-RED
sudo systemctl restart nodered
```
