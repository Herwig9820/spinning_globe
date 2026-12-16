# PI-HTA — Periodic update cheatsheet

*Routine updates of the whole stack — created 6 December 2026, revised 7 December 2026*

This is for **routine** updates: same steps every round, copy-paste. Major upgrades
(a first version number that changes, Node.js 24 → 26, Node-RED 5 → 6, a new Debian
release) are **not** covered — see §0 (Stop and open a session if…).

## When to update

| What | How often |
|---|---|
| Full routine on the Pi (§1 to §6) | **Every 3 months** — next rounds: March, June, September, December |
| The PC (§7) | Same quarterly round |
| Zigbee2MQTT only (§4) | Also **before pairing a new Zigbee device** — support for new devices arrives with each release |
| Home Assistant only (§2) | Also when a release has something you want |
| Node-RED | The quarterly round is enough — it only runs the globe |

**Why not more often:** the Pi isn't reachable from the internet (no port forwards;
remote access only via Tailscale). Tailscale updates itself, and Debian security fixes
are installed automatically by `unattended-upgrades` — a new kernel only becomes active
at the reboot in §3 (OS packages).

**Why not less often:** Home Assistant removes deprecated features a few months after
announcing them, and HACS integrations drop support for old HA versions. Waiting a
year means one big jump with several breaking changes at once. The 6 Dec 2026 round
(231 packages, Zigbee2MQTT four versions behind) shows what a backlog looks like.

Expect 30–45 minutes per quarterly round.

## What gets updated where

| Component | Installed via | Updated in | Automatic? |
|---|---|---|---|
| Home Assistant | Docker image `:stable` | §2 (Home Assistant) | No |
| OS, kernel, firmware, Docker engine, Node.js, Mosquitto, NUT | apt | §3 (OS packages) | Debian security updates only (`unattended-upgrades`) |
| Tailscale | apt (Tailscale's own repo) | §3 (OS packages) | Yes (`AutoUpdate Apply: true`), but lags — apt catches it up |
| Zigbee2MQTT | git + pnpm in `/opt/zigbee2mqtt` | §4 (Zigbee2MQTT) | No |
| Node-RED | Official install script | §5 (Node-RED) | No |
| HACS integrations | Inside HA | §2 (Home Assistant), Step 5 | No |
| PC: Node.js, Mosquitto, Tailscale, other apps | winget | §7 (The PC) | Mostly no |
| PC: Node-RED | npm | §7 (The PC) | No |

**Order:** one component at a time, healthcheck after each. If something breaks, you
know which step did it.

---

## 0. Stop and open a session if…

Don't improvise. Stop, leave the system as it is, and open a Claude session when:

- the **first number of a version changes** (major upgrade) — e.g. Node-RED 5 → 6,
  Zigbee2MQTT 2 → 3
- release notes contain **"Breaking changes"** or a **Notes** item that mentions
  Node.js, your adapter (`ember`), or something you use
- `apt full-upgrade` wants to **remove** a package of the stack (see §3 (OS packages), Step 2)
- the healthcheck shows a **FAIL**
- Zigbee2MQTT logs **`(reset)`** instead of `(resumed)`
- a **prompt appears that isn't in this cheatsheet**

---

## 1. Before you start

> 🔴 **Never during imaging.** No updates while a `dd` image is running — see
> `PI-HTA_backup-restore-cheatsheet.md`. If you plan both, update first, image afterwards.

### Step 1 — Snapshots, copied to OneDrive

All four snapshot scripts, then all four folders mirrored to OneDrive — one paste.
Same procedure as `PI-HTA_backup-restore-cheatsheet.md`, Part 1 §A (Config snapshot),
Steps 1 and 2.

💻 **WINDOWS — PowerShell** (Bitwarden unlocked)
```powershell
ssh -t pi "~/scripts/pi_snapshot.sh; ~/scripts/nut_snapshot.sh; ~/scripts/HA_snapshot.sh; ~/scripts/Node-RED_snapshot.sh"
$snaps = "pi_snapshot","nut_snapshot","ha_snapshot","nr_snapshot"
$dest  = "C:\Users\herwi\OneDrive\Documents\myLab\Arduino\spinning_globe\Raspberry_Pi_5"
foreach ($s in $snaps) {
    Remove-Item -Recurse -Force "C:\${s}_tmp" -ErrorAction SilentlyContinue
    scp -r "pi:~/$s" "C:\${s}_tmp"
    robocopy "C:\${s}_tmp" "$dest\$s" /E /PURGE
    Remove-Item -Recurse -Force "C:\${s}_tmp"
}
```

Paste everything in one go, press Enter once. The sudo password prompt comes early,
during the first script; after that it runs through. Scroll back through the
`pi_snapshot.sh` output for any `WARNING:` line before trusting the result.

> ⚠️ **The `-t` is essential.** Without it the scripts' internal `sudo` can't prompt,
> fails silently, and the snapshot looks complete but misses every root-owned file.

### Step 2 — Connect over the LAN, not Tailscale

💻 **WINDOWS — PowerShell**
```powershell
ssh pi-eth
```

In France: `ssh pi-lan2` instead.

> 🔴 **Not `ssh pi` for the update itself.** That alias runs over Tailscale. When apt
> upgrades Tailscale, the daemon restarts and the session drops — in the middle of the
> upgrade. An interrupted apt run is a mess to repair. (Step 1 over `ssh pi` is fine:
> nothing is being upgraded yet.)

### Step 3 — Baseline healthcheck

🍓 **THE PI**
```bash
pi_healthcheck.sh
```

Baseline (Dec 2026): **57 PASS / 0 FAIL / 1 WARN** (the WARN is the journal error count).
Anything else → fix that first, before updating.

### Step 4 — Inventory *(optional)*

Shows what is pending and current versions. Changes nothing.

🍓 **THE PI**
```bash
sudo apt update
apt list --upgradable 2>/dev/null | grep -iE "docker|containerd|nodejs|tailscale|mosquitto|nut|linux-image|raspi-firmware|wayvnc"
cat /opt/homeassistant/config/.HA_VERSION
grep '"version"' /opt/zigbee2mqtt/package.json
journalctl -u nodered --no-pager | grep -i "Node-RED version" | tail -1
```

The `grep` keeps only the packages that matter to the stack. Without it the list is
mostly desktop software (Chromium, VLC, panel plugins).

---

## 2. Home Assistant

HA releases a major version on the **first Wednesday of each month**; point releases
(`.1`, `.2`) follow in between.

### Step 1 — Note the current version

🍓 **THE PI**
```bash
cat /opt/homeassistant/config/.HA_VERSION
```

Write it down — it's your rollback target.

### Step 2 — Read the release notes *(major release only)*

On home-assistant.io → Blog → the release post → section **"Backward-incompatible
changes"**. Look for integrations you use. Point releases rarely break anything.

### Step 3 — Pull and recreate

🍓 **THE PI**
```bash
cd /opt/homeassistant
docker compose pull
docker compose up -d
```

If `up -d` only says `Running`, there was no new image — you were already up to date.

### Step 4 — Verify

Wait ~60 seconds (longer on a major release: database migration).

🍓 **THE PI**
```bash
cat /opt/homeassistant/config/.HA_VERSION
docker ps --filter name=homeassistant
docker logs --since 10m homeassistant 2>&1 | grep -iE "error|warning"
pi_healthcheck.sh
```

- `.HA_VERSION` shows the new number
- Log: a few warnings about custom integrations are normal; repeating errors are not

> 📋 **Bluetooth is disabled on purpose.** The Pi's built-in Bluetooth (`hci0`) caused
> `habluetooth … Failed to force stop scanner` errors every few seconds (HA can't reach
> BlueZ from the container). Not used, so the integration entry was **disabled**
> (Settings → Devices & services → Bluetooth). Never **delete** it — HA would
> rediscover it and the errors return.

### Step 5 — HACS

HA web interface → HACS → check for updates, especially `ha-composite-tracker`. A new
HA version sometimes needs a matching custom-component update.

### Rollback

Edit `/opt/homeassistant/docker-compose.yml`, replace `:stable` with the version from
Step 1:

```yaml
image: ghcr.io/home-assistant/home-assistant:2026.11.3
```

🍓 **THE PI**
```bash
cd /opt/homeassistant && docker compose up -d
```

> ⚠️ If the new version already migrated the database, the old one may refuse it.
> Restore the database from the Step 1 snapshot of §1 (Before you start). Put `:stable`
> back when you're ready to retry.

---

## 3. OS packages (apt)

Covers the OS, kernel, Pi firmware, Docker engine, Node.js (NodeSource repo),
Tailscale, Mosquitto, NUT and wayvnc.

### Step 1 — Upgrade

🍓 **THE PI** — over `ssh pi-eth` (§1, Step 2)
```bash
sudo apt full-upgrade
```

### Step 2 — Review the list before answering

At `Continue? [Y/n]`, look at three things:

- **`REMOVING:`** — each removed package should have a replacement in the same run
  (e.g. `libcamera0.7` → `libcamera0.8`, `pcmanfm` → `pcmanfm-pi`). If **mosquitto,
  nut, docker, containerd, tailscale, nodejs or wayvnc** appears under REMOVING →
  answer **n** and see §0 (Stop and open a session if…).
- **`Space needed`** — should be a small fraction of what's available.
- **"No longer required … Use `sudo apt autoremove`"** — ignore for now; that's §6
  (Final check and cleanup).

Then answer **Y**. Takes ~10–20 minutes.

> ⚠️ **Configuration file prompt** — if apt asks whether to replace a config file you
> changed: answer **N** (keep your version, also the default). If you don't recognise
> the file: stop and ask before answering.

What you'll see that is **normal**:

| Message | Meaning |
|---|---|
| `Installing new version of config file …` | apt replaced a file you never edited — no question needed |
| `rpi-connect` … `loginctl enable-linger` | Only for Raspberry Pi OS **Lite** — ignore |
| `Detected old npm client, removing...` | Node.js package replacing its bundled npm — normal |
| HA briefly unavailable | The Docker engine upgrade restarts Docker, and HA with it |

### Step 3 — Reboot

Always reboot after `full-upgrade` — a new kernel or firmware only loads at boot.

🍓 **THE PI**
```bash
sudo reboot
```

Wait ~90 seconds, then reconnect:

💻 **WINDOWS — PowerShell**
```powershell
ssh pi-eth
```

### Step 4 — Verify

🍓 **THE PI**
```bash
uname -r
tailscale version | head -1
docker ps --filter name=homeassistant
pi_healthcheck.sh
```

If `wayvnc` was in the upgrade list: connect with TigerVNC (SSH tunnel,
`localhost::5901`) and check you get the desktop. The healthcheck doesn't test VNC.

### Known harmless journal errors

The healthcheck's 1 WARN counts these. To see them: `journalctl -p err -b --no-pager`.

| Message | What it is |
|---|---|
| `90-alsa-restore.rules … no matching label` (×2) | Typo in an audio rule shipped with the OS — no audio in use |
| `blkmapd … rpc_pipefs` | NFS helper with nothing to do — NFS not used |
| `raspberrypi-firmware … Request 0x00030097` | Kernel asks the firmware about an unsupported feature — common on Pi 5 |
| `wpa_supplicant nl80211` / `bgscan simple` | Two optional features the WiFi chip lacks — WiFi itself works |

New error lines that aren't in this table → worth a look.

---

## 4. Zigbee2MQTT

New releases appear around the **1st of each month**. During the update (a few
minutes) Zigbee devices don't respond.

### Step 1 — Read the release notes

github.com/Koenkk/zigbee2mqtt/releases — for every version between yours and the
latest, check the **Notes** and **Breaking changes** sections. Most releases have none,
or only device fixes.

### Step 2 — Pre-flight

🍓 **THE PI**
```bash
node --version
pnpm --version
cd /opt/zigbee2mqtt && git status --short
```

- `node` and `pnpm` both print a version number
- `git status --short` prints **nothing**. Any output = local changes that would make
  the update fail → §0 (Stop and open a session if…)

### Step 3 — Copy the data folder

Network key, device database, configuration:

🍓 **THE PI**
```bash
cp -a /opt/zigbee2mqtt/data ~/z2m-data-backup-$(date +%F)
```

### Step 4 — Update

🍓 **THE PI**
```bash
cd /opt/zigbee2mqtt
./update.sh
```

> 🔴 **Never with `sudo`.** The script uses sudo itself where needed. Run as root, it
> rebuilds `node_modules` owned by root — Zigbee2MQTT (running as `herwig`) still
> works, but the next update fails on permissions. Fix if it happened anyway:
> ```bash
> sudo chown -R herwig:herwig /opt/zigbee2mqtt
> find /opt/zigbee2mqtt -user root | head -5
> ```
> The `find` must print nothing.

Two things can appear during the run:

| Prompt / notice | Answer |
|---|---|
| `The modules directory … will be removed and reinstalled from scratch. Proceed? (Y/n)` | **Y**. Happens when `node_modules` was last built differently (e.g. by root after a `sudo` mistake). Answering **n** leaves Z2M stopped and half-updated. |
| pnpm box `Update available! … To update, run: curl … get.pnpm.io/install.sh` | **Ignore. Don't run it.** Z2M is built against a specific pnpm version. |

> 💡 **Cursor doesn't come back?** Scroll up a little — the reinstall question may be
> hidden above the pnpm box. Never press Ctrl+C during the update.

Wait for `Done!` and the prompt.

### Step 5 — Verify

🍓 **THE PI**
```bash
grep '"version"' /opt/zigbee2mqtt/package.json
journalctl -u zigbee2mqtt --since "15 min ago" --no-pager | grep -iE "herdsman started|Zigbee2MQTT started|error"
pi_healthcheck.sh
```

You need to see:

- `zigbee-herdsman started (resumed)` — picked up the existing network
- `Zigbee2MQTT started!`

> 🔴 **`(reset)` instead of `(resumed)`** = it formed a new network. Don't touch any
> device → §0 (Stop and open a session if…). The data copy from Step 3 and
> `coordinator_backup.json` in the snapshot hold the network key.

Lines that match the `error` filter but aren't errors: `CRC errors : RX=0`,
`Comm errors : RX=0` (zero-error counters) and `Port closed, error=null` (normal stop).

---

## 5. Node-RED

Node-RED only runs the spinning globe — not critical, but still one change at a time.

### Step 1 — Find the version to install

Current version:

🍓 **THE PI**
```bash
journalctl -u nodered --no-pager | grep -i "Node-RED version" | tail -1
```

Latest **5.x**: github.com/node-red/node-red/releases (older major versions get
maintenance releases side by side — pick the highest `5.x.y`).

### Step 2 — Update

Replace `5.0.4` with the version from Step 1:

🍓 **THE PI**
```bash
bash <(curl -sL https://github.com/node-red/linux-installers/releases/latest/download/install-update-nodered-deb) --confirm-install --confirm-pi --nodered-version="5.0.4"
```

Type it exactly as written — no `sudo`.

> 🔴 **Always pass `--nodered-version`.** Without it the script installs the latest
> version — once Node-RED 6 exists, that's a major upgrade (§0, Stop and open a session if…).

> ⚠️ **`--confirm-install` is required.** Started this way, the script doesn't accept a
> typed answer to `Are you really sure you want to do this ? [y/N]` — it quits silently
> whatever you type.

Flags **never** to add on a routine update:

| Flag | Why not |
|---|---|
| `--clean` | Overwrites `settings.js` — loses `adminAuth`, `credentialSecret`, `flowFile` |
| `--node22` / `--node24` / `--node26` | Changes Node.js — affects Zigbee2MQTT too → session |
| `--update-nodes` | Updates palette nodes as well — a separate step |

Takes a few minutes. Ends with a checklist of ✔ marks.

### Step 3 — Verify

🍓 **THE PI**
```bash
journalctl -u nodered -n 40 --no-pager | grep -iE "Node-RED version|Node.js|Flows file|Started flows|error"
pi_healthcheck.sh
```

- `Node-RED version: v5.x.y` with the new number
- `Flows file : /home/herwig/.node-red/Spinning globe flows.json` — not `Creating new flow file`
- `Started flows`
- From the PC browser: `http://pi-hta:1880` → **Ctrl+F5** (clears a cached old editor) →
  the globe flows are there, MQTT nodes show **connected**

Normal warnings: `Projects disabled` (Node-RED default) and
`[function:last esp32 update] globe msg gap=…` (your own node — the first gap after a
restart includes the restart).

> 💡 **No login prompt?** The browser still holds a valid session token (7 days). A
> private window (Ctrl+Shift+N) proves the password protection is still there.

> 💡 **Is a palette node used?** Manage palette → *Nodes*: packages the flows use are
> marked **in use**, and their **Remove** button is unavailable.

---

## 6. Final check and cleanup

### Now

🍓 **THE PI**
```bash
pi_healthcheck.sh
sudo apt autoremove
```

`autoremove` lists what it will remove: leftovers from the upgrade, possibly the oldest
kernel. Nothing of the stack should be in it. Answer **Y**.

### A few days later, once everything ran normally

🍓 **THE PI**
```bash
docker image prune -f
rm -rf ~/z2m-data-backup-*
```

- `docker image prune` removes the old HA image — that was your quick way back
- The Zigbee2MQTT data copy from §4 (Zigbee2MQTT), Step 3

### Optional

A fresh full SSD image after a large update — `PI-HTA_backup-restore-cheatsheet.md`.

---

## 7. The PC (Windows)

The PC (`msi-herwig-2026`) is the Node-RED development and test machine: test rig
(Nano + ESP32 wire master/slave), Node-RED and Mosquitto run locally.

### Step 1 — See what's pending

💻 **WINDOWS — PowerShell**
```powershell
winget upgrade
npm ls -g node-red
```

`winget upgrade` only **lists** — changes nothing. It doesn't see npm packages
(Node-RED) or portable programs (TigerVNC Viewer).

### Step 2 — Back up the Mosquitto configuration

Only if Mosquitto is in the list. Installers sometimes overwrite the config in their
own folder:

💻 **WINDOWS — PowerShell**
```powershell
Copy-Item "C:\Program Files\mosquitto\mosquitto.conf" "$env:USERPROFILE\mosquitto.conf.bak"
```

### Step 3 — Update everything winget knows

Close first: Visual Studio, Fusion, Bambu Studio, Cura, OBS, Teams, Outlook, Node-RED,
the Tailscale window.

💻 **WINDOWS — PowerShell**
```powershell
winget upgrade --all --accept-source-agreements --accept-package-agreements
```

Several UAC prompts. Visual Studio and Fusion take the longest.

> 📋 **Node.js stays on 24.x.** The installed package is `OpenJS.NodeJS.24` — tied to
> major version 24, so `--all` never jumps to 26. A Node.js major change is a session
> (§0, Stop and open a session if…).

### Step 4 — Node-RED

Stop Node-RED first, then:

💻 **WINDOWS — PowerShell**
```powershell
npm install -g --unsafe-perm node-red@5
npm ls -g node-red
```

`@5` keeps it on the latest 5.x. An `npm notice` about a new **minor** npm version can
be followed (`npm install -g npm@<version>`) or ignored — it doesn't affect Node-RED.

### Step 5 — Things winget doesn't handle

- **Tailscale auto-update:** tray icon → Preferences → **Automatically install
  updates** must be on (it was off until Dec 2026).
- **TigerVNC Viewer:** portable `.exe` — download a newer one manually when you want it.
- **Palette nodes:** Node-RED editor → Menu → Manage palette → *Nodes* → update
  buttons. Same on the Pi.

---

## 8. Reference

### Versions after the 6–7 Dec 2026 runs

**The Pi**

| Component | Version |
|---|---|
| Kernel | 6.18.65+rpt-rpi-2712 |
| OS | Raspberry Pi OS, Debian 13 (trixie) |
| Docker | 29.10.1 |
| Node.js | 24.23.0 (NodeSource, `node_24.x`) |
| Tailscale | 1.106.4 |
| Mosquitto | 2.0.21 |
| Zigbee2MQTT | 2.14.4 |
| Node-RED | 5.0.4 |

**The PC**

| Component | Version |
|---|---|
| Node.js | 24.x (winget `OpenJS.NodeJS.24`) |
| npm | 12.2.3 |
| Node-RED | 5.0.4 |
| Mosquitto | 2.1.x |

### Major upgrades done

| Upgrade | Date | Notes |
|---|---|---|
| Node.js 22 → 24 | 7 Dec 2026 | Via the Node-RED script with `--node24`. Node-RED fine. Zigbee2MQTT: see "Node.js major upgrade" below |
| Node-RED 4.1.13 → 5.0.4 | 7 Dec 2026 | Tested first on the PC test rig (6 Dec). Pi-only palette nodes (the Pi set from the install script + `node-red-contrib-buffer-parser`) are not used by the flows |

Next expected: Node.js 24 → 26 before Node.js 24 reaches end-of-life (April 2028) — a
session, same procedure as below.

### Node.js major upgrade — what it takes (from 7 Dec 2026)

A session item, but this is what worked:

1. Snapshots + OneDrive (§1, Step 1), `ssh pi-eth`.
2. Node-RED script with `--node<NN>` and the **current** Node-RED version, so only
   Node.js changes:
   ```bash
   bash <(curl -sL https://github.com/node-red/linux-installers/releases/latest/download/install-update-nodered-deb) --confirm-install --confirm-pi --node<NN> --nodered-version="<current>"
   ```
3. Zigbee2MQTT still runs the old Node.js in memory. Its native module `unix-dgram`
   (the systemd "ready" signal, `sd_notify`) is compiled for one Node.js version — after
   the change `systemctl restart zigbee2mqtt` times out after 90 s with
   `Could not init sd_notify … NODE_MODULE_VERSION`. `pnpm rebuild` does **not** fix it.
   A clean reinstall does:
   ```bash
   sudo systemctl stop zigbee2mqtt
   cd /opt/zigbee2mqtt
   rm -rf node_modules
   pnpm install --frozen-lockfile
   ls -l node_modules/.pnpm/unix-dgram@*/node_modules/unix-dgram/build/Release/unix_dgram.node
   sudo systemctl start zigbee2mqtt
   ```
   The `ls` must show today's date. `data/` is untouched by `rm -rf node_modules`.
4. Healthcheck; Zigbee2MQTT `(resumed)` and no `sd_notify` line.

### Pitfalls found on 6–7 Dec 2026

| Pitfall | Rule |
|---|---|
| `ssh pi` dropped when apt upgraded Tailscale | apt over `ssh pi-eth` / `ssh pi-lan2` only |
| `./update.sh` run with `sudo` → root-owned `node_modules` | Never `sudo`; fix with `chown -R herwig:herwig` |
| pnpm reinstall question hidden above the update notice | Scroll up; answer **Y** |
| pnpm "Update available" with a curl command | Ignore |
| Node-RED script ignored the typed `y` | Use `--confirm-install --confirm-pi` |
| HA Bluetooth errors after update | Integration disabled on purpose — don't delete it |
| `systemctl restart zigbee2mqtt` seems to hang | It waits for Z2M's "ready" signal (`Type=notify`), up to 90 s. Watch with `journalctl -u zigbee2mqtt -f` in a second session |
| Z2M times out after a Node.js major change (`sd_notify`) | Clean reinstall of `node_modules` — see "Node.js major upgrade" above |

---

Related: `PI-HTA_backup-restore-cheatsheet.md` (snapshots, imaging, restore),
`pi_verification_commands.md` (per-service checks), `PI-HTA_addresses-ports_cheatsheet.md`
(SSH aliases, paths).
