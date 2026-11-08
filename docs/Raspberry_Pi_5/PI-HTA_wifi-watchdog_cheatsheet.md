# PI-HTA — WiFi watchdog cheatsheet

<div style="color:#555555">Why the Pi's WiFi can silently stay down for days, the small systemd timer that prevents it, and how to diagnose a WiFi outage. Installed 20 Oct 2026. Companion to <code>PI-HTA_addresses-ports_cheatsheet.md</code> and <code>PI-HTA_change-home-cheatsheet.md</code>.</div>

**In one line:** every 5 minutes, if `wlan0` is `disconnected`, ask NetworkManager to reconnect it to whichever known network is in range.

---

## 1. What happened — 18 Oct 2026

WiFi (`wlan0`, `192.168.0.120`) went down on **Sunday 18 Oct at 18:58** and stayed down until it was noticed and restored on **20 Oct**. Ethernet (`eth0`, `.119`) and Tailscale kept working the whole time, which is why nothing seemed wrong.

| Time | Log evidence | Meaning |
|---|---|---|
| 18:55:25–35 | Same 2.4 GHz BSSID seen on 2432, then 2412 MHz; `ASSOC-REJECT status_code=16` | Router was (re)starting and picking channels — most likely a power cycle during the UPS tests (see below) |
| 18:56:09–10 | Joined 5 GHz on 5260 MHz (ch 52, DFS), kicked off 1 s later (`reason=3`) | Router still settling; 5 GHz later moved to ch 48 |
| 18:56:13 | 2.4 GHz `reason=15` → *"4-Way Handshake failed - pre-shared key may be incorrect"* | Handshake **timed out**. The "wrong key" text is wpa_supplicant's generic guess |
| 18:56:13 | NM: *"asking for new key"* → `need-auth` | NM takes the guess literally and wants a new password typed in |
| 18:58:14 | `no secrets: No agents were available` → `failed` | Headless Pi — nobody to type it. NM gives up |
| 18:58 → 20 Oct | No further `wlan0` lines at all | NM **blocks autoconnect** for that profile. `autoconnect yes` does not override it |

The password was never wrong: `psk-flags` was `0` (stored in the profile), and a plain `sudo nmcli con up homeNet1` reconnected first time.

> **Probable cause — the new router UPS.** A UPS for the cable modem, router and
> router-side MoCA adapter arrived on Saturday 17 Oct. First tests were done on
> **Sunday 18 Oct**, which fits the 18:55 router restart; the exact time of that test was
> not recorded. The installation continued on Monday 19 Oct with several more power
> cycles — but by then WiFi had already been down for a day, which is why the outage
> *seemed* to start on Monday. The hobby-room path (MoCA → switch → Pi) has its own UPS
> and never lost power, so Ethernet and Tailscale stayed up throughout.
>
> **The lesson:** one ordinary router power cycle was enough to make NetworkManager give
> up on WiFi for good. Any future power work on the router — UPS battery swap, moving
> sockets, a firmware update — has the same effect. The watchdog now covers it; after such
> work, `pi_healthcheck.sh` section 8 confirms WiFi came back.

---

## 2. Why NetworkManager doesn't recover on its own

- A WPA handshake **timeout** during an access-point restart is reported as a possible wrong key.
- NM reacts by requesting new secrets from a *secret agent* (a GUI password prompt, `nmcli --ask`, …).
- A headless Pi has **no agent**, so the request fails after 2 minutes with `no-secrets`.
- A profile that failed with `no-secrets` is excluded from autoconnect until something activates it by hand. NM's normal retry counters don't apply.

**Why it matters:** in home 1 the Pi still has Ethernet, so this is an annoyance. In **home 2 WiFi is the only link** — Tailscale included. The same router hiccup there makes the Pi completely unreachable until someone is physically next to it.

---

## 3. What the watchdog does

Runs `wifi-watchdog-auto.sh` from a systemd timer: first 5 min after boot, then every 5 min.

| `wlan0` state | Watchdog action |
|---|---|
| `connected` | Nothing |
| `disconnected` | Logs it, runs `nmcli device connect wlan0` |
| `connecting …` | Nothing — an attempt is already running |
| `unavailable` | Nothing — radio switched off on purpose, or no WiFi hardware |

`nmcli device connect wlan0` lets NM pick the **best available known profile**, so the same script works unchanged in both homes (`homeNet1` / `homeNet2`). If the access point is still down, the attempt fails, gets logged, and is retried 5 minutes later.

> **Side effect:** a deliberate `nmcli dev disconnect wlan0` is undone within 5 minutes. To keep WiFi off on purpose, stop the timer first (§8).

---

## 4. Files

| File | Mode | Purpose |
|---|---|---|
| `/usr/local/sbin/wifi-watchdog-auto.sh` | `755` | The check-and-reconnect script. `-auto` = run by the timer, not by hand (renamed from `wifi-watchdog.sh` on 20 Oct 2026). A manual run is harmless — it only reconnects WiFi if it is down |
| `/etc/systemd/system/wifi-watchdog.service` | `644` | One-shot unit that runs the script |
| `/etc/systemd/system/wifi-watchdog.timer` | `644` | Fires the service every 5 min |

| Backup | Where |
|---|---|
| Snapshot | `pi_snapshot.sh` copies all three into `~/pi_snapshot/wifi-watchdog/` (+ `status.txt`) → OneDrive `...\Raspberry_Pi_5\pi_snapshot\wifi-watchdog\` via backup cheatsheet Part 1 §A. This is the only file backup — refreshed on every snapshot, so no hand-kept copy elsewhere |
| Source text | §5.1 below — the full script and units, ready to paste |
| Health | `pi_healthcheck.sh` section 8 (§7 below) |

---

## 5. Install

### 5.1 From scratch

🍓 **THE PI — SSH session** — paste each block as a whole.

The script:
```bash
sudo tee /usr/local/sbin/wifi-watchdog-auto.sh > /dev/null <<'EOF'
#!/bin/bash
# Run automatically every 5 min by wifi-watchdog.timer - not meant to be run by hand.
# Re-activate wlan0 if NetworkManager has given up on it
# (e.g. "no secrets" failure after a router reboot - see 18 Oct 2026 incident).
state=$(nmcli -t -f DEVICE,STATE dev | awk -F: '$1=="wlan0"{print $2}')
if [ "$state" = "disconnected" ]; then
    logger -t wifi-watchdog "wlan0 disconnected - asking NetworkManager to reconnect"
    nmcli device connect wlan0 >/dev/null 2>&1 || logger -t wifi-watchdog "reconnect attempt failed - will retry"
fi
EOF
sudo chmod 755 /usr/local/sbin/wifi-watchdog-auto.sh
```

The service and timer:
```bash
sudo tee /etc/systemd/system/wifi-watchdog.service > /dev/null <<'EOF'
[Unit]
Description=Reconnect wlan0 if NetworkManager gave up
After=NetworkManager.service

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/wifi-watchdog-auto.sh
EOF

sudo tee /etc/systemd/system/wifi-watchdog.timer > /dev/null <<'EOF'
[Unit]
Description=Run wifi-watchdog every 5 minutes

[Timer]
OnBootSec=5min
OnUnitActiveSec=5min

[Install]
WantedBy=timers.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable --now wifi-watchdog.timer
systemctl list-timers wifi-watchdog.timer --no-pager
```

The last command must show the timer with a `NEXT` time about 5 minutes ahead.

### 5.2 From a config snapshot

After copying the snapshot to `~/pi_snapshot_restore` (backup cheatsheet Part 2 Scenario 1, Step 2):

🍓 **THE PI — SSH session**
```bash
sudo cp ~/pi_snapshot_restore/wifi-watchdog/wifi-watchdog-auto.sh /usr/local/sbin/
sudo chmod 755 /usr/local/sbin/wifi-watchdog-auto.sh
sudo cp ~/pi_snapshot_restore/wifi-watchdog/wifi-watchdog.service ~/pi_snapshot_restore/wifi-watchdog/wifi-watchdog.timer /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now wifi-watchdog.timer
```

A full SSD image already contains everything — nothing to do.

---

## 6. Test

> 🔴 **Only while connected over Ethernet or Tailscale in home 1. Never in home 2** — there, disconnecting WiFi cuts your own session, and if the watchdog then failed you would be locked out.

🍓 **THE PI — SSH session**
```bash
sudo nmcli dev disconnect wlan0
```

Wait up to 5 minutes, then:
```bash
journalctl -t wifi-watchdog --no-pager
ip -br addr show wlan0
```

Pass = a line *"wlan0 disconnected - asking NetworkManager to reconnect"*, and `192.168.0.120/24` back on `wlan0`.

*First test passed 20 Oct 2026 10:37.*

---

## 7. Day-to-day

### Healthcheck — `pi_healthcheck.sh` section 8

| Check | PASS when | Otherwise |
|---|---|---|
| `wlan0` connected | `connected`, shows profile + IP | WARN — the watchdog should fix it within 5 min |
| `wifi-watchdog.timer` running | `active` | FAIL |
| `wifi-watchdog.timer` enabled | `enabled` | WARN — won't come back after reboot |
| Script present (path printed) | exists, executable, **and** is the file the service's `ExecStart` runs | FAIL if missing or the service points elsewhere, WARN if not executable |
| `homeNet1` / `homeNet2` store their password | `psk-flags=0` | FAIL if profile missing, WARN otherwise (§8) |

Baseline after installing section 8: **57 PASS / 0 FAIL / 1 WARN / 0 SKIP** (the WARN is the journal error-count line).

### Logs

🍓 **THE PI — SSH session**
```bash
journalctl -t wifi-watchdog --no-pager             # every intervention, all boots
systemctl list-timers wifi-watchdog.timer --no-pager   # last + next run
```

An occasional entry after a router restart is the watchdog doing its job. Entries **every 5 minutes for hours** mean WiFi can't be restored that way — go to §8.

---

## 8. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `reconnect attempt failed` every 5 min | Access point down, out of range, or password really changed | `nmcli -f SSID,CHAN,SIGNAL dev wifi list` — is the SSID visible? Then `sudo nmcli con up homeNet1` and read its error |
| Healthcheck: `does not store its password (psk-flags=…)` | Profile expects an agent | Store it — command below |
| You need WiFi off for a while | The watchdog keeps turning it back on | `sudo systemctl stop wifi-watchdog.timer` — `start` again afterwards (reboot also restarts it) |
| WiFi password changed on the router | — | Update the profile — command below |
| Timer `active` but nothing ever logged | Normal while WiFi stays up | — |

**Store or change a WiFi password** — take it from Bitwarden. Put a **space** before `sudo` so bash doesn't save the line in `~/.bash_history` (works with the Pi's default `HISTCONTROL=ignoreboth` — check with `echo $HISTCONTROL`):

🍓 **THE PI — SSH session**
```bash
 sudo nmcli con mod homeNet1 802-11-wireless-security.psk-flags 0 802-11-wireless-security.psk 'WIFI-PASSWORD'
nmcli -g 802-11-wireless-security.psk-flags con show homeNet1      # expect 0
```

Same for `homeNet2`. Both networks share the same password by design.

**Remove the watchdog** (not recommended):
```bash
sudo systemctl disable --now wifi-watchdog.timer
sudo rm /etc/systemd/system/wifi-watchdog.timer /etc/systemd/system/wifi-watchdog.service /usr/local/sbin/wifi-watchdog-auto.sh
sudo systemctl daemon-reload
```

---

## 9. Diagnosing a WiFi outage

The commands that found the 18 Oct cause. All read-only — run them **before** reconnecting anything, so the evidence survives.

🍓 **THE PI — SSH session**
```bash
ip -br link                     # NO-CARRIER on wlan0 = not associated
ip -br addr
nmcli dev status
nmcli -f NAME,DEVICE,STATE,AUTOCONNECT con show
nmcli radio                     # WIFI must be "enabled"
rfkill list                     # Soft/Hard blocked must be "no"
journalctl -u NetworkManager --no-pager | grep -E 'wlan0|homeNet1' | tail -40
journalctl -u wpa_supplicant --no-pager | tail -30
nmcli -f SSID,CHAN,SIGNAL,SECURITY dev wifi list
```

💻 **WINDOWS — PowerShell** — who answers for `.120`?
```powershell
ping -n 2 192.168.0.120
arp -a | findstr "192.168.0.119 192.168.0.120"
```
Compare the MAC against the Pi's: `eth0` = `88:a2:9e:d6:a1:f5`, `wlan0` = `88:a2:9e:d6:a1:f6`. A different MAC on `.120` would mean an IP conflict with another device.

| Key log line | Meaning |
|---|---|
| `need-auth` → `no secrets` → `failed` | §2 — NM gave up; watchdog or `nmcli con up` fixes it |
| `reason=15` / *"pre-shared key may be incorrect"* | Handshake timeout — usually an AP restart, not a wrong key |
| `reason=3` | Access point dropped the client (restart, channel change) |
| `ASSOC-REJECT status_code=16` | AP not ready to accept clients |

> The journal is persistent (NUT cheatsheet §10), so these logs survive reboots — but a reboot or NM restart also changes the state you are trying to observe. Look first.

---

## 10. Router-side follow-ups

- [ ] Optional: check the router's own log for **18 Oct ~18:55** to confirm the restart was the Sunday UPS test (rather than a firmware update or DFS radar event).
- [ ] Pin 5 GHz to a **non-DFS channel (36–48)** instead of auto, to avoid forced channel changes that kick clients off.

---

## Cross-references
- `PI-HTA_addresses-ports_cheatsheet.md` — interface addresses, MACs and NM profile names
- `PI-HTA_change-home-cheatsheet.md` — why WiFi matters most in home 2
- `PI-HTA_backup-restore-cheatsheet.md` — snapshot and restore of the watchdog files
- `nut_cheatsheet.md` §10 — persistent journal
