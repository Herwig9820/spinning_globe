# NUT (Network UPS Tools) — Configuration Cheatsheet

**System:** PI-HTA · Raspberry Pi 5 · Raspberry Pi OS (Bookworm/trixie) · NUT 2.8.1
**UPS:** Eaton 3S700F Gen2 (700 VA / 420 W, USB HID, `vendorid 0463` / `productid ffff`)
**Role:** standalone — one machine, one local UPS, all layers on this Pi
**UPS handle (NUT name):** `eaton3s`

<div style="color:#555555"><i>Goal of this stack: when mains fails and the battery drains to a safe threshold, the Pi shuts itself down cleanly, tells the UPS to cut power, and the UPS restores power (and the Pi cold-boots) when mains returns — all unattended.</i></div>

---

## 0. TL;DR — the order of operations

| # | Step | File / action | Verify with |
|---|------|---------------|-------------|
| 1 | Install | `apt install nut` | `lsusb`, `nut-scanner -U` |
| 2 | Driver | `/etc/nut/ups.conf` + udev | isolated driver test, `upsc` |
| 3 | Server | `/etc/nut/nut.conf` (`MODE`) + start `nut-server` | `upsc eaton3s` |
| 4 | Monitor | `/etc/nut/upsd.users` + `/etc/nut/upsmon.conf` | `upsd` login log |
| 5 | Policy | `ups.conf` (`ignorelb`, thresholds) | `upsc … battery.charge.low` |
| 6 | Killpower | (package-provided hook) | `ls …/system-shutdown/` |
| 7 | Boot persist | `systemctl enable` (already done by pkg) | reboot test |
| 8 | Validate | mains-pull + `upsmon -c fsd` | logs + physical click |
| 9 | Monitor over time | `Eaton_ups_status.sh` (§13) | status, health, outage history |

---

## 1. Architecture — the three layers

NUT is fundamentally a network protocol, so even on a single box it runs as three cooperating processes. The data path is:

```
UPS  ──USB──►  driver (usbhid-ups)  ──socket──►  upsd (server)  ──TCP/localhost──►  upsmon (monitor)  ──►  shutdown
```

| Layer | Process | systemd unit | Job |
|-------|---------|--------------|-----|
| Driver | `usbhid-ups` | `nut-driver@eaton3s.service` | Talks to the UPS over USB; translates HID reports into NUT variables. |
| Server | `upsd` | `nut-server.service` | Reads the driver's socket; exposes UPS state to clients (localhost only here). |
| Monitor | `upsmon` | `nut-monitor.service` | Subscribes to `upsd`, watches `ups.status`, runs the shutdown command. |

<div style="color:#555555"><i>Why three layers for one machine? Because the same upsmon could monitor a UPS attached to a different host. We use the degenerate single-node case (<code>MODE=standalone</code>) but still configure all three.</i></div>

The driver instance is created automatically by **`nut-driver-enumerator`**, which reads `ups.conf` and spins up a `nut-driver@<name>` unit per UPS. You never start the driver by hand.

---

## 2. Hardware & prerequisites

- UPS connected to the Pi by **USB data cable** (monitoring) — separate from the **power cord**.
- Pi PSU plugged into a **battery-backed** outlet, *not* a surge-only one. On the 3S700F Gen2: **4 surge-only** + **4 battery-backup-and-surge** outlets. Power is *not* available from the surge-only bank when on battery. Look for the battery icon on the unit.
- New unit: let the battery charge before trusting any runtime figure.

> **Check the UPS is on the right outlet** the easy way: during the non-destructive test (§11), if the Pi keeps running while the wall plug is out, it's on the battery bank. If it dies instantly, it's on surge-only — move it.

---

## 3. Installation

```bash
sudo apt update
sudo apt install nut
```

Confirm the kernel sees the device, then let NUT's scanner identify it:

```bash
lsusb | grep -i -E 'eaton|mge|0463'        # expect: ID 0463:ffff MGE UPS Systems UPS
sudo nut-scanner -U                         # prints a ready-made ups.conf stanza
```

<div style="color:#555555"><i>The 3S enumerates as an MGE device (Eaton absorbed MGE). The <code>Cannot load IPMI library</code> warning from nut-scanner is harmless — IPMI is for server baseboard controllers, irrelevant to a USB UPS. <code>serial = "Blank"</code> is normal for the 3S; it only matters when distinguishing two identical units.</i></div>

---

## 4. Layer 1 — Driver (`/etc/nut/ups.conf`) + USB permissions

### 4.1 Configure the driver

Append a stanza (name it meaningfully — this handle is used in every later command):

```ini
[eaton3s]
    driver = usbhid-ups
    port = auto
    vendorid = 0463
    productid = ffff
    desc = "Eaton 3S700F Gen2"
```

<div style="color:#555555"><i>Pinning <code>vendorid</code>/<code>productid</code> is more defensive than relying on <code>port = auto</code> alone, given the 3S's reputation for being occasionally finicky on the USB link.</i></div>

### 4.2 Fix USB permissions (the first gotcha)

NUT ships a udev rule granting the `nut` group access to recognised UPS device nodes — **but it only fires on a USB "add" event**. If the UPS was plugged in *before* installing NUT, the existing device node still has default root-only ownership and the driver (which deliberately drops to the unprivileged `nut` user) can't open it. Re-fire the event:

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=0463 --action=add
```

(Replugging the USB data cable achieves the same thing.)

### 4.3 Isolated driver test — prove the bottom layer before building on it

Run the driver **in the foreground, debug mode**, independent of the daemon stack:

```bash
sudo /lib/nut/usbhid-ups -a eaton3s -DD
```

Let it run ~10 s, then `Ctrl-C`. **Success** = it settles into a polling loop printing live values (`UPS.PowerSummary.PresentStatus.ACPresent`, etc.).

| Symptom in debug output | Meaning | Fix |
|---|---|---|
| `Access denied (insufficient permissions)` on **all** devices | `nut` user lacks USB access | §4.2 udev re-trigger |
| Reads descriptors then `failed to claim … Resource busy` | The background `nut-driver@eaton3s` is already running and holding the device | Expected once the service exists — **stop hand-running the driver**; this is normal |
| `nut_libusb_get_interrupt: Connection timed out` → `Quick update` | **Normal for the 3S** — it doesn't push interrupt reports, so the driver polls feature reports instead | none — cosmetic at debug level |

<div style="color:#555555"><i>The driver dropping from root to UID/GID of <code>nut</code> (<code>become_user(nut)</code>) is correct security behaviour, even under sudo. To prove it's purely a permissions issue you can temporarily run with <code>-u root</code>; the permanent fix is the udev rule, because the real service runs as <code>nut</code>.</i></div>

### 4.4 Driver-layer checks

```bash
systemctl is-active nut-driver@eaton3s         # active
ps -ef | grep '[u]sbhid-ups'                   # one process, owned by nut, parented to PID 1
```

---

## 5. Layer 2 — Server (`upsd`)

### 5.1 Enable standalone mode

`MODE` in `/etc/nut/nut.conf` is the master switch. Default `none` = "configured, but run nothing."

```bash
sudo sed -i 's/^MODE\s*=.*/MODE=standalone/' /etc/nut/nut.conf
sudo grep ^MODE= /etc/nut/nut.conf             # MODE=standalone
```

<div style="color:#555555"><i><b>[VERIFY]</b> The NUT config files are owned <code>root:nut</code> mode <code>640</code> — not world-readable, because some hold credentials. A plain <code>grep</code> as your normal user returns <code>Permission denied</code>; that's correct hardening, just use <code>sudo</code>.</i></div>

### 5.2 Start and verify

```bash
sudo systemctl start nut-server
systemctl is-active nut-server                 # active
upsc eaton3s                                    # full variable dump
```

`upsc` is a **read-only localhost query that needs no authentication** — the clean way to confirm the driver→server path and see everything the UPS exposes. Key fields to sanity-check:

| Variable | Healthy value (mains) | Notes |
|---|---|---|
| `ups.status` | `OL` | On Line. `OB`=on battery, `LB`=low battery |
| `battery.charge` | `100` (when charged) | |
| `battery.charge.low` | `20` (factory) → we change to `50` | see §7 |
| `device.model` | `Eaton 3S 700` | |
| `output.voltage` / `…frequency.nominal` | `230` / `50` | EU |
| `ups.delay.shutdown` / `ups.delay.start` | `20` / `30` | killpower timing (§8) |
| `ups.load` | may read `0` | the Pi's tiny draw is below the meter's resolution — not a fault (confirm via §11) |

---

## 6. Layer 3 — Monitor (`upsmon`)

This is the layer that actually shuts the Pi down. It touches two files.

### 6.1 Define the account `upsd` will accept — `/etc/nut/upsd.users`

```ini
[upsmon]
    password = <PASSWORD>
    upsmon primary
```

<div style="color:#555555"><i><code>upsmon primary</code> grants this account the <i>primary</i> role: this host owns the UPS, is the last to shut down, and is the only one allowed to issue killpower. (<code>primary</code>/<code>secondary</code> are NUT 2.8 terms; older docs say <code>master</code>/<code>slave</code> — 2.8.1 still accepts both.)</i></div>

Reload the server so it picks up the account:

```bash
sudo systemctl reload nut-server
```

### 6.2 Add the MONITOR line — `/etc/nut/upsmon.conf`

The Debian default `upsmon.conf` already has every operational directive (`MINSUPPLIES`, `SHUTDOWNCMD`, `POWERDOWNFLAG`, timing). The **only** line you add:

```ini
MONITOR eaton3s@localhost 1 upsmon <PASSWORD> primary
```

Five fields after `MONITOR`, in this exact order:

| Field | Value | Meaning |
|---|---|---|
| system | `eaton3s@localhost` | which UPS, via local `upsd` |
| powervalue | `1` | this UPS feeds 1 power supply to this host |
| username | `upsmon` | must match `upsd.users` |
| password | `<PASSWORD>` | must match `upsd.users` |
| type | `primary` | role, as above |

> **[VERIFY] — password rules (these cost real time):**
> - **No `#`** — it's the comment character; NUT silently truncates the line at it and you get a baffling *"old-style MONITOR line without a username"* error.
> - **No spaces, no quotes.** Letters and digits are safest.
> - The same string must appear **identically** in `upsd.users` and the `MONITOR` line.

### 6.3 Start and verify the link

```bash
sudo systemctl reset-failed nut-monitor        # clears any crash-loop lockout
sudo systemctl restart nut-monitor
systemctl is-active nut-monitor                 # active
```

Confirm it didn't just *parse* but actually *authenticated*. The **server side** is the gold-standard proof:

```bash
ps -ef | grep '[u]psmon'                                   # TWO processes: root parent + nut child
journalctl -u nut-server --no-pager | grep -i 'logged into'
# → User upsmon@::1 logged into UPS [eaton3s]   (::1 = IPv6 loopback, fine)
```

<div style="color:#555555"><i>upsmon forks into a privileged parent (runs the shutdown) and an unprivileged child (does the polling). Seeing both, plus the server's login record, means the chain is live end-to-end.</i></div>

#### Field-count debugging (when the MONITOR line misbehaves)

```bash
sudo awk '$1=="MONITOR"{print "tokens:", NF-1}' /etc/nut/upsmon.conf   # want 5
```

| `awk` says | NUT says | Cause |
|---|---|---|
| 5 | 5 | correct |
| 6+ | — | stray token (leftover placeholder, duplicated word) **or** a space inside the password |
| 5 | 4 ("no username") | a quote or `#` glues/truncates a field — `awk` ignores quotes & `#`, NUT honours them |

---

## 7. Shutdown policy — *when* to trigger

**Decision made for PI-HTA: shut down at 50% charge** (not the factory 20%), governed by charge alone.

The subtlety: setting `battery.charge.low = 50` **alone does nothing**. The 3S asserts its `LB` flag from its own internal hardware limit (20%), and by default NUT just watches for that flag. `ignorelb` moves the decision into NUT's software — *then* the override takes effect.

Add to the `[eaton3s]` stanza in `/etc/nut/ups.conf`:

```ini
    ignorelb
    override.battery.charge.low = 50
    override.battery.runtime.low = -1
```

| Directive | Effect |
|---|---|
| `ignorelb` | NUT ignores the UPS's hardware LB flag; derives LB from `battery.charge < battery.charge.low` (or runtime). |
| `override.battery.charge.low = 50` | LB asserts when charge drops below 50%. |
| `override.battery.runtime.low = -1` | Disables the secondary runtime trigger, so charge is the *sole* governor. |

Apply and verify:

```bash
sudo systemctl restart nut-driver@eaton3s
upsc eaton3s 2>/dev/null | grep -E 'battery.charge.low|battery.runtime.low|ignorelb'
# battery.charge.low: 50
# battery.runtime.low: -1
# driver.flag.ignorelb: enabled
```

<div style="color:#555555"><i>Restarting the driver briefly drops upsmon's connection — you'll see <code>Communications … lost</code> then <code>… established</code> in the monitor log. Expected.</i></div>

---

## 8. Killpower hand-off

What guarantees the Pi comes back after an outage *and* doesn't sit halted on battery forever:

1. upsmon (primary) decides to shut down → creates flag file **`/etc/killpower`** → runs `SHUTDOWNCMD` (`/sbin/shutdown -h +0`).
2. OS shuts down. At the final stage, the systemd shutdown hook **`/usr/lib/systemd/system-shutdown/nutshutdown`** sees the flag and commands the UPS to cut power after `ups.delay.shutdown` (≈20 s).
3. UPS cuts its outlets → Pi fully off, battery stops draining.
4. Mains present → UPS restores outlets after `ups.delay.start` (≈30 s) → Pi cold-boots → stack auto-starts.

Verify the hook exists (installed by the package — nothing to configure):

```bash
ls -l /usr/lib/systemd/system-shutdown/nutshutdown    # -rwxr-xr-x … nutshutdown
```

<div style="color:#555555"><i><code>driver.flag.allow_killpower: 0</code> is fine to leave as-is — the shutdown-time power-off is done by a separate <code>upsdrvctl shutdown</code> invocation, not the running driver, so it doesn't need that flag.</i></div>

---

## 9. Boot persistence

The whole point of the system is to survive power events, so the stack must auto-start. Debian enables the units on install — confirm:

```bash
systemctl is-enabled nut.target nut-driver-enumerator.path nut-driver-enumerator.service \
                     nut-server.service nut-monitor.service 'nut-driver@eaton3s.service'
# all → enabled
```

<div style="color:#555555"><i>The driver instance's persistence actually comes from <code>nut-driver-enumerator</code> recreating it at boot from <code>ups.conf</code>, not from its own symlink — so don't worry if it ever shows <code>static</code>/<code>generated</code> instead of <code>enabled</code>.</i></div>

**`is-enabled` only says they *should* start — prove they *do* with a reboot** (this also catches any USB claim race on cold boot):

```bash
sudo reboot
# reconnect, then:
systemctl is-active nut-driver@eaton3s nut-server nut-monitor    # 3× active
upsc eaton3s ups.status                                          # OL
journalctl -u nut-server -b --no-pager | grep -i 'logged into'   # fresh login THIS boot
```

---

## 10. Reading the logs

Each layer logs under its own unit. `-f` follows live; `-b` = current boot; `-b -1` = previous boot (**requires persistent journald — see note below**).

```bash
journalctl -u nut-monitor -f                 # live monitor events (best for tests)
journalctl -u nut-server  --no-pager | tail  # server / client logins
journalctl -u nut-driver@eaton3s --no-pager  # driver-level issues
```

### Monitor log lines and what they mean

| Log line | Meaning |
|---|---|
| `UPS eaton3s@localhost on battery` | Mains lost → `OB`. Riding; no action yet. |
| `UPS eaton3s@localhost on line power` | Mains restored → `OL`. |
| `Communications with UPS … established` | upsmon (re)connected to `upsd` and is reading data. |
| `Communications with UPS … lost` / `Poll … failed - Driver not connected` | Driver restarted or USB dropped. Transient if it re-establishes within seconds. |
| `UPS … battery is low` / status `OB LB` | Crossed the 50% trigger → shutdown sequence begins. |
| `Using power down flag file /etc/killpower` | Normal startup line — names the killpower flag. |
| `fopen /run/nut/upsmon.pid: No such file…` | Harmless on first start. |
| `upsnotify: … not running as a service unit now` | Harmless — about systemd watchdog notification, not the UPS link. |

> **Persistent journal (recommended).** By default this Pi image keeps the journal in RAM (`journalctl -F JOURNAL_PATH` shows `/run/log/journal/...`), so it's wiped on every reboot — and the post-mortem of a power event is exactly what you'd lose. **Note (learned the hard way):** the common "just `mkdir /var/log/journal` and `Storage=auto` picks it up" trick does **not** work on this image — journald stays volatile even with the directory present and after a `--flush`. Set it explicitly instead:
> ```bash
> sudo mkdir -p /etc/systemd/journald.conf.d
> printf '[Journal]\nStorage=persistent\n' | sudo tee /etc/systemd/journald.conf.d/zz-persistent.conf
> sudo reboot
> ```
> <span style="color:#555555"><i>The <code>zz-</code> prefix makes this drop-in win over any distro default; a clean reboot (not just a journald restart) lets the boot-time flush promote logs to disk under the new setting.</i></span>
> Verify after reboot: `sudo ls /var/log/journal/` shows a folder named with your machine ID (e.g. `2c157f0128…`) containing `.journal` files. <span style="color:#555555"><i>(Don't trust <code>journalctl -F JOURNAL_PATH</code> to confirm — it lists where <i>old</i> entries lived and keeps showing <code>/run</code> even after the switch.)</i></span> Thereafter, `journalctl --list-boots` listing more than one boot is the everyday proof it's sticking.
> Tradeoff: disk writes (negligible on SSD; mild SD-card wear). journald self-caps its size.

---

## 11. End-to-end validation

### 11a. Non-destructive — detection, ride-through, recovery (safe)

At full charge (≫50%), it must detect the outage and **not** shut down.

```bash
journalctl -u nut-monitor -f
```
Then **unplug the UPS from the wall**. Expect, within ~5 s:
```
UPS eaton3s@localhost on battery
```
Wait ~10 s (it should just ride), plug back in, expect:
```
UPS eaton3s@localhost on line power
```
`Ctrl-C` to stop. **Bonus check:** if your SSH session stays alive throughout, the Pi is confirmed on a battery-backed outlet (resolves any `ups.load: 0` doubt).

### 11b. Destructive — full shutdown → killpower → auto-reboot (the real one)

> Run only when ready and **physically near the UPS**. ~2 minutes downtime.

```bash
sudo upsmon -c fsd
```

`fsd` = force shutdown: forces the critical-event path exactly as a real `LB` would. Expected sequence:

1. SSH drops as the Pi shuts down.
2. **UPS clicks off** ~20 s after shutdown completes.
3. **UPS clicks back on** ~30 s later (mains present).
4. Pi cold-boots; stack auto-starts.

The audible **off-then-on click** is the proof killpower fired. After it returns:

```bash
systemctl is-active nut-driver@eaton3s nut-server nut-monitor    # 3× active
journalctl -b -1 -u nut-monitor --no-pager | tail -n 15          # needs persistent journal (§10)
```

*Fallback:* if the UPS doesn't auto-restore, power-cycle it by hand. Not expected with `ups.delay.start = 30` and mains present.

---

## 12. Gotchas & lessons (the time-wasters)

| Symptom | Root cause | Fix |
|---|---|---|
| Driver: `Access denied` on all USB devices | UPS plugged in before NUT install; udev rule never fired | §4.2 re-trigger udev |
| Driver: `Resource busy` after reading descriptors | Background `nut-driver@` already holds the device | Expected — don't hand-run the driver |
| `Permission denied` reading `/etc/nut/*` as normal user | Files are `root:nut 640` (correct) | use `sudo` |
| upsmon: `old-style MONITOR line without a username` | Line parses to 4 fields — missing username, **or** a `#` in the password truncating it, **or** a quote merging fields | Make it exactly 5 bare fields; no `#`/quotes/spaces |
| `awk` counts 5 but NUT counts 4 | `awk` ignores quotes & `#`; NUT honours them | Remove quotes; strip `#` from password |
| 50% threshold has no effect | `ignorelb` missing — NUT still trusting the UPS's 20% hardware flag | add `ignorelb` (§7) |
| `journalctl -b -1` empty | Volatile (RAM) journal | enable persistent journald (§10) |
| `nut_libusb_get_interrupt: Connection timed out` | Normal 3S polling behaviour | ignore |
| `ups.status` never shows `CHRG`, even while recharging | The 3S doesn't report a charging flag — `OL` only | ignore; `Eaton_ups_status.sh` judges by time since the last outage instead (§13) |
| `ups.realpower` / `ups.load` jump between ~22 W / 4 % and 0 | The Pi's draw is at the bottom of the meter's range | ignore — coarse meter, not a fault |

---

## 13. Battery status, health & outage history — `Eaton_ups_status.sh`

One read-only command that answers three questions: *what is the UPS doing now*, *how is the battery holding up*, and *when did the power last go out*.

| | |
|---|---|
| **On the Pi** | `~/scripts/Eaton_ups_status.sh` |
| **Backup copy** | `C:\Users\herwi\OneDrive\Documents\myLab\Arduino\spinning_globe\Raspberry_Pi_5\` |
| **Needs** | nothing — no sudo, no password, no config change |
| **Sources** | `upsc eaton3s` (live values) + upsmon's lines in the persistent journal (§10) |

### 13.1 Run it

🍓 **THE PI — SSH session**
```bash
Eaton_ups_status.sh          # last 10 power events
Eaton_ups_status.sh 30       # last 30
```

💻 **WINDOWS — PowerShell** — without logging in (full path needed: `~/scripts` is not on the PATH of a command sent over `ssh`):
```powershell
ssh pi "~/scripts/Eaton_ups_status.sh"
```

### 13.2 Install or update

💻 **WINDOWS — PowerShell**
```powershell
scp "C:\Users\herwi\OneDrive\Documents\myLab\Arduino\spinning_globe\Raspberry_Pi_5\Eaton_ups_status.sh" pi:~/scripts/
```

🍓 **THE PI — SSH session** — strip Windows line endings (harmless if there are none), make it executable:
```bash
sed -i 's/\r$//' ~/scripts/Eaton_ups_status.sh && chmod +x ~/scripts/Eaton_ups_status.sh
```

The one setting inside the script is `BATTERY_INSTALLED` at the top — the date the current battery went into service. **Change it when the battery is replaced** (§13.5).

### 13.3 Example output (18 Oct 2026)

```
== Battery status  (2026-10-18 15:06) ==
  Status                 OL  (on mains)
  Charge                 99 %
  Shutdown threshold     50 %
  Runtime estimate       71 min to empty at current load (UPS's own estimate)
  Load                   0 %
  Real power             0 W
  Output voltage         230.0 V

== Battery health ==
  Replace-battery flag   not set (OK)
  Charge on mains        99 % — recharging after the outage that ended 18/10 13:44 (normal)
  Battery type           PbAc
  Battery in service     since 2026-06-10 (4 months; lead-acid UPS batteries typically last 3-5 years)

== Power events (newest first) ==
  2026-10-18 13:41:06  outage, 2 min 55 s

  History reaches back to 2026-06-14 16:08:28 (2 boot(s) in the journal).
  Not seen: outages while the Pi was already off, and blips shorter than ~5 s (upsmon's poll interval).
```

### 13.4 Reading it

| Line | What it means | Act when |
|---|---|---|
| `Status` | `ups.status` in plain words (§14 flags) | anything other than `OL` while mains is present |
| `Charge` | UPS's own estimate, derived from battery voltage — approximate | — |
| `Shutdown threshold` | the 50 % trigger from §7 | it isn't 50 → `ignorelb`/override lost (§7) |
| `Runtime estimate` | UPS's guess to **empty**, not to the 50 % shutdown — real usable time is well under this | — |
| `Load` / `Real power` | coarse at the Pi's tiny draw; 22 W and 0 W both seen (§12) | — |
| `Replace-battery flag` | the `RB` flag — the UPS's own verdict on the battery | **SET → replace the battery** |
| `Charge on mains` | only shown below 100 %. "Normal" within 24 h of an outage or reboot | "worth watching" — below 100 % with no outage or reboot for a day |
| `Battery in service` | age from `BATTERY_INSTALLED` | beyond ~3 years → start watching the run-down test closely |
| Power events | each outage with start time and duration; outages that ended in a shutdown; `upsmon -c fsd` tests | frequent short outages → worth knowing, not a UPS fault |
| `History reaches back to` | oldest entry in the journal — anything older is simply not known | it moves forward suddenly → journal was cleared, or persistence lost (§10) |

**Blind spots of the outage history:**
- Outages while the Pi was **already off** — nothing was running to log them.
- Blips **shorter than ~5 s** — upsmon only polls that often. The UPS rides through them anyway.
- An outage that ended in a **UPS-triggered shutdown** has no logged end — the Pi was off when mains returned. The script says so instead of inventing a duration.

### 13.5 Battery health — what this UPS can and cannot tell you

The 3S is a basic offline UPS. Checked on 18 Oct 2026 (`upsc eaton3s`, `upscmd -l eaton3s`):

| Available | Not available on the 3S |
|---|---|
| `RB` replace-battery flag | **No battery self-test** command (`test.battery.*` absent) |
| `battery.charge`, `battery.runtime` (estimates) | No `battery.voltage`, no `input.voltage` |
| `ups.load`, `ups.realpower` (coarse) | No `CHRG` / `DISCHRG` flags |
| | No battery manufacturing date |

So battery health rests on three things, from strongest to weakest:

1. **`RB` flag set** → replace now.
2. **The yearly run-down test** (§13.6) — the only real measurement of remaining capacity.
3. **Age.** In service since **10 June 2026**; sealed lead-acid UPS batteries typically last 3–5 years → expect a replacement somewhere **mid-2029 to mid-2031**.

**After replacing the battery:** set `BATTERY_INSTALLED` to the new date in the script (on the Pi *and* the OneDrive copy), and start a new baseline row in the run-down log.

### 13.6 Yearly run-down test

Measures how long the battery holds the real load. Only the *trend* against your own first measurement matters — the UPS's charge figure is a voltage-based estimate, so the absolute number means little, but the same method at the same load each year is comparable.

**Conditions:** UPS on mains for at least 24 h since the last outage, charge at 100 % (or the highest it reaches), same devices on the battery bank as last time. Stay near the UPS. 80 % is far above the 50 % shutdown, so the Pi never goes down.

🍓 **THE PI — SSH session** — log charge and power once a minute:
```bash
while true; do echo "$(date +%T)  $(upsc eaton3s battery.charge 2>/dev/null) %  $(upsc eaton3s ups.realpower 2>/dev/null) W"; sleep 60; done
```

🔧 **PHYSICAL** — pull the UPS plug from the wall. When the log first shows **80 %** or below, plug it back in, then `Ctrl-C`.

The minutes from unplug to the first 80 % line are the result. `Eaton_ups_status.sh` afterwards also shows the outage with its exact duration.

**Log:**

| Date | Start charge | Real power (W) | Minutes to 80 % | Notes |
|---|---|---|---|---|
| 2026-__-__ | | | | first measurement — the baseline |
| | | | | |

**Reading the trend:** a steady, clear decline against the baseline — say a third shorter — means plan a battery replacement. A sudden large drop between two tests means replace soon, whatever the `RB` flag says.

---

## 14. Reference

### Files

| Path | Purpose |
|---|---|
| `/etc/nut/nut.conf` | `MODE` master switch |
| `/etc/nut/ups.conf` | driver(s) + per-UPS overrides |
| `/etc/nut/upsd.conf` | server listen/access (default: localhost) |
| `/etc/nut/upsd.users` | accounts `upsd` accepts |
| `/etc/nut/upsmon.conf` | monitoring + shutdown behaviour |
| `/etc/killpower` | killpower flag (created at shutdown) |
| `/usr/lib/systemd/system-shutdown/nutshutdown` | killpower hook |
| `/lib/nut/usbhid-ups` | driver binary (foreground tests) |

### `ups.status` flags

`OL` on line · `OB` on battery · `LB` low battery · `RB` replace battery · `OL CHRG` charging (never reported by the 3S) · `OB LB` → triggers shutdown.

### Everyday commands

```bash
Eaton_ups_status.sh                # status, battery health, outage history (§13)
upsc eaton3s                       # full variable dump
upsc eaton3s ups.status            # one variable
systemctl status nut-monitor       # service state
journalctl -u nut-monitor -f       # live events
sudo upsmon -c fsd                 # force shutdown test (destructive)
sudo systemctl restart nut-driver@eaton3s   # reload driver after ups.conf change
```

### Our committed config values

| Setting | Value |
|---|---|
| UPS name | `eaton3s` |
| Driver | `usbhid-ups`, `vendorid 0463`, `productid ffff` |
| MODE | `standalone` |
| Shutdown trigger | 50% charge (`ignorelb` + `override.battery.charge.low = 50`, `runtime.low = -1`) |
| `ups.delay.shutdown` / `ups.delay.start` | 20 s / 30 s |
| Monitor role | `primary` |
| Battery in service since | 10 June 2026 (`BATTERY_INSTALLED` in `Eaton_ups_status.sh`) |

---

<div style="color:#555555"><i>Cross-refs: health checks for this stack → <code>~/scripts/pi_healthcheck.sh</code> (NUT section — to be added). Status & outage history → <code>~/scripts/Eaton_ups_status.sh</code> (§13). Config backup → <code>~/scripts/nut_snapshot.sh</code> (see <code>PI-HTA_backup-restore-cheatsheet.md</code>, Part 1 §A). Credentials → Bitwarden.</i></div>
