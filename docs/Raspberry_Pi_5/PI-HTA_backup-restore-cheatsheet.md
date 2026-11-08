# PI-HTA — Backup & Restore Cheatsheet

---

## ⚠️ First: how to read this cheatsheet

Commands in this document run on **three different machines**. Running one in the
wrong place is the single most common way this procedure goes wrong.

Every code block below has a **banner line** directly above it saying where it runs.
Never assume from the section heading — always read the banner.

### The three places

| Banner | What it is | How to get there | Prompt looks like |
|---|---|---|---|
| 💻 **WINDOWS — PowerShell** | Your laptop | Open Windows Terminal / PowerShell | `PS C:\Users\herwi>` |
| ⌨️ **WINDOWS — Command Prompt** | Your laptop, older shell — **required for binary transfers** | Windows key → type `cmd` → Enter | `C:\Users\herwi>` |
| 🍓 **THE PI — SSH session** | The Raspberry Pi | Type `ssh pi` in PowerShell | `herwig@PI-HTA:~ $` |
| 🐧 **WINDOWS — WSL** | Linux *inside* Windows (see below) | Type `wsl` in PowerShell | `herwig@MSI:/mnt/c/...$` |

### What is WSL, and do I have it?

**WSL** (Windows Subsystem for Linux) is a Linux system that runs *inside* your Windows
PC. It's not a separate machine and it's not a virtual machine you have to manage — it's
a Linux command prompt in a window, sharing your PC's disks.

**Why it appears here:** a few backup jobs need Linux tools that Windows doesn't have —
it offers Linux versions of `dd` and `gunzip`. These appear in this document only as
*optional* alternatives — see the note at the end of this section.

**Your Windows drives appear under `/mnt/`.** So `C:\users\herwi\...` is reached as
`/mnt/c/users/herwi/...`. Same files, Linux-style path.

**Do you have it?**

💻 **WINDOWS — PowerShell**
```powershell
wsl -l -v
```

| What you see | What it means |
|---|---|
| A list with a distribution name (e.g. `Ubuntu`) and `Running`/`Stopped` | Installed and ready. |
| `Windows Subsystem for Linux has no installed distributions` | WSL exists but has no Linux in it — install below. |
| `wsl` is not recognised, or a page of help text | Not installed — install below. |

**To install** (one command, then a reboot, ~10 minutes):

💻 **WINDOWS — PowerShell, run as Administrator** (right-click → Run as administrator):
```powershell
wsl --install
```

Reboot when it asks. On first launch it prompts for a Linux username and password —
these are separate from both your Windows login and your Pi login. Write them down.

> 📋 **You probably don't need WSL at all.** Every essential procedure in this document
> runs without it: verification uses 7-Zip and PowerShell, and the restore in Scenario 2
> uses Raspberry Pi Imager. WSL appears only as an optional alternative. Don't install it
> unless you want it for other reasons.

### How to tell where you are

Look at your prompt before pasting anything:

- Starts with `PS ` → you're in **PowerShell**.
- Starts with `C:\` and **no** `PS ` → you're in **Command Prompt** (cmd.exe).
- Contains `PI-HTA` → you're on **the Pi**.
- Looks like Linux but says something *other* than `PI-HTA` → you're in **WSL** (your own PC).

> ⚠️ **PowerShell and Command Prompt look nearly identical** — the only difference is the
> `PS ` at the start. That two-character difference matters: PowerShell **corrupts binary
> files** when writing them with `>`, and Command Prompt does not. See Step 6 (Stream the image) of the full
> SSD image procedure.

> 🔴 **This last distinction matters most in Scenario 2.** The Pi prompt and the WSL
> prompt both look like Linux. The only difference is the machine name. Scenario 2
> contains a `dd` command that **erases a disk** — run it on the wrong machine and you
> destroy the wrong drive. Check the machine name in the prompt every time.

### Getting between them

💻 **WINDOWS — PowerShell** — log in to the Pi:
```powershell
ssh pi
```

🍓 **THE PI — SSH session** — log back out to Windows:
```bash
exit
```

### If a command fails immediately

- `... is not recognized as the name of a cmdlet` → you pasted a Pi command into PowerShell.
- `command not found` → you pasted a Windows command into the Pi.
- `An empty pipe element is not allowed` → you pasted a multi-line bash command
  (with a trailing `\`) into PowerShell. Bash continues lines with `\`; PowerShell does not.

In all three cases: nothing was damaged. Move to the right machine and try again.

---

## Backup strategy overview

| Type | Tool | What it captures | Size | How often |
|------|------|-----------------|------|-----------|
| Config snapshots | `pi_snapshot.sh`, `nut_snapshot.sh`, `HA_snapshot.sh`, `Node-RED_snapshot.sh` | Per-component config, service state, device DB, UPS policy | ~150 KB – few MB | Before any change |
| Full SSD image | `dd` over SSH | Everything — OS, data, Docker, all configs | ~5–6 GB compressed | Before major changes |

Both are **complementary** — the snapshot is fast and readable; the image is the
ultimate safety net.

---

# PART 1 — TAKING A BACKUP

## A. Config snapshot (fast, ~10 seconds)

There are four snapshot scripts, each writing to its own folder on the Pi:

| Script (in `~/scripts/`) | Output folder | Captures |
|---|---|---|
| `pi_snapshot.sh` | `~/pi_snapshot` | System baseline: OS, network, services, Mosquitto, Z2M (incl. `coordinator_backup.json`), HA shell, WiFi watchdog (`wifi-watchdog/`) |
| `nut_snapshot.sh` | `~/nut_snapshot` | NUT/UPS config + live policy + systemd state |
| `HA_snapshot.sh` | `~/ha_snapshot` | Deep Home Assistant config (`.storage`, custom_components, dashboards) |
| `Node-RED_snapshot.sh` | `~/nr_snapshot` | All Node-RED flows, context, installed nodes |

They're independent and read-only, so the order doesn't matter. Each uses `sudo`
internally to read root-owned config, so it needs a **terminal** to prompt for your
password — which is exactly why a plain `ssh pi "…"` (no terminal) won't do.

### Step 1 — run the snapshots. Pick **one** of the two options below.

#### Option A — one command, without logging in

The `-t` gives sudo a terminal; running all four in a single session means you type
your password just once, near the start.

💻 **WINDOWS — PowerShell**
```powershell
ssh -t pi "~/scripts/pi_snapshot.sh; ~/scripts/nut_snapshot.sh; ~/scripts/HA_snapshot.sh; ~/scripts/Node-RED_snapshot.sh"
```

#### Option B — log in first, then run them one by one

Slower but easier to see what each script does. Sudo prompts once, then caches for
the rest.

💻 **WINDOWS — PowerShell** — log in:
```powershell
ssh pi
```

🍓 **THE PI — SSH session** — now run the four scripts:
```bash
~/scripts/pi_snapshot.sh
~/scripts/nut_snapshot.sh
~/scripts/HA_snapshot.sh
~/scripts/Node-RED_snapshot.sh
```

🍓 **THE PI — SSH session** — when finished, return to Windows for Step 2 (Copy snapshots to OneDrive):
```bash
exit
```

> ⚠️ Do **not** use `ssh pi "~/scripts/pi_snapshot.sh"` without `-t`. With no terminal,
> the internal `sudo` calls can't prompt, fail, and are swallowed by the scripts'
> `2>/dev/null` — leaving a snapshot that *looks* complete but is silently missing every
> root-owned file (for `nut_snapshot.sh`, that's **all** of `/etc/nut`).

### Step 2 — copy all four snapshots to OneDrive

Windows `scp.exe` cannot handle spaces in the destination path, so we stage each via a
temp folder. Note the folder names differ from the script names (`HA_snapshot.sh` →
`ha_snapshot`, `Node-RED_snapshot.sh` → `nr_snapshot`).

💻 **WINDOWS — PowerShell**
```powershell
$snaps = "pi_snapshot","nut_snapshot","ha_snapshot","nr_snapshot"
$dest  = "C:\Users\herwi\OneDrive\Documents\myLab\Arduino\spinning_globe\Raspberry_Pi_5"
foreach ($s in $snaps) {
    Remove-Item -Recurse -Force "C:\${s}_tmp" -ErrorAction SilentlyContinue
    scp -r "pi:~/$s" "C:\${s}_tmp"
    robocopy "C:\${s}_tmp" "$dest\$s" /E /PURGE
    Remove-Item -Recurse -Force "C:\${s}_tmp"
}
```

`/E` copies all subfolders; `/PURGE` removes stale files at the destination — no manual
delete needed. Each snapshot lands in its own OneDrive subfolder.

> 📋 Paste all the `foreach ($s in $snaps) { … }` lines **in one go** — ignore
> PowerShell's warning about multi-line statements. Press Enter once after pasting to run.

> 📋 **Four `scp` calls means four authentications.** With Bitwarden's *Ask for
> authorization* set to **Remember until vault is locked**, you approve once and the loop
> runs through. Set to prompt every time, you get four popups spread across the loop and it
> stalls waiting for each — worth knowing before you start it and walk away.

---

## B. Full SSD image (slow, ~60 min)

### Step 1 — Zero-fill free space first

This makes the image compress well.

💻 **WINDOWS — PowerShell** — log in:
```powershell
ssh pi
```

🍓 **THE PI — SSH session**
```bash
dd if=/dev/zero of=/home/herwig/zero.tmp bs=4M status=progress; rm /home/herwig/zero.tmp
```

Expected output: fills ~200+ GB, ends with `No space left on device` — that is **normal**
and is how the command is supposed to end.

### Step 2 — One-time setup: password-less `dd` on the Pi

> 🔵 **Normally needed only once**, but re-running it is completely harmless — it
> overwrites the file with identical content. If you're unsure whether you did it, just
> do it again. Nothing breaks.

### Why this step exists

When you type `sudo` on the Pi, Linux normally asks for your password. That works
because you're sitting in an SSH session — there's a screen to show the question on and
a keyboard to answer it.

Step 6 (Stream the image) is different. You launch it from Command Prompt on Windows, and it runs on the Pi
with **no screen and no keyboard attached** — the connection is busy carrying the disk
image back to Windows. So if the Pi asks for a password, the question goes nowhere and
the backup fails.

The obvious fix would be to force a keyboard connection with `ssh -t`. That doesn't work
either: that kind of connection quietly alters some of the data passing through it (it's
built for text, not raw disk data), so the image arrives damaged and won't restore.

So the only clean solution is to tell the Pi in advance: *for this one exact command,
don't ask.* That's what this step sets up.

### Do you already have it?

🍓 **THE PI — SSH session** — ask the Pi what you may run without a password:
```bash
sudo -l
```

Read the output and look for lines containing `NOPASSWD`:

| What you see | What it means |
|---|---|
| `NOPASSWD: ALL` | Passwordless sudo for everything. **Skip to Step 3 (Sanity check)** — no rule needed. |
| Any `NOPASSWD:` line mentioning `dd` — with or without arguments after it | A rule is already in place. **Skip to Step 3 (Sanity check).** |
| `NOPASSWD` lines exist, but none mention `dd` | Create the rule — continue below. |
| No `NOPASSWD` line at all | Create the rule — continue below. |

> 📋 The rule may live under any filename in `/etc/sudoers.d/` — don't go looking for
> `herwig-ddimage` specifically. `sudo -l` reports what's actually in force, whatever the
> file is called, which is why it's the check to trust.
>
> If your `dd` line has **no arguments** after it (just `NOPASSWD: /usr/bin/dd`), the
> permission is broader than this cheatsheet describes: it allows *any* `dd`, including
> ones that write to disks, without a password prompt. Backups work fine, and the ⚠️
> "settings must match exactly" warning in Step 2 (One-time setup) doesn't apply to you. What you lose is an
> accident guard rail — a mistyped `sudo dd of=…` runs instantly instead of pausing for a
> password. Worth tightening some day; not urgent.

### Creating the rule

🍓 **THE PI — SSH session** — first check which disk is the boot disk, and where `dd`
lives:
```bash
lsblk
command -v dd
```

> 📋 **What the parts of the `dd` command mean.** The backup command is
> `sudo dd if=/dev/sda bs=4M status=none`. Everything after `dd` is a setting, written as
> `name=value`:
>
> | Setting | Meaning |
> |---|---|
> | `if=/dev/sda` | **i**nput **f**ile — which disk to read |
> | `bs=4M` | **b**lock **s**ize — read 4 MB at a time |
> | `status=none` | don't print a progress summary (it would end up inside the image file) |
>
> These matter below because the sudoers rule you're about to create includes them
> word-for-word.

Confirm `lsblk` shows `/dev/sda` as the disk holding `/` (the root filesystem), and that
`command -v dd` prints `/usr/bin/dd`. If either differs, stop and adjust the line below
to match — otherwise the rule won't work.

🍓 **THE PI — SSH session** — create the rule (the `\` at the end of the first line is
bash line-continuation; this is **one** command over two lines):
```bash
echo 'herwig ALL=(root) NOPASSWD: /usr/bin/dd if=/dev/sda bs=4M status=none' \
  | sudo tee /etc/sudoers.d/herwig-ddimage
sudo chmod 0440 /etc/sudoers.d/herwig-ddimage
sudo visudo -c
```

`sudo visudo -c` must end with `... parsed OK`. If it doesn't, delete the file
(`sudo rm /etc/sudoers.d/herwig-ddimage`) and try again — a broken sudoers file can lock
you out of `sudo` entirely.

**Scope of this rule:** it permits *only* that exact read-only command. It cannot be used
to write to any disk, and every other `dd` invocation still requires your password.

> ⚠️ **This rule and the Step 6 command are now a matched pair.** The rule permits one
> exact command line. If you ever change one of the settings after `dd` — `if=`, `bs=` or
> `status=` — you must make the same change in both places, otherwise `sudo` stops
> recognising the command, asks for a password, and those prompt bytes land inside your
> image file, corrupting it silently.
>
> To change a setting: edit `/etc/sudoers.d/herwig-ddimage` with
> `sudo visudo -f /etc/sudoers.d/herwig-ddimage`, make the same change in Step 6, and
> re-run `sudo visudo -c` to confirm it still parses.

### Step 3 — Ten-second sanity check before committing an hour

Before starting a transfer that takes an hour, confirm `sudo` isn't altering the data on
its way through. If it were, you'd get a backup that completes normally, looks the right
size, and is silently unrestorable — the worst possible failure.

🍓 **THE PI — SSH session** — same command twice, once without `sudo`, once with:
```bash
dd if=/usr/bin/dd bs=4M status=none | md5sum
sudo dd if=/usr/bin/dd bs=4M status=none | md5sum
```

- **Two identical hashes** → the stream is clean. Proceed.
- **Two different hashes** → something is altering the data. Stop; the image would be
  corrupt.

> 📋 **Stay logged in to the Pi** — Step 4 (Quiesce) continues in this same session. If you're
> skipping Step 4 (Quiesce), type `exit` now and go to Step 6 (Stream the image).

### Step 4 — Quiesce the services *(optional but recommended)*

**The problem this solves.** `dd` reads the disk sequentially over about an hour. Sector
1,000 is read in minute one; sector 9,000,000 in minute fifty. Meanwhile the system keeps
writing. So the image is not a photograph of one instant — it's a **smear across an
hour**, with different parts captured at different moments.

The technical term is **crash-consistent**: the image is equivalent to what you'd get by
pulling the power cord. Not a clean shutdown, but not random garbage either.

**What that means in practice:**

| Part of the system | Risk | Why |
|---|---|---|
| The OS itself (`/usr`, `/lib`, `/bin`) | Very low | These files aren't written during normal operation, so they're identical at minute 1 and minute 50. ext4's journal handles the metadata on first boot. |
| HA recorder DB (`home-assistant_v2.db`) | 🔴 Real | SQLite, written on every state change |
| Z2M `database.db` | 🔴 Real | Written on every Zigbee event |
| Node-RED context | 🟠 Moderate | Persisted periodically |
| Mosquitto persistence | 🟠 Moderate | Retained messages flushed on a timer |

A database can have its index captured at minute five and the matching data at minute
forty — pieces that never existed together. Corruption isn't certain; it depends on what
was mid-write. But it's real, and HA's recorder database is the usual casualty.

> 🔴 **One hard rule, quiesce or not:** never run `apt upgrade` or
> `docker compose pull` while imaging. Those *do* rewrite system files, and that's the one
> way to capture an unbootable OS.

**The trade-off:** about an hour with no automations — no presence detection, no outlet
control, no Zigbee. Best scheduled for a quiet evening. Skip this step and the image is
still fine for getting a system back quickly; it's the database contents that become a
dice roll.

🍓 **THE PI — SSH session** — stop the writers:
```bash
cd /opt/homeassistant && docker compose down
sudo systemctl stop zigbee2mqtt nodered mosquitto
sudo sync
```

`sync` flushes anything still sitting in RAM out to disk, so the image catches a settled
state.

> 🔴 **`docker compose down` removes the container, it doesn't just stop it.** The image
> you're about to make therefore contains **no Home Assistant container**. Your live system
> is fine — Step 7 recreates it — but any system restored from this image will boot without
> HA, and `restart: unless-stopped` can't help because there is nothing left to restart.
> Part 2 Scenario 2 (Full disaster) has the one-line fix. The other services are systemd
> units that were merely stopped, so they start normally on boot.

> 💡 **Leave NUT running.** `nut-server` and `nut-monitor` write almost nothing, and you
> want UPS protection active during an hour-long disk read. Losing mains power mid-`dd`
> with monitoring stopped would be an unhappy combination.

🍓 **THE PI — SSH session** — return to Windows:
```bash
exit
```

### Step 5 — Record what this image is

Writes a small file that becomes **part of the image**. Any system later restored from it
can then say exactly which backup it came from — something the filesystem otherwise can't
tell you.

🍓 **THE PI — SSH session** — paste as one block:
```bash
sudo tee /etc/pi-image-info > /dev/null <<EOF
Image captured : $(date -Is)
Host           : $(hostname)
Source disk    : $(lsblk -b -d -no NAME,SIZE /dev/sda)
Label          : periodic
Quiesced       : yes
EOF
sudo sync
cat /etc/pi-image-info
```

Edit `Label` to match the filename you'll use, and set `Quiesced` to `no` if you skipped
Step 4.

> ⚠️ **Must run at the Pi prompt**, in an SSH session — not as `ssh pi "..."` from Windows.
> The `$(...)` parts need to be evaluated by the Pi's shell. Sent from PowerShell they'd be
> mangled before they ever arrive.

> 💡 **Why this is worth 20 seconds.** After a restore, `cat /etc/pi-image-info` tells you
> the capture date, the source drive, and — critically — whether services were quiesced.
> That last field determines whether you need to recreate the Home Assistant container
> (Part 2 Scenario 2, Step 5). Without it you're inferring capture time from log
> timestamps.

🍓 **THE PI — SSH session** — return to Windows:
```bash
exit
```

### Step 6 — Stream the image to Windows

> 🔴 **This step MUST run in Command Prompt, not PowerShell.**
>
> PowerShell's `>` is not a byte-for-byte copy — it is `Out-File` in disguise, which
> decodes the incoming data as *text* and re-encodes it on the way out. On a gzip stream
> that is destruction: it adds a byte-order mark, pads every byte with a null (roughly
> doubling the file), and irreversibly substitutes any byte that isn't valid in the target
> encoding. The result **cannot be repaired**.
>
> This applies to **every** version of PowerShell. PowerShell 7 defaults to UTF-8 rather
> than UTF-16, which mangles the bytes differently but still mangles them.
>
> `cmd.exe`'s `>` is a genuine raw redirect. Use it.

> ⚠️ **Unlock Bitwarden before you start.** The SSH key now lives in the Bitwarden vault
> (see `PI-HTA_SSH-key-management_cheatsheet.md`), so the desktop app must be running and
> unlocked or this command gets a password prompt instead of connecting. Once the stream
> is running the vault may lock — the key is only needed at the moment of authentication,
> not for the hour that follows.
>
> 🟢 **The Bitwarden authorization popup does *not* corrupt the image.** It is a separate
> GUI window, and the whole authentication finishes before `dd` sends its first byte — so
> nothing it displays can land in the stream. This is the opposite of the Pi's `sudo`
> password prompt, whose bytes *would* travel back through the same pipe and end up inside
> the file, which is why Step 2 exists. Click **Authorize** and let it run.

💻 **WINDOWS — PowerShell** — create the folder if it doesn't exist yet:
```powershell
mkdir C:\Users\herwi\too_big_for_oneDrive\pi-backup
```

⌨️ **WINDOWS — Command Prompt** — Windows key → type `cmd` → Enter. Confirm the prompt
reads `C:\Users\herwi>` with **no** `PS` in front, then:
```
ssh pi-eth "sudo dd if=/dev/sda bs=4M status=none | gzip" > "C:\Users\herwi\too_big_for_oneDrive\pi-backup\YYYYMMDD-pi-hta-LABEL.img.gz"
```

- Replace `YYYYMMDD` with today's date and `LABEL` with what this image represents
  (e.g. `pre-docker`, `post-nut`, or `periodic` for routine housekeeping with no specific
  change to point at).
- Expected output file size: ~5–6 GB.
- On the home 1 LAN, `ssh pi-eth` (Ethernet) is fastest. `ssh pi-lan1` or `ssh pi` also
  work.

> 📋 **Naming convention:** all images live in the single folder `C:\Users\herwi\too_big_for_oneDrive\pi-backup`,
> with the date **inside the filename**: `YYYYMMDD-pi-hta-LABEL.img.gz`. Date first means
> they sort chronologically, so the newest is always at the bottom of the list. The label
> after it is the only thing telling you *what* the image represents — don't skip it.
>
> Example: `C:\Users\herwi\too_big_for_oneDrive\pi-backup\20260727-pi-hta-periodic.img.gz`

### Check for read errors — before you do anything else

`status=none` silences the progress summary but **not** error messages. If `dd` hit an
unreadable sector, the error travelled back over SSH and printed in this window.

⌨️ **WINDOWS — Command Prompt** — scroll back to the line where you typed the `ssh`
command. Between it and the prompt that returned afterwards there should be **nothing at
all**.

A pass looks like this — command, then straight back to the prompt:
```
C:\Users\herwi>ssh pi-eth "sudo dd if=/dev/sda bs=4M status=none | gzip" > "C:\Users\herwi\too_big_for_oneDrive\pi-backup\20260727-pi-hta-periodic.img.gz"

C:\Users\herwi>
```

Any text in that gap is a real problem, e.g.:
```
dd: error reading '/dev/sda': Input/output error
```

> 🔴 **If you see errors, stop here.** Don't verify it, don't write it to an SSD. The
> image is built from sectors that couldn't be read, and no later check will fix that.
> Investigate the drive first.
>
> **Check before closing the window** — once it's closed the evidence is gone. And note
> that this can't wait for the verification step: a few unreadable sectors produce an
> archive that passes every checksum test while containing garbage where your data should
> be. gzip has no way of knowing what those bytes were supposed to be.

### Step 7 — Restart the services *(only if you did Step 4 — Quiesce)*

💻 **WINDOWS — PowerShell** — log back in:
```powershell
ssh pi
```

🍓 **THE PI — SSH session** — start everything again, in this order:
```bash
sudo systemctl start mosquitto zigbee2mqtt nodered
cd /opt/homeassistant && docker compose up -d
```

Mosquitto goes first because Z2M and HA both depend on the broker being there.

🍓 **THE PI — SSH session** — confirm everything came back:
```bash
pi_healthcheck.sh
```

> ⚠️ **Don't skip this check.** An hour-long backup that leaves your automations switched
> off is worse than no backup at all. Verify before walking away.

### Step 8 — Verify size when done

💻 **WINDOWS — PowerShell**
```powershell
Get-Item "C:\Users\herwi\too_big_for_oneDrive\pi-backup\YYYYMMDD-pi-hta-LABEL.img.gz" | Select-Object Length, LastWriteTime
```

Example of a good result:
```
    Length LastWriteTime
    ------ -------------
5440470228 27/07/2026 19:40:36
```

- **`Length`** is the exact size in **bytes** — roughly 5,000,000,000 to 6,000,000,000 for
  this system. A number near zero means the transfer failed; redo Step 6 (Stream the
  image).
- **`LastWriteTime`** tells you whether writing has actually stopped. If it keeps changing
  when you re-run the command, the transfer is still going and any size reading is
  provisional.

> 📋 **Don't compare against File Explorer's figure.** Explorer shows decimal GB
> (5,440,470,228 bytes → "5.3 GB" in its own rounding), while PowerShell's `/1GB` divides
> by 1024³ and would show `5.07`. Same file, different units — which is why this step
> reports raw bytes instead. Level 2 needs the exact figure anyway.

---

## C. Verifying a backup

A backup you haven't verified is a hope, not a safety net. There are four levels of
certainty, and only the last one is proof.

| Level | Question it answers | Effort | WSL needed? | When |
|---|---|---|---|---|
| 1 | Did the file arrive undamaged? | 5 min | No | **Every backup** |
| 2 | Did `dd` read the whole disk? | 30–60 min, unattended | No | **Every backup** |
| 3 | Is the disk structure sane? | 10 min | Yes | Skip — Level 4 covers it |
| 4 | Does it actually boot? | An evening | No | Once, then after major changes |

Levels 1–3 verify **the file**. Only Level 4 verifies **the system**.

> 💡 **Nothing essential here needs WSL.** Levels 1, 2 and 4 all run with tools you
> already have. Level 3 is the only WSL item, and Level 4 makes it redundant.

### Level 1 — Did the file arrive undamaged?

Catches truncated or corrupted transfers. A `.gz` file carries an internal checksum, so
this is a genuine integrity test, not a guess.

**Right-click the `.img.gz` file → *7-Zip* → *Test archive*.** Wait for it to finish.
`There are no errors` is what you want.

> On Windows 11 the 7-Zip entry hides behind **Show more options** — or hold **Shift**
> while right-clicking. If it's missing entirely, open **7-Zip File Manager** from the
> Start menu, select the file, and click **Test** in the toolbar.

Anything other than a clean pass means the file is damaged — redo the backup.

> 📋 **Ignore the `Size:` figure 7-Zip reports.** It shows two numbers when done — e.g.
> `Packed size: 5440470228` and `Size: 951246848`. The packed size is real and matches the
> file on disk. The other is nonsense: the `.gz` format records the original size in a
> 4-byte field that only counts to 4 GiB, so a 232.9 GB image wraps around 58 times and
> what's left is the remainder. **`There are no errors` is the result that matters** — it
> means every checksum in the file verified.

**If you see `Is not archive`:** the file was almost certainly written from PowerShell
instead of Command Prompt (see Step 6, Stream the image). Confirm by checking the first
bytes:

💻 **WINDOWS — PowerShell** (edit the path first):
```powershell
$p = "C:\Users\herwi\too_big_for_oneDrive\pi-backup\YYYYMMDD-pi-hta-LABEL.img.gz"
$fs = [System.IO.File]::OpenRead($p); $b = New-Object byte[] 8
$fs.Read($b,0,8) | Out-Null; $fs.Dispose()
($b | ForEach-Object { $_.ToString("X2") }) -join ' '
"Size: {0:N0} bytes" -f (Get-Item $p).Length
```

| First bytes | Meaning |
|---|---|
| `1F 8B 08 …` | Valid gzip header — the damage is elsewhere in the file |
| `FF FE 1F 00 …` | **PowerShell text corruption.** File is unrecoverable — delete and redo from Command Prompt. Size will be roughly double the real one. |
| All zeros, or size near 0 | The transfer never really started |

### Level 2 — Did `dd` read the whole disk?

Level 1 can pass on a file that is internally perfect but **stops halfway**, if `dd`
aborted partway through. This catches that.

*(Read errors were already checked at the end of Step 6, Stream the image.)*

`dd` copied the Pi's **entire disk**, so the image — once decompressed — must contain
exactly as many bytes as that disk holds. Fewer means `dd` stopped early.

So you need two numbers, from two different machines, and they must match:

| Number | Where it comes from | What it is |
|---|---|---|
| `Decompressed bytes: …` | 💻 Your PC | How much data is actually in the image |
| The `lsblk` output | 🍓 The Pi | How much data *should* be there |

Windows can produce the first on its own — PowerShell has gzip support built in, so no WSL
and nothing to install.

💻 **WINDOWS — PowerShell** — paste the whole block in one go, after editing the first
line:
```powershell
$path = "C:\Users\herwi\too_big_for_oneDrive\pi-backup\YYYYMMDD-pi-hta-LABEL.img.gz"
$fs = [System.IO.File]::OpenRead($path)
$gz = New-Object System.IO.Compression.GZipStream($fs, [System.IO.Compression.CompressionMode]::Decompress)
$buf = New-Object byte[] 4194304
$total = [long]0
try {
    while (($n = $gz.Read($buf, 0, $buf.Length)) -gt 0) { $total += $n }
    "OK - checksum valid"
    "Decompressed bytes: $total"
} catch {
    "FAILED - $($_.Exception.Message)"
} finally {
    $gz.Dispose(); $fs.Dispose()
}
```

This reads the whole file and discards it as it goes — **nothing is written to disk**, so
it needs no free space. Expect a long silence: 30–60 minutes for a 250 GB stream, with no
output until it finishes.

🍓 **THE PI** — `ssh pi` as usual, then ask the Pi how big its own disk is:
```bash
lsblk -b -d -o NAME,SIZE /dev/sda
```

Output looks like:
```
NAME          SIZE
sda   250059350016
```

> `lsblk` lists the disks attached. `-b` gives the size in **bytes** rather than rounded
> GB — you need the exact figure, because a truncated image could still show "232.9G".
> `-d` means disks only, not the partitions inside them. `-o NAME,SIZE` picks the two
> columns to show.

> 🔴 **Run Level 2 before swapping in a clone.** This number must come from the
> **original** SSD, the one the image was made from. Once the Pi boots from a larger
> clone, `/dev/sda` *is* that larger drive and reports its size instead — comparing the
> image against it would fail for a reason that has nothing to do with the backup.
>
> The number itself never changes otherwise: it's the physical capacity of the SSD, the
> same today as next year. There's no need to capture it in advance — just take it while
> the original drive is still in the Pi.

| Result | Meaning |
|---|---|
| `OK - checksum valid` | Level 1 confirmed a second time |
| `Decompressed bytes:` **matches** the `lsblk` number exactly | ✅ Level 2 passed |
| `Decompressed bytes:` is smaller | `dd` stopped early — redo the backup |
| `FAILED - …` | The file is damaged — redo the backup |

> ⚠️ Don't try to read the decompressed size from 7-Zip's file listing. The `.gz` format
> stores that size in a 32-bit field, so anything over 4 GB is reported as a wrong,
> wrapped-around number. Your image is ~250 GB decompressed, so the listed figure is
> meaningless. The count above is the reliable one.

### Level 3 — Is the disk structure sane? *(skip this)*

Included for completeness only. It's the one check that genuinely needs WSL, and Level 4
proves everything it would have told you. **Go straight to Level 4.**

<details>
<summary>WSL method, if you happen to have it</summary>

🐧 **WINDOWS — WSL**
```bash
gunzip -c /mnt/d/herwig/pi-backup/YYYYMMDD-pi-hta-LABEL.img.gz | head -c 32M > /tmp/head.img
fdisk -l /tmp/head.img
```

Expect **two** partitions: a small FAT32 boot partition and a large Linux one. `gunzip`
may print a broken-pipe complaint — harmless, it's being cut off deliberately.

</details>

### Level 4 — Does it actually boot? *(the only real proof)*

Write the image to a **spare** SSD and boot the Pi from it. Your working system stays
untouched on the original drive the whole time, so there is nothing at risk: if the clone
fails to boot, put the original back and you've lost an evening, nothing more.

**Disk size rule:** the spare may be the **same size or larger**. Never smaller — not
even if the *used* space would fit. `dd` writes byte-for-byte, and the partition table
refers to sector positions that must physically exist.

**Procedure:**

The Pi keeps running normally through steps 1–3 — the spare SSD goes into your Windows
PC, not the Pi. Only power the Pi down when you're ready to swap.

1. 🔧 **PHYSICAL** — connect the spare SSD to your **Windows PC**.
2. 💻 **WINDOWS** — write the image to it with Raspberry Pi Imager (Scenario 2,
   Option A). ~1–2 hours. Your automations stay up throughout.
3. 🔧 **PHYSICAL** — safely eject the spare SSD from Windows and disconnect it.
4. 🔧 **PHYSICAL** — **now** power the Pi down. Remove the original SSD, label it
   `ORIGINAL`, and set it aside safely.
5. 🔧 **PHYSICAL** — connect the clone to the Pi — **and only that one**. Power on, wait
   ~60 seconds.
6. 💻 **WINDOWS — PowerShell** — `ssh pi`
   ⚠️ Refused? If the image predates 13 Oct 2026 its `authorized_keys` still lists the
   retired key — get in via Termius or the Pi password and re-add the Bitwarden public key.
   See Part 2 Scenario 2 (Full disaster), Step 3. **Not** a failed boot test.
7. 🍓 **THE PI** — `cat /etc/pi-image-info` — confirms which image booted, and whether it
   was quiesced.
8. 🍓 **THE PI** — recreate the Home Assistant container, then wait ~60 seconds:
   ```bash
   cd /opt/homeassistant && docker compose up -d
   ```
   Expected if you quiesced — see Part 2 Scenario 2 (Full disaster), Step 5.
9. 🍓 **THE PI** — `pi_healthcheck.sh`
10. 🍓 **THE PI** — confirm every service is actually up:
   ```bash
   sudo systemctl is-active mosquitto zigbee2mqtt nodered nut-server nut-monitor && docker ps
   ```
   Expect `active` five times, then a Docker listing showing the `homeassistant`
   container running.

> 💡 **Why the power-down comes at step 4 and not step 1.** Writing the image involves only
> your Windows PC. Powering the Pi down first would take your system offline for the whole
> 1–2 hour write for no reason — and if the write failed, you'd have pulled the Pi's drive
> for nothing. This way your downtime is just the swap and the boot.

> 🔴 **Only one SSD connected to the Pi at a time.** With two attached, `/dev/sda` may not
> be the drive you expect — and that ambiguity is exactly what the `dd` sudoers rule
> assumes away.

**If the spare is larger:** follow Steps 6 and 7 of Part 2 Scenario 2 (Full disaster),
Steps 8 and 9, to expand the filesystem. Until you do, the Pi boots reporting the original 232.9 GB — normal,
not a fault.

### 💡 What you end up with: a bootable spare

This is the part worth planning around. After a successful Level 4 test you don't just
have a *verified* backup — you have a **bootable spare SSD sitting on a shelf**.

If the primary drive dies, recovery becomes: power off → swap the drive → power on.
Minutes, instead of an hour of decompressing and writing while hoping the image is good.

A tested spare drive is worth far more than an untested file. If you're buying an SSD for
the test anyway, that's the real return on it. Re-clone it after any major change to the
system, and keep the `.img.gz` as the second line of defence.

---

# PART 2 — RESTORING FROM BACKUP

## Scenario 1 — Something is broken, the OS still runs

Covers everything from one mangled config file to a service that won't start. The
procedure is the same either way — the only question is whether you already know what
broke.

### Step 1 — Work out what's broken *(skip if you already know)*

🍓 **THE PI — SSH session**
```bash
pi_healthcheck.sh
```

Compare against your normal result — **57 PASS / 0 FAIL / 1 WARN / 0 SKIP** since
20 Oct 2026 (the one WARN is the journal error-count line). Whatever moved tells you
which service and which config file to look at in the map below.

### Step 2 — Copy the snapshot back from OneDrive to the Pi

💻 **WINDOWS — PowerShell**
```powershell
scp -r "C:\Users\herwi\OneDrive\Documents\myLab\Arduino\spinning_globe\Raspberry_Pi_5\pi_snapshot" pi:~/pi_snapshot_restore
```

> Spaces in the *source* path are fine — the `scp` limitation only affects the
> *destination*. Here the destination is the Pi, which has no spaces.
>
> Swap `pi_snapshot` for `nut_snapshot`, `ha_snapshot`, or `nr_snapshot` depending on what
> you're recovering — e.g. `/etc/nut` lives in `nut_snapshot`.

### Step 3 — Put the file back into place

💻 **WINDOWS — PowerShell** — log in:
```powershell
ssh pi
```

🍓 **THE PI — SSH session** — example, restoring the Mosquitto config:
```bash
sudo cp ~/pi_snapshot_restore/mosquitto/local.conf /etc/mosquitto/conf.d/
sudo systemctl restart mosquitto
```

Same pattern for anything else — adjust the source and destination using the map below.

### Restore map — snapshot path → destination → restart

🍓 **Everything in this table runs on THE PI, in an SSH session.**

| Snapshot path | Restore to (on Pi) | Restart command |
|---|---|---|
| `pi_snapshot/mosquitto/mosquitto.conf` | `/etc/mosquitto/mosquitto.conf` | `sudo systemctl restart mosquitto` |
| `pi_snapshot/mosquitto/*.conf` | `/etc/mosquitto/conf.d/` | `sudo systemctl restart mosquitto` |
| `pi_snapshot/zigbee2mqtt/configuration.yaml` | `/opt/zigbee2mqtt/data/configuration.yaml` | `sudo systemctl restart zigbee2mqtt` |
| `pi_snapshot/zigbee2mqtt/coordinator_backup.json` | `/opt/zigbee2mqtt/data/coordinator_backup.json` | `sudo systemctl restart zigbee2mqtt` |
| `pi_snapshot/zigbee2mqtt/database.db` | `/opt/zigbee2mqtt/data/database.db` | `sudo systemctl restart zigbee2mqtt` |
| `pi_snapshot/homeassistant/docker-compose.yml` | `/opt/homeassistant/docker-compose.yml` | `cd /opt/homeassistant && docker compose restart` |
| `pi_snapshot/wifi-watchdog/wifi-watchdog-auto.sh` | `/usr/local/sbin/` then `sudo chmod 755 /usr/local/sbin/wifi-watchdog-auto.sh` | — (run by the timer) |
| `pi_snapshot/wifi-watchdog/wifi-watchdog.service` + `.timer` | `/etc/systemd/system/` | `sudo systemctl daemon-reload && sudo systemctl enable --now wifi-watchdog.timer` |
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

> ⚠️ NUT password files (`upsd.users`, `upsmon.conf`) are **redacted** in the snapshot —
> passwords must be re-entered from Bitwarden. The same password goes in both files;
> see NUT cheatsheet §6.

> 🔴 `coordinator_backup.json` contains the **Zigbee network key**. Without it, every
> paired device must be re-paired from scratch. This is the single most valuable file in
> your snapshots.

> 📋 **WiFi watchdog:** copy-paste version of the two watchdog rows in
> `PI-HTA_wifi-watchdog_cheatsheet.md` §5.2. `wifi-watchdog/status.txt` in the snapshot
> also records whether both WiFi profiles stored their password at capture time.

### Step 4 — If a plain restart isn't enough

Some failures need a fuller reset than the restart commands in the map.

🍓 **THE PI** — Home Assistant / Docker won't come back:
```bash
cd /opt/homeassistant && docker compose down && docker compose up -d
```

`down` removes the container entirely and `up -d` builds a fresh one. Your config,
`.storage`, and database live outside the container and are untouched.

🍓 **THE PI** — NUT/UPS still broken after restoring `/etc/nut/*.conf`:
```bash
sudo systemctl restart nut-server nut-monitor
```

### Step 5 — Confirm the fix

🍓 **THE PI**
```bash
pi_healthcheck.sh
```

Back to your normal counts means done.

---

## Scenario 2 — Full disaster (dead SSD or total corruption)

**What you need:**
- An SSD, **same size or larger** than the original (Philips 250GB USB-C portable SSD)
- The `.img.gz` file on your Windows PC
- **Raspberry Pi Imager** (you likely already have it) or **balenaEtcher**

> 🔴 **The SSD goes into your WINDOWS PC, not the Pi.** The Pi isn't involved until after
> the image is written.

> ⚠️ **Verify the image first** — Levels 1 and 2 in Part 1 §C (Verifying a backup). Writing takes 1–2 hours.
> There is no sense spending that on a file that was never valid.

### Option A — Raspberry Pi Imager *(recommended)*

Writes the `.gz` file **directly**, decompressing as it goes. No WSL, no command line, and
no need to unpack a ~250 GB `.img` file first.

1. 🔧 **PHYSICAL** — connect the spare SSD to your Windows PC.
2. 💻 Open **Raspberry Pi Imager**.
3. **Choose OS** → scroll to the bottom → **Use custom** → select your `.img.gz` file.
4. **Choose Storage** → select the spare SSD. **Check the size** shown matches the drive
   you intend to write.
5. **Write.** Imager will **not** ask about OS customisation settings for a custom image —
   it only offers those for standard Raspberry Pi OS builds it recognises. Your image is
   an opaque blob written byte-for-byte, which is exactly what you want. If some future
   version *does* ask, answer **No**: the image already contains your configuration.
   *(Confirmed on Imager 2.0.10.)*
6. Let it run its verify pass afterwards. That's a free extra check the manual method
   doesn't give you.

Expect 1–2 hours.

> 🔴 This erases the selected drive completely. Confirm the capacity shown matches the
> spare SSD before clicking Write.

### Option B — balenaEtcher

Same capability, also reads `.gz` directly and verifies afterwards. Useful if your C:
drive is short of space — Etcher offers a **portable** build that runs from `D:` without
installing.

Select image → select drive → Flash.

### Option C — `dd` in WSL *(only if you already use WSL)*

No advantage over Options A and B, and more ways to go wrong. Included for completeness.

<details>
<summary>WSL method</summary>

💻 **WINDOWS — PowerShell** — start WSL:
```powershell
wsl
```

🐧 **WINDOWS — WSL** — find the SSD's device name:
```bash
lsblk
```

Identify it by **size** and by having no mount points under `/` or `/mnt/c`. Note the
name, e.g. `sdb`.

🐧 **WINDOWS — WSL** — write it (replace `/dev/sdX`):
```bash
gunzip -c /mnt/d/herwig/pi-backup/YYYYMMDD-pi-hta-LABEL.img.gz | sudo dd of=/dev/sdX bs=4M status=progress
sync
```

> 🔴 The WSL prompt looks like the Pi's. Check the machine name before running this — if
> it says `PI-HTA`, you are on the Pi and about to erase its own disk. Type `exit`.
>
> `dd` overwrites whatever disk you point it at, immediately, with no confirmation and no
> undo.

🐧 **WINDOWS — WSL** — return to PowerShell:
```bash
exit
```

</details>

> 📋 **Don't decompress to `.img` first.** The old Win32DiskImager route required
> unpacking the archive into a full-size `.img` — roughly **250 GB**, since the image is a
> byte-for-byte copy of the entire SSD, empty space included. Options A and B avoid that
> entirely.

### After writing

**Step 1** — 🔧 **PHYSICAL** — safely eject the SSD from Windows, then disconnect it.

**Step 2** — 🔧 **PHYSICAL** — connect it to the Pi — **and only that one SSD**. Power on,
wait ~60 seconds.

> 🔴 **Only one SSD connected to the Pi at a time.** With two attached, `/dev/sda` may not
> be the drive you expect.

**Step 3** — 💻 **WINDOWS — PowerShell** — log in via Tailscale:
```powershell
ssh pi
```

> 🔴 **If the image predates 13 Oct 2026, `ssh pi` will be refused — and the image is
> fine.** The Pi's `~/.ssh/authorized_keys` travels *inside* the image, so restoring an
> older one rolls that file back to the state it had at capture time. Images taken before
> the Bitwarden switch list the **retired `herwig@MSI` key**, not the Bitwarden one, so this
> PC is no longer on the guest list.
>
> **Get in by one of the other two routes** — both are in every image from May 2026 onward:
> Termius on the phone, or the `herwig` Linux password. Then re-authorize this PC:
>
> 🍓 **THE PI** — paste the **Public key** field from the Bitwarden item between the quotes:
> ```bash
> echo 'PASTE-PUBLIC-KEY-HERE' >> ~/.ssh/authorized_keys
> ```
>
> Check it landed as one line, then `exit` and retry `ssh pi` from Windows:
> ```bash
> cut -c1-50 ~/.ssh/authorized_keys
> ```
>
> 💡 **This disappears once you take a fresh image.** Any image captured after 13 Oct 2026
> already contains the Bitwarden key, and `ssh pi` works immediately on restore. Until then,
> treat every stored `.img.gz` as carrying the old allow-list.

**Step 4** — 🍓 **THE PI** — check which image this system came from:
```bash
cat /etc/pi-image-info
```

Shows the capture date, source drive, label, and whether services were quiesced. If
`Quiesced : yes`, the next step is required. If the file doesn't exist, the image predates
this practice — run the next step anyway; it's harmless if the container is already there.

**Step 5** — 🍓 **THE PI** — recreate the Home Assistant container:
```bash
cd /opt/homeassistant && docker compose up -d
```

> 📋 **Expected, not a fault.** If the image was made with the quiesce step (Part 1 §B,
> Step 4), the container was removed at capture time and isn't in the image. This rebuilds
> it from `docker-compose.yml`; your config, `.storage`, `custom_components` and database
> are bind-mounted from disk and were never inside the container. Wait ~60 seconds before
> the next step.

**Step 6** — 🍓 **THE PI** — run the healthcheck:
```bash
pi_healthcheck.sh
```

**Step 7** — 🍓 **THE PI** — verify all services:
```bash
sudo systemctl is-active mosquitto zigbee2mqtt nodered nut-server nut-monitor && docker ps
```

### If the new SSD is larger than the original

The image carries the original partition table, so the Pi boots reporting the **old**
size and the extra space sits unused. That's expected, not a fault.

**Step 8** — 🍓 **THE PI** — check the partition table type rather than assuming:
```bash
sudo fdisk -l /dev/sda | grep -i "disklabel type"
```

- Says `dos` → nothing to do; go straight to Step 9.
- Says `gpt` → GPT keeps a backup header at the very end of the disk, which is now in the
  wrong place. Fix it first:
  ```bash
  sudo sgdisk -e /dev/sda
  ```

**Step 9** — 🍓 **THE PI** — reclaim the extra space:
```bash
sudo raspi-config --expand-rootfs
sudo reboot
```

---

# PART 3 — THE BOOT TEST DAY PLAN

The conclusive proof that a backup works. Everything else verifies the *file*; this
verifies the *system*.

**Total time:** ~4–5 hours, mostly unattended waiting.
**Risk to your live system:** none. The original SSD is only ever *read from*, and it
goes back in the Pi if anything fails.

## Before you start — three decisions

**1. Label the drives physically.** Tape, marker, anything. `ORIGINAL` and
`CLONE-YYYYMMDD`. Two identical 250 GB SSDs on a desk become indistinguishable within
minutes.

**2. Decide now which drive you'll run afterwards.** The moment the clone boots, it starts
diverging — HA writes states, Z2M logs events — and the other drive goes stale. Pick one:

| Choice | Result | Extra work |
|---|---|---|
| Boot clone → verify → shut down → **put ORIGINAL back** | Clone becomes a frozen shelf spare | None |
| Boot clone → **keep running it** | Original becomes the shelf spare | Must expand the filesystem if the clone is larger |

Decide before you start, not at 11pm with the case open.

**3. Block out a quiet evening.** Step 4 (Quiesce) of the imaging procedure takes your automations
offline for about an hour — no presence detection, no outlet control, no Zigbee.

> 🔴 **Only one of the two drives powered on at a time, ever.** The clone is an identical
> twin: same hostname, same SSH host keys, same Tailscale node identity. That's convenient
> (no host-key warnings — `known_hosts` on Windows still matches) but two machines claiming
> the same Tailscale identity is a mess you don't need.
>
> What the clone does **not** necessarily share is the *guest list*: `authorized_keys` is
> whatever it was when the image was captured. See item 11 below.

## The run sheet

Tick these off as you go.

- [ ] **1. Config snapshots** — Part 1 §A (Config snapshot). Fast, and an independent safety net that
      doesn't depend on any of what follows.
- [ ] **2. Zero-fill** — Part 1 §B (Full SSD image), Step 1 (Zero-fill). ~20 min. Skip if you zero-filled recently and
      haven't written much since.
- [ ] **3. Quiesce the services** — Part 1 §B (Full SSD image), Step 4 (Quiesce). **Do this one for a boot test.**
      Without it, a torn HA database gives you a clone that boots but misbehaves — and
      you'll waste an evening working out whether the image or the restore was at fault.
- [ ] **4. Record what this image is** — Part 1 §B (Full SSD image), Step 5 (Record what
      this image is). 20 seconds, and it's the only way a restored system can tell you
      where it came from.
- [ ] **5. Image to Windows** — Part 1 §B (Full SSD image), Step 6 (Stream the image). ⌨️ **Command Prompt, not PowerShell.**
      ~1 hour, silent.
- [ ] **6. Restart services + healthcheck** — Part 1 §B (Full SSD image), Step 7 (Restart services). Your live system is back
      online from here; everything below happens on Windows.
- [ ] **7. Verify the file** — Part 1 §C (Verifying a backup), Levels 1 and 2. **Do this before writing
      anything.** No point spending two more hours writing a file that was never valid.
- [ ] **8. Write the image to the spare SSD** — Part 2 Scenario 2, Option A (Raspberry Pi
      Imager). Spare connected to the **Windows PC**, not the Pi — so the Pi keeps running
      normally and your automations stay up. ~1–2 hours: decompressing 250 GB and writing
      it is not quick.
- [ ] **9. Power down the Pi. Swap ORIGINAL out, CLONE in.** Original goes somewhere safe.
- [ ] **10. Power up.** Wait ~60 seconds.
- [ ] **11. `ssh pi` → `cd /opt/homeassistant && docker compose up -d` → wait 60 s →
      `pi_healthcheck.sh`** — the moment of truth. The HA container step is expected if you
      quiesced at item 3. If `ssh pi` is refused and the image predates 13 Oct 2026, that's
      the old `authorized_keys` travelling in the image, not a failure — see *If it fails*.
- [ ] **12. If the clone is larger** — expand the filesystem: Part 2 Scenario 2 (Full
      disaster), Steps 8 and 9.
- [ ] **13. Put the drive you chose in step 2 back in service.**

## What "pass" looks like

| Check | Expected |
|---|---|
| Pi boots, `ssh pi` connects | Within ~60 s — unless the image predates 13 Oct 2026, in which case expect `Permission denied (publickey)` and see the fail table below |
| `pi_healthcheck.sh` | Same PASS/FAIL/WARN counts as your original system |
| HA reachable, entities present | `switch.niko_power_outlet_1` responds |
| Z2M devices paired | No re-pairing needed — the network key travels in the image |
| Tailscale reconnects | Same node, no re-authentication |

> 💡 The Zigbee dongle is physical and stays with the Pi, so `coordinator_backup.json` and
> the network key come across in the image. Devices should not need re-pairing. If they
> do, something went wrong — stop and investigate rather than re-pairing everything.

## If it fails

No harm done. Power off, put `ORIGINAL` back, power up. You've lost an evening and learned
something important — which is exactly what the test is for, and far better than learning
it on the day the primary drive dies.

Note *how* it failed before you wipe anything:

| Symptom | Likely cause |
|---|---|
| No boot at all, no SSH | Image truncated, or written to the wrong device |
| Boots, but `ssh pi` says `Permission denied (publickey)` | **Expected** on any image captured before 13 Oct 2026 — its `authorized_keys` lists the retired key. Get in via Termius or the Pi password and re-add the Bitwarden public key: Part 2 Scenario 2 (Full disaster), Step 3 |
| Boots, but HA container missing (`Home Assistant container not found`) | **Expected** if you quiesced. Run `cd /opt/homeassistant && docker compose up -d` |
| Boots, but HA/Z2M misbehave | Torn database — you skipped the quiesce step |
| Boots, but disk is the old size | Normal on a larger drive — just needs expanding |

## 💡 The payoff

After a pass you have a **bootable spare SSD on a shelf**. If the primary dies, recovery
is: power off → swap → power up. Minutes, not an hour of decompressing and writing while
hoping.

Re-clone after any major change. Keep the `.img.gz` as the second line of defence, and the
config snapshots as the third.

---

# PART 4 — REFERENCE

## Backup file inventory

| File/Location | Where it lives | Contents | Sensitivity |
|---|---|---|---|
| `~/pi_snapshot/`, `~/nut_snapshot/`, `~/ha_snapshot/`, `~/nr_snapshot/` | 🍓 Pi | Per-component config & service state | Medium — contains configs |
| `~/pi_snapshot/zigbee2mqtt/coordinator_backup.json` | 🍓 Pi | Zigbee network key | 🔴 High — keep secure |
| `...\Raspberry_Pi_5\pi_snapshot\` | 💻 Windows (OneDrive) | System baseline snapshot | Medium |
| `...\Raspberry_Pi_5\nut_snapshot\` | 💻 Windows (OneDrive) | NUT/UPS snapshot | Medium |
| `...\Raspberry_Pi_5\ha_snapshot\` | 💻 Windows (OneDrive) | Home Assistant snapshot | Medium |
| `...\Raspberry_Pi_5\nr_snapshot\` | 💻 Windows (OneDrive) | Node-RED snapshot | Medium |
| `C:\Users\herwi\too_big_for_oneDrive\pi-backup\*.img.gz` | 💻 Windows (local C: only) | Full SSD image | 🔴 High — contains all secrets |

Full OneDrive path:
`C:\Users\herwi\OneDrive\Documents\myLab\Arduino\spinning_globe\Raspberry_Pi_5\`

## SSH access reminder

💻 **All of these are typed on WINDOWS, in PowerShell.**

| Alias | When to use | Address |
|-------|-------------|---------|
| `ssh pi` | Always works (via Tailscale) | 100.66.121.78 |
| `ssh pi-eth` | When on same LAN as Pi (Ethernet — fastest for big transfers) | 192.168.0.119 |
| `ssh pi-lan1` | When on same LAN as Pi (homeNet1, Belgium) | 192.168.0.120 |
| `ssh pi-lan2` | When on same LAN as Pi (homeNet2, France) | 192.168.1.120 |


- **Private key:** not on this PC. It lives in the Bitwarden vault and is served by
  Bitwarden's SSH agent — the Bitwarden desktop app must be **running and unlocked**
  before any alias above will authenticate. See `PI-HTA_SSH-key-management_cheatsheet.md`.
- `scp` uses the same aliases: `scp myfile.txt pi:~/destination/`

> 💡 **Long transfers are unaffected by the vault locking.** The key is only needed at
> the moment the connection is authenticated. Once the hour-long `dd` stream in Part 1 §B
> Step 6 (Stream the image) is running, Bitwarden can lock, or even be closed, without
> interrupting it. Just make sure the vault is unlocked **before** you start — with
> Bitwarden shut, the Pi falls back to asking for the `herwig` Linux password instead.

## Quick reference — useful commands

🍓 **All of these run on THE PI.** Get there first with `ssh pi` from PowerShell.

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

# Back to Windows
exit
```
