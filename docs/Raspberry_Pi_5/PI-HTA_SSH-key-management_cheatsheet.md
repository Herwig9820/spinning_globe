# SSH Key Management — PI-HTA

<div style="color:#555555">Where the SSH private key lives, how the Bitwarden SSH agent works, daily behaviour, the three independent ways into the Pi, and what to do on a new PC. Companion to <code>SSH_tailScale-name-resolution_cheatsheet.md</code> (which covers aliases, Tailscale and name resolution).</div>

**Changed 13 Oct 2026.** The private key no longer exists as a file on Windows.

---

## 1. What changed, and why

| | Before (May–Oct 2026) | Now |
|--|----------------------|-----|
| Private key | File at `C:\Users\herwi\.ssh\id_ed25519` | Encrypted inside the Bitwarden vault |
| Protection on the key itself | None — the file was plain text | Encrypted by the vault |
| Readable by | Any process running as you | Nothing. Decrypted in memory only, on demand |
| New PC | Copy the key file over somehow | Install Bitwarden, log in, enable agent |
| Key itself | Generated May 2026, carried forward | **New key**, generated 13 Oct 2026. Old one retired |

**Why it was worth doing.** The old key sat unprotected on disk for five months, and the "what if this laptop dies" question had no clean answer — recovery meant SSH-ing in from the phone and re-keying by hand. Both are now solved in one move.

**What it is *not*.** It did not fix a lockout risk — the Termius key on the phone always covered that. It removed a chore and an exposed file.

<div style="color:#555555"><b>On that second row.</b> A private-key file can optionally be encrypted with a <b>passphrase</b>, so that a stolen copy is useless without it. The May 2026 key was created without one, so the file was readable by anything that could open it. That option is now moot rather than fixed: there is no file to protect, and the vault's own encryption does the same job one level up.</div>

---

## 2. How it works — the SSH agent

An **SSH agent** is a background process that holds keys and performs the signing operation on the client's behalf.

```
Without an agent:
  SSH client → reads private key file from disk → signs → sends proof

With the Bitwarden agent:
  SSH client → "please sign this challenge"
  Bitwarden  → decrypts key in memory → signs → returns signature
  SSH client → sends proof to the Pi
```

The private key never reaches disk, and the SSH client never sees it.

<div style="color:#555555">Windows has its own agent (<b>OpenSSH Authentication Agent</b>). Both it and Bitwarden want the same named pipe, so the Windows service was set to <b>Disabled</b> on 13 Oct 2026. If SSH ever stops finding keys, check that service first — a Windows update re-enabling it is the most likely culprit.</div>

---

## 3. The `.ssh` folder today

**Location:** `C:\Users\herwi\.ssh\`

| File | Status | Notes |
|------|--------|-------|
| `config` | ✅ Present | Host aliases. **The one file here worth backing up** — see §6 *Backup — what lives where* |
| `id_ed25519` | ❌ **Gone** | Deleted 13 Oct 2026. The key lives in Bitwarden now |
| `id_ed25519.pub` | ✅ Present | Public half of the **Bitwarden** key. See the note below — it matters more than it looks |
| `known_hosts` | ✅ Present | Pi's host fingerprints. Deliberately **not** backed up — §6 |

> **Why keep a `.pub` file when the key is in Bitwarden?** Not as a backup, and not as a "link" to the vault item — the agent offers every key in the vault to anything that asks, and has no idea what this folder contains. Delete the `.pub` and `ssh pi` still works.
>
> Its real job is to let SSH be **specific**. `config` says `IdentityFile …\id_ed25519`; SSH reads the matching `.pub` and asks the agent for *that exact key*. With one key in the vault the outcome is identical either way — but see §7 *Adding a second key*, where it becomes load-bearing.

> **Your `config` currently points at a file that is gone — deliberately.** Every `Host` block still reads `IdentityFile C:\Users\herwi\.ssh\id_ed25519`, and that private-key file was deleted on 13 Oct 2026. This is not a leftover to clean up: SSH finds `id_ed25519.pub` sitting beside the named path and uses that to ask the agent for the right key. **Leave the `IdentityFile` lines exactly as they are.**

---

## 4. Daily use — what to expect

| Situation | Behaviour |
|-----------|-----------|
| Bitwarden open and unlocked | Approval popup on first SSH of the session, then silent |
| Bitwarden locked | Prompts to unlock, then to authorize |
| Bitwarden closed or logged out | **No key-based SSH from this PC.** Falls back to the Pi password prompt |
| Phone (Termius) | Unaffected — own key, own vault, own PIN |

**Authorization setting:** Bitwarden desktop → **Settings** → *Ask for authorization when using SSH agent* → **Remember until vault is locked**. One popup per unlock rather than one per `ssh pi`.

### Verifying the agent

> **`ssh-add` does not add anything here.** The name is historical — with a traditional agent, `ssh-add <file>` loads a key file into it. Used with `-L` or `-l` the command only **asks the agent what it is holding**. It reads, never writes, and is safe to run at any time.

💻 **WINDOWS — PowerShell**

Show the **full public keys** the agent is currently serving:
```powershell
ssh-add -L
```

Show **fingerprints only** — short hashes, one line per key (lowercase `l`):
```powershell
ssh-add -l
```

Use `-l` to confirm the agent is serving the key you think it is: compare the `SHA256:…` string against the **Fingerprint** field of the SSH key item in Bitwarden. Use `-L` when you need the key text itself — to paste into a server's `authorized_keys`, for example.

| Response | Meaning |
|----------|---------|
| `ssh-ed25519 AAAAC3Nza…` | Working |
| `The agent has no identities` | Agent running, vault locked → unlock Bitwarden |
| `Error connecting to agent` | Bitwarden not running, or the Windows `ssh-agent` service got re-enabled |

---

## 5. Three independent ways into the Pi

Deliberately kept separate — they fail for unrelated reasons, so no single loss locks you out.

| Route | Unlocked by | Fails if |
|-------|-------------|----------|
| **Bitwarden agent** (PC) | Bitwarden master password | Vault locked, app closed, master password lost |
| **Termius** (Android) | Phone PIN | Phone lost, dead or wiped |
| **Pi password** | The `herwig` Linux password | Only reachable from the LAN or the tailnet |

> **Do not consolidate these.** Moving the Termius key into Bitwarden would put two of the three doors behind one lock. The phone keeping its own key in its own vault is the point.

> ⚠️ **Password authentication on the Pi is enabled**, and is kept that way on purpose. It was long assumed to be switched off; it never was — confirmed 13 Oct 2026, when a closed Bitwarden produced `herwig@100.66.121.78's password:` rather than a refusal. The password wanted there is the **`herwig` Linux password on the Pi** — not the Bitwarden master password, not the Windows one.

> **Free Bitwarden plan.** The SSH agent works on all tiers including Free. Two Premium-only features are absent and worth knowing: **emergency access** (no trusted contact can recover the vault) and **file attachments** (irrelevant here — the key is a native field, not an attachment).

---

## 6. Backup — what lives where

| Item | Backed up where | Reasoning |
|------|-----------------|-----------|
| Private key | Bitwarden vault (synced, E2E encrypted) | The vault *is* the backup. Nothing to copy anywhere |
| `id_ed25519.pub` | Nowhere — reconstructible | Copy the Public key field from the Bitwarden item any time |
| **`config`** | ✅ **`spinning_globe` repo → GitHub + OneDrive** | Hand-built, slow to retype, no secrets — only LAN/Tailscale addresses and usernames |
| `known_hosts` | ❌ Deliberately not backed up | See below |

**Why `config` goes in the repo.** It holds four `Host` blocks, the VNC `LocalForward` lines and the interface-pinning aliases — all hand-assembled over months, none of it secret. Losing it means retyping; restoring it is instant. Keep it in the repo alongside the firmware.

**Why `known_hosts` does not.** It is a *trust record*: "I personally verified this host is the real Pi." Restoring it blind from a repo imports a trust decision without re-verifying it, which defeats the file's only purpose — warning you when a host key changes unexpectedly. It also churns constantly (every new alias or address adds a line), and costs nothing to lose: connect once on a new PC, confirm the fingerprint, done.

> 💡 If you want the fingerprints recoverable, record the Pi's host-key fingerprint as a **line in a cheatsheet** — something to check *against*, not a file that silently grants trust.

---

## 7. Adding a second key later

Two limitations of the Bitwarden agent only bite once the vault holds more than one SSH key.

### No per-host key selection

On a signing request the agent tries each key in the vault until one succeeds. With several keys, a server may close the connection after too many rejected offers *before* the right key is reached.

**Mitigation:** keep an `IdentityFile` line pointing at the correct `.pub` on disk for each host — exactly what §3 describes. With one key it is redundant; the moment a GitHub or second-server key joins the vault, it is what keeps `ssh pi` working.

### No runtime key management

With a traditional agent you control its contents on the fly. None of that applies here:

| Command | Traditional agent | Bitwarden agent |
|---------|-------------------|-----------------|
| `ssh-add <keyfile>` | Loads that key file into the agent for this session | Nothing to load — there are no key files |
| `ssh-add -d <keyfile>` | Unloads one key | Not supported |
| `ssh-add -D` | Unloads everything | Not supported |
| `ssh-add -t 3600 <keyfile>` | Loads a key that expires after an hour | Not supported |

**The vault contents *are* the key list.** You add a key by creating a vault item and remove it by deleting that item — there is no per-session control. The equivalent of "expire my keys" is locking the vault.

---

## 8. New PC — recovery procedure

Replaces the old "copy the key file across" dance. **No Pi-side work at all** — the Pi's `authorized_keys` already trusts this key, and nothing about it changes when the PC does.

> **Nothing here is load-bearing.** The Pi remains reachable from the phone (Termius) and by password throughout — §5. If a step misbehaves, you are inconvenienced, not locked out.

**Step 1 — Bitwarden.** Install the **desktop** app, version 2025.1.2 or newer, and log in. The browser extension cannot act as an agent.

**Step 2 — stand down the Windows agent.**

💻 **WINDOWS — PowerShell (as Administrator)**
```powershell
Stop-Service ssh-agent
Set-Service -Name ssh-agent -StartupType Disabled
Get-Service ssh-agent | Select-Object Name, Status, StartType
```
Expect `Stopped` / `Disabled`. If `Stop-Service` reports it wasn't running, carry on.

**Step 3 — enable the agent.** Quit Bitwarden completely, **including from the system tray**, reopen it, then **Settings → Enable SSH agent** and set *Ask for authorization* to **Remember until vault is locked**.

**Step 4 — checkpoint.**
```powershell
ssh-add -L
```
Must return one `ssh-ed25519 AAAAC3Nza…` line. If it doesn't, stop here — Steps 5–6 cannot work until this does. See the response table in §4.

**Step 5 — restore the `.ssh` folder.**
```powershell
New-Item -ItemType Directory -Force -Path C:\Users\herwi\.ssh
```
Copy `config` from the `spinning_globe` repo into it, then write the public key — paste the **Public key** field from the Bitwarden item between the quotes:
```powershell
Set-Content -Path C:\Users\herwi\.ssh\id_ed25519.pub -Value 'PASTE-PUBLIC-KEY-HERE'
```

**Step 6 — connect.**
```powershell
ssh pi
```
Expect a Bitwarden authorization popup, then a first-connection prompt asking you to confirm the Pi's fingerprint — that is `known_hosts` rebuilding itself, and is expected on a new machine. Accept it, and test `pi-lan1` / `pi-eth` as relevant.

<div style="color:#555555">The Windows username on a new machine may not be <code>herwi</code>. If it differs, the paths above and every <code>IdentityFile</code> line in <code>config</code> need updating to match.</div>

---

## Cross-references
- `SSH_tailScale-name-resolution_cheatsheet.md` — §1 *The `.ssh` folder*, §1b *`authorized_keys` — the server-side allow-list*, §2 *The SSH `config` file*, §6 *SSH access to the Pi*
- `PI-HTA_VNC_cheatsheet.md` — the `LocalForward` tunnel carried by the `pi`, `pi-lan1` and `pi-lan2` aliases
