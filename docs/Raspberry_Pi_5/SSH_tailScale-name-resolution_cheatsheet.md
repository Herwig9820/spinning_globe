# Remote Access & Name Resolution — PI-HTA

<div style="color:#555555">How to reach and log into the Pi: SSH keys and config, Tailscale, and how hostnames resolve across the two homes. Companion to <code>PI-HTA_addresses-ports_cheatsheet.md</code>.</div>

---

## 1. The `.ssh` folder

**Location:** `C:\Users\herwi\.ssh\`

> **`herwi` vs `herwig` — both correct, not a typo.** The Windows profile folder is `herwi` (Windows derives it from the first 5 characters of the Microsoft-account name, so `herwig…` → `herwi`). The Linux user on the Pi is `herwig` (used in the `User herwig` config lines and in `/home/herwig/…`). Two separate identities that share a root string.

This folder lives **entirely on the Windows machine**, which acts purely as an SSH **client**. Renaming or adding an alias in `config` needs **no matching change on the Pi** — the aliases are just a client-side convenience, and the Pi doesn't care which one you used to reach it. (Generating a *new key* is the exception: that requires adding the public half to the Pi's `authorized_keys` — see §1b.)

| File | Contains | Used by | Notes |
|------|----------|---------|-------|
| `config` | SSH aliases — `Host` / `HostName` / `User` / `IdentityFile` blocks | SSH & SCP client on Windows | Defines the `pi`, `pi-lan1`, `pi-lan2` (and `pi-eth`) shortcuts. Accepts `#` comments. **The one file here worth backing up** — keep a copy in the `spinning_globe` repo (GitHub + OneDrive). |
| `id_ed25519` | — | — | 🗑️ **Gone since 13 Oct 2026.** The private key now lives encrypted in the Bitwarden vault and is served by Bitwarden's SSH agent. See `PI-HTA_SSH-key-management_cheatsheet.md`. |
| `id_ed25519.pub` | The **public half** of the Bitwarden-held key | SSH client on Windows | Tells SSH *which* key to request from the agent — see the `IdentityFile` lines in §2. Not a backup: recoverable any time from the **Public key** field of the Bitwarden item. |
| `known_hosts` | Fingerprints of servers you've connected to | SSH client on Windows | Lets SSH detect if a host's identity unexpectedly changes. Deliberately **not** backed up — it's a trust record, and rebuilds itself on first connect. |

> **Note — the private key is no longer in this folder.** Since 13 Oct 2026 it lives encrypted in the Bitwarden vault, and the Bitwarden desktop app does the signing on its behalf. Everything else here is unchanged, and `config` still names `id_ed25519` by path — deliberately, see §2.

> **Note — no `authorized_keys` here (removed).** A file named `authorized_keys` was once present in this folder — a leftover from the May 2026 Termius key setup, most likely a staged copy of a public key or a diagnostic pull of the Pi's own `authorized_keys`. It was **inert** (no Windows `sshd` was running) and has since been **deleted**. `authorized_keys` is a **server-side** file (see §1b); it only does anything on a machine running an SSH server, which this Windows box is not.

---

## 1b. `authorized_keys` — the server-side allow-list

**On the Pi:** `~/.ssh/authorized_keys` (i.e. `/home/herwig/.ssh/authorized_keys`)

This is the counterpart to the client keys above. It sits on whatever machine **accepts** logins — the SSH *server* — and lists every **public** key allowed to authenticate. Any machine *can* have one; it's only **consulted when that machine is actually running `sshd`**. The Pi is your server, so its copy is live. Windows may also have the file, but it only matters if the Windows OpenSSH Server is running (see §1).

| Property | Detail |
|----------|--------|
| **Contains** | One **public** key per line — no private keys ever. |
| **Used by** | `sshd` on the machine, to decide who may log in. |
| **Permissions** | `chmod 700 ~/.ssh` and `chmod 600 ~/.ssh/authorized_keys` — SSH silently refuses keys if these are too loose. |

### `id_ed25519.pub` vs `authorized_keys` — same key text, different jobs

Both files hold public keys, so they look alike. The difference is **role, location, and count**:

| | `id_ed25519.pub` | `authorized_keys` |
|--|------------------|-------------------|
| **Holds** | *one* key — this device's public half | a *list* — every client allowed in |
| **Lives on** | the **client** — on disk, whether or not the private half is there too | the **server** (the Pi) |
| **Role** | the key you hand out (source) | the guest list the server checks (destination) |

Granting a device access = **copying that device's `.pub` text into a new line of the server's `authorized_keys`**. Afterwards the same key-string exists in both files, each doing its own job — one as your personal copy to distribute, one as a line in the Pi's accept-list.

### Current entries on the Pi

The Pi's `authorized_keys` holds **two entries** (two authorized clients). The trailing text on each line is just a **human label** SSH ignores, not the key itself:

- the **Bitwarden-held key** → this Windows PC. Its private half is in the vault, not on disk; the `id_ed25519.pub` in §1 is only a pointer for SSH. *(Replaced the old `herwig@MSI` entry on 13 Oct 2026; that key was retired and deleted.)*
- the entry for the **Termius Android key** → the phone

> 💡 **Two independent clients, on purpose.** The phone holds its own key in its own vault, so a problem with Bitwarden on the PC never costs you both. Password login to the Pi is enabled as a third route — see `PI-HTA_SSH-key-management_cheatsheet.md` §5.

<div style="color:#555555">The flow: your <b>private</b> key never travels — on the phone it stays inside Termius's vault, on Windows inside Bitwarden's. Its matching <b>public</b> key is copied into <code>authorized_keys</code> on the Pi. On connect, the Pi challenges the client to prove it holds the private half; that proof is computed locally and the key itself is never sent.</div>

---

## 2. The SSH `config` file

Full working structure (comments optional — lines starting with `#` are ignored):

```
Host pi
    HostName 100.66.121.78            # Tailscale — works anywhere
    User herwig
    IdentityFile C:\Users\herwi\.ssh\id_ed25519
    LocalForward 5901 127.0.0.1:5900  # for TigerVNC secure connection

Host pi-lan1
    HostName 192.168.0.120            # Home 1 (Merelbeke): SSID homeNet1 — static IP via nmcli
    User herwig
    IdentityFile C:\Users\herwi\.ssh\id_ed25519
    LocalForward 5901 127.0.0.1:5900  # for TigerVNC secure connection

Host pi-lan2
    HostName 192.168.1.120            # Home 2 (Vaison): SSID homeNet2 — static DHCP lease
    User herwig
    IdentityFile C:\Users\herwi\.ssh\id_ed25519
    LocalForward 5901 127.0.0.1:5900  # for TigerVNC secure connection

Host pi-eth                           # carries NO VNC tunnel — see PI-HTA_VNC_cheatsheet.md 
    HostName 192.168.0.119            # Home 1 (Merelbeke): ethernet (wired) — static IP via nmcli
    User herwig
    IdentityFile C:\Users\herwi\.ssh\id_ed25519
```

**Notes**
- Use **spaces** (not tabs) for indentation to keep entries consistent — functionally both work.
- Adding or renaming a `Host` block changes **nothing on the Pi**; it's purely a client-side shortcut.
- `IdentityFile` names `id_ed25519`, **a file that no longer exists** — and that is intentional. SSH reads `id_ed25519.pub` beside it and asks the Bitwarden agent for that key. **Leave these lines unchanged.**
- The Bitwarden desktop app must be **running and unlocked** for these aliases to authenticate by key; with it closed, the Pi falls back to asking for the `herwig` Linux password.

---

## 3. Tailscale

Tailscale builds a private, WireGuard-encrypted mesh (a "tailnet") between your devices. Each device gets a stable address that works **from anywhere** — home 1, home 2, mobile data — without port forwarding.

| Concept | Value / meaning |
|---------|-----------------|
| **Tailscale IP** | `100.66.121.78` (the Pi) |
| **Address range** | `100.x.y.z` — CGNAT block (`100.64.0.0/10`) reserved for Tailscale. If you see a `100.x` address, it's the tailnet, not your LAN. |
| **Used by alias** | `ssh pi` → `100.66.121.78` |
| **HA companion / webhooks** | `http://100.66.121.78:8123` |
| **Encryption** | WireGuard transport encryption is built in — **no HTTPS needed on top** for the tailnet. |

**When to use Tailscale:** any time you're **not** certain you're on the same LAN as the Pi — remote access, mobile, or when moving between homes. It always works, at a small latency cost vs. a direct LAN hop.

### MagicDNS
Tailscale's built-in DNS resolves **machine names to Tailscale IPs** across the whole tailnet, regardless of which physical network you're on. The name it uses is exactly the machine name shown in the **Tailscale admin console** — for the Pi, that's **`pi-hta`**.

So with MagicDNS enabled, from *any* device on your tailnet:

```
ssh herwig@pi-hta        # resolves to 100.66.121.78 automatically — no IP needed
```

The fully-qualified form is `pi-hta.<tailnet>.ts.net`, but the short `pi-hta` works from tailnet devices. Your `pi` alias points at the raw `100.66.121.78` regardless, so both routes reach the same place. (For how `pi-hta` relates to `pi-hta.local`, see the key point in §5.)

---

## 4. The `.local` suffix (mDNS)

`.local` is the **mDNS** (Multicast DNS, RFC 6762) suffix — resolved by Avahi (Linux), Bonjour (Apple), and the mDNS resolver built into Windows. It lets devices find each other **by name on the same LAN without any DNS server**.

| Property | Detail |
|----------|--------|
| **How it works** | The client shouts a multicast query on the local segment; the device with that name answers. |
| **Scope** | ⚠️ **Same LAN / broadcast domain only.** Multicast does **not** cross routers or subnets, so `.local` will **not** work over Tailscale or between the two homes. |
| **Depends on** | The target running an mDNS responder (Avahi on the Pi, the ESP32's mDNS stack). |

### When to use `.local`
- ✅ You're physically **on the same WiFi/LAN** as the target and want a name instead of a fluctuating IP.
- ✅ Reaching a device whose IP you don't know or that isn't static (e.g. the ESP32).
- ❌ **Not** for remote access — use Tailscale (`100.x` / `ssh pi`) instead.

### `.local` names in this project

| Name | Device | Notes |
|------|--------|-------|
| `pi-hta.local` | Raspberry Pi 5 | Resolves on the LAN via Avahi. |
| `spinning_globe_mqtt_bridge.local` | ESP32 (spinning globe) | mDNS hostname; firmware constant `NANO_ESP32_WIRE_MQTT_BRIDGE`. |

---

## 5. Name resolution — three mechanisms compared

> ### ⚠️ Key point: `pi-hta` belongs to the **OS**, not to Tailscale
>
> `pi-hta` is the Pi's **operating-system hostname** (set on the Pi in `/etc/hostname` / via `hostnamectl`). It exists whether or not Tailscale is installed. Tailscale doesn't *own* the name — it **adopts** it (Tailscale defaults to the device's OS hostname as its machine name).
>
> Three independent resolvers each borrow that same base name and map it to an address, with **no dependency on each other**:
>
> - **`pi-hta.local` is NOT "the Tailscale name + `.local`".** It's the **OS hostname + `.local`**, resolved by **mDNS multicast on the LAN**. Tailscale is nowhere in that path.
> - They resolve to **different IPs**: MagicDNS → `100.x` tailnet IP; `.local` → `192.168.x` LAN IP.
> - They only *share* the string `pi-hta` because both inherited it from `/etc/hostname`. Rename the hostname and both change together.
>
> <div style="color:#555555">Mental model: <code>pi-hta</code> is the <b>silkscreen label on the board</b>. Ethernet, WiFi, and the Tailscale "bus" all refer to <i>the board labelled pi-hta</i>, but each transport reaches it at a different address. The label is fixed on the board; no single bus owns it.</div>

The Pi is reachable three different ways depending on where you are:

| Mechanism | Example | Scope | Needs | Active here? |
|-----------|---------|-------|-------|--------------|
| **Tailscale MagicDNS** | `pi-hta` → `100.66.121.78` | Anywhere on the tailnet | Tailscale up on both ends, MagicDNS enabled | ✅ Yes — wins whenever Tailscale is up |
| **mDNS** | `pi-hta.local`, and `pi-hta` as fallback | Same LAN / broadcast domain only | Avahi on the Pi | ✅ Yes |
| **Router DNS** | `pi-hta` | Same LAN | Router resolving its own DHCP hostnames | ❌ **No** — see below |

**Rule of thumb:** on the LAN, both active mechanisms work. Off the LAN (or unsure), use **Tailscale** — it's the only one that crosses networks.

### ⚠️ Router DNS does **not** resolve `pi-hta` here — tested 29 Jul 2026

A router normally learns a device's name from its **DHCP request**, which carries a hostname option ("I'm called pi-hta, please give me an address"), and feeds that pairing into its own DNS server.

**The Pi never sends that request.** Both LAN interfaces use static addresses configured on the Pi itself (`netplan-eth0`, `homeNet1` via nmcli), so the router never learns the name and cannot answer for it.

Verified with Tailscale **disconnected** — if router DNS were active, it would have answered here:

```powershell
PS> Resolve-DnsName pi-hta
Name           Type   TTL   Section    IPAddress
----           ----   ---   -------    ---------
PI-HTA.local   A      120   Answer     192.168.0.119
```

Windows tried DNS, got nothing, and **fell back to mDNS** — note the answer came back as `PI-HTA.local`. So the bare name does still resolve without Tailscale, just not via the router.

### ⚠️ mDNS is non-deterministic on a dual-homed Pi

The Pi answers mDNS on **both** eth0 (`.119`) and wlan0 (`.120`). Whichever replies first wins, so the same query can return a different interface each time. Both of these are real results, minutes apart on the same machine:

```powershell
PS> Resolve-DnsName pi-hta.local     →  192.168.0.120   (wlan0)
PS> Resolve-DnsName pi-hta           →  192.168.0.119   (eth0)
```

**Consequence:** no name-based route reliably reaches a chosen interface. If you need Ethernet — for bulk `scp`, for instance — the SSH aliases are the only dependable way to get it.

### What each name actually reaches

| Name | Resolves via | Reaches | Predictable? |
|------|--------------|---------|--------------|
| `pi-hta` (Tailscale up) | MagicDNS | `100.66.121.78` | ✅ Always |
| `pi-hta` (Tailscale down) | mDNS fallback | `.119` **or** `.120` | ❌ Coin flip |
| `pi-hta.local` | mDNS | `.119` **or** `.120` | ❌ Coin flip |
| `ssh pi` | SSH config alias | `100.66.121.78` | ✅ Always |
| `ssh pi-eth` | SSH config alias | `192.168.0.119` — eth0 | ✅ Always |
| `ssh pi-lan1` | SSH config alias | `192.168.0.120` — wlan0 | ✅ Always |
| `ssh pi-lan2` | SSH config alias | `192.168.1.120` — home 2 | ✅ Always |

> 💡 **Why the aliases matter more than they look.** They're not merely shorter to type — they are the *only* names that pin a specific interface. Every DNS-based name either goes to Tailscale or lands on an unpredictable one of the two LAN interfaces.

> 💡 **Note: pi-eth carries no VNC tunnel by design (as defined in .ssh\config) — see PI-HTA_VNC_cheatsheet.md**

---

## 6. SSH access to the Pi — which command to use

The practical application of §5: four ways to open a shell on the Pi, from most general to most direct.

| From | Command | When to use |
|------|---------|-------------|
| Anywhere, via Tailscale (alias) | `ssh pi` | Everyday default — shortest to type. The `config` alias supplies user + which key to use + Tailscale IP, so it works anywhere on the tailnet (same reach as `ssh herwig@pi-hta`). Defined in `C:\Users\herwi\.ssh\`. |
| Anywhere, via Tailscale | `ssh herwig@pi-hta` | Works from anywhere — home, second home, mobile data. Both endpoints must be on the tailnet. Uses the Pi's machine name (MagicDNS). |
| LAN, by mDNS hostname | `ssh herwig@pi-hta.local` | Same LAN, IP-independent. Useful if the Pi's IP changed. |
| LAN, by IP | `ssh herwig@192.168.0.119` (home 1, eth0)<br>`ssh herwig@192.168.0.120` (home 1, WiFi)<br>`ssh herwig@192.168.1.120` (home 2, WiFi) | Most direct, fastest. Works only on same LAN. |

### Two kinds of independence — don't conflate them

- **Interface (eth0 ↔ wlan0):** the three **name/alias routes** (`ssh pi`, `pi-hta`, `pi-hta.local`) are interface-independent — none pins an interface, so each follows the Pi onto whichever link it's using. The **raw-IP route is the exception**: there you type the interface's own address (`.119` = eth0, `.120` = wlan0), so you're *choosing* the interface, not being independent of it. ⚠️ Note that with the two mDNS routes, "interface-independent" also means **you don't get to choose** — the Pi answers on both interfaces and you get whichever is quicker (§5). Use `pi-eth` / `pi-lan1` when the choice matters.
- **Location (same LAN ↔ anywhere):** the two Tailscale routes (`ssh pi`, `pi-hta`) reach the Pi from anywhere. `pi-hta.local` and the raw LAN IPs only work when you're on the **same LAN** as the Pi.

### Why each behaves as it does

- **Tailscale routes survive everything:** they target `100.66.121.78`, which lives on the Pi's virtual `tailscale0` interface — not eth0/wlan0. The overlay carries the traffic over whatever physical path exists, so the address never changes across interface switches, home 1 ↔ home 2, or cellular.
- **`.local` tracks the interface but not location:** mDNS re-resolves each time and Avahi answers with the currently-live interface address — but only while you share the LAN. Move the Pi to a different network than you and `.local` stops resolving.
- **Caveat on the bare name `pi-hta` — resolved, tested 29 Jul 2026:** with Tailscale up it resolves to `100.66.121.78` via MagicDNS. Your router does **not** serve `pi-hta` (the Pi uses static IPs and never registers a DHCP hostname — see §5), so there is no router-DNS ambiguity. But with Tailscale **down**, Windows falls back to mDNS and the name lands on `.119` *or* `.120` unpredictably. `ssh pi` has no such ambiguity — it's wired straight to the Tailscale IP.

---

## Cross-references
- `PI-HTA_addresses-ports_cheatsheet.md` — full IP / port table for both homes
- `PI-HTA_change-home-cheatsheet.md` — what to touch when moving between home 1 and home 2
- `PI-HTA_SSH-key-management_cheatsheet.md` — where the private key lives, the Bitwarden agent, and the three ways into the Pi
- `PI-HTA_wifi-watchdog_cheatsheet.md` — why `pi-lan1` / `.120` can silently stop answering, and the fix
