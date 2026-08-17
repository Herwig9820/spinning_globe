# PI-HTA — VNC cheatsheet

Remote **desktop** access to the Pi (graphical). For command-line work, use SSH as usual.

- **Server on the Pi:** `wayvnc` (installed and enabled by default on Raspberry Pi OS Bookworm)
- **Client on Windows:** TigerVNC Viewer
- **Access path:** always through an SSH tunnel — see *2. One-time setup* for why

---

## 1. Why not RealVNC Viewer

RealVNC Viewer was used in the early days of this project and **no longer works**.

Two independent reasons:

1. **The Pi no longer runs RealVNC Server.** Raspberry Pi OS Bookworm dropped it. Enabling VNC via `raspi-config` now starts `wayvnc`, a different server that speaks the plain, open VNC protocol (RFB).
2. **RealVNC's viewer refuses non-RealVNC servers on the free plan.** From v8.4.0 the app was renamed *RealVNC Connect Viewer*, requires an account, and gates connections to third-party servers behind a paid subscription. Attempting to connect produces: *"Upgrade to connect to other VNC servers"*.

There is no workaround on the free tier. TigerVNC is free, needs no account, and speaks plain RFB — which is exactly what `wayvnc` serves.

> The old *RealVNC Classic Viewer* (v7) would also work, but RealVNC restricts its download to paid plans. Not an option.

---

## 2. One-time setup

### 2.1 Pi side — bind wayvnc to localhost

By default `wayvnc` listens on **all** network interfaces, so anything on the LAN can reach it. Binding it to loopback (`127.0.0.1`) means it only accepts connections that originate **on the Pi itself** — which is what the SSH tunnel provides.

Config file: `/etc/wayvnc/config`

🍓 THE PI — SSH session

```bash
sudo cp /etc/wayvnc/config /etc/wayvnc/config.bak
sudo sed -i 's/^address=::/address=127.0.0.1/' /etc/wayvnc/config
cat /etc/wayvnc/config
sudo systemctl restart wayvnc.service
systemctl is-active wayvnc.service
ss -tlnp | grep 5900
```

Expected: service `active`, and the listener shown as `127.0.0.1:5900` (previously `*:5900`).

**To revert** (re-opens VNC to the LAN, tunnel then no longer required):

```bash
sudo cp /etc/wayvnc/config.bak /etc/wayvnc/config && sudo systemctl restart wayvnc.service
```

### 2.2 Windows side — install TigerVNC Viewer

1. Download `vncviewer64-<version>.exe` from <https://github.com/TigerVNC/tigervnc/releases>
2. Save it somewhere permanent, e.g. `C:\Tools\`
3. Run it directly — **no installer, nothing added to Windows**

### 2.3 Windows side — add the tunnel to the SSH config

File: `C:\Users\herwi\.ssh\config`

Add this line inside the `Host pi`, `Host pi-lan1` and `Host pi-lan2` blocks, matching the existing indentation:

```
    LocalForward 5901 127.0.0.1:5900
```

Meaning: *listen on my local port 5901 and forward it to port 5900 as seen from the Pi.*

**Do not add it to `Host pi-eth`.** That session is often open alongside another one for bulk `scp`, and a second forward on the same port prints a harmless but confusing warning.

### 2.4 Windows side — save a TigerVNC connection file

1. Launch TigerVNC Viewer
2. **VNC server:** `localhost::5901`
3. *Options → Security:* leave all boxes ticked (the client accepts whatever the server offers; `wayvnc` does the choosing)
4. **Save As…** → e.g. `C:\Tools\PI-HTA.tigervnc`

Note the **double colon**: `localhost::5901` means *port 5901*. A single colon would mean *display number 5901* and fail.

Any older connection file pointing at a raw IP (`192.168.0.119:5900`, `100.66.121.78:5900`, …) is now dead — delete it.

---

## 3. Launching a VNC connection

**Step 1 — open an SSH session.** The tunnel only exists while this session is open.

💻 WINDOWS — PowerShell or Command Prompt

```
ssh pi
```

| Alias | Use when |
|---|---|
| `ssh pi` | Anywhere — Tailscale, always works |
| `ssh pi-lan1` | On the home 1 (Belgium) LAN |
| `ssh pi-lan2` | On the home 2 (France) LAN |

**Step 2 — open TigerVNC** via the saved `.tigervnc` file, or enter `localhost::5901` manually.

**Step 3 — log in** with the **Pi account**: username `herwig` (lower case — Linux usernames are case-sensitive) and the Pi password. `wayvnc` authenticates via PAM, i.e. the same account database as SSH. There is no separate VNC password.

**To finish:** press **F8** for the session menu (exit full screen / disconnect). Closing the SSH session also drops the tunnel.

The VNC address is `localhost::5901` **in both homes and remotely** — the SSH alias is the only thing that changes.

### How the tunnel works

- In TigerVNC, the VNC server address is `localhost::5901`. That is not a trick: thanks to the `LocalForward` line, **SSH itself answers on port 5901 of the PC**. TigerVNC talks to SSH; it never knows the real server is elsewhere.
- The `LocalForward 5901 127.0.0.1:5900` line means: whatever arrives on PC port 5901, carry it through the SSH connection to the Pi; there, the SSH daemon hands it over locally to **address `127.0.0.1`, port 5900** — where wayvnc waves, sticks its head out and says *"I'm here"*. Replies travel the same road backwards.
- wayvnc is configured to listen **only on the loopback interface (`127.0.0.1`)** — connections must originate on the Pi itself. The SSH daemon's local hand-off satisfies exactly that rule; a direct connection from the PC (any IP, any home) is refused.

The two port numbers never meet on the same machine: **5901 lives on the PC, 5900 on the Pi**, with the whole SSH connection in between. Using 5901 (not 5900) on the PC side is a deliberate mismatch so each number unambiguously names one machine.

---

## 4. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| *"Unable to connect to socket … actively refused it (10061)"* | No SSH session open, or the session lacks the forward | Open `ssh pi` (with `LocalForward` in the config) and retry |
| *"Upgrade to connect to other VNC servers"* | Using RealVNC Connect Viewer | Use TigerVNC — see *1. Why not RealVNC Viewer* |
| Window has no close button | Session is full screen, hiding the Windows chrome | Press **F8** → uncheck full screen |
| Warning that port 5901 is already in use | A second SSH session is trying to open the same forward | Harmless — the shell still works; only the duplicate forward is skipped |

### Windows: Nahimic / A-Volute conflict

On laptops with Nahimic audio software, launching a VNC viewer can raise
`AudioDevProps2.dll … Error status 0xc0000428`. Nahimic injects an unsigned DLL into
starting processes; Windows blocks it and the operation fails.

⌨️ WINDOWS — Command Prompt *(run as Administrator)*

```
sc stop "NahimicService"
sc config "NahimicService" start= disabled
```

Reboot afterwards. Note the space after `start=` — required syntax. The service can be
restored by a vendor driver update; uninstalling Nahimic makes the fix permanent. Normal
Windows audio is unaffected; only the EQ/surround effects are lost.

---

## 5. Reference

| Item | Value |
|---|---|
| Server | `wayvnc.service` (+ `wayvnc-control.service`) |
| Server config | `/etc/wayvnc/config` (backup: `config.bak`) |
| Listening on | `127.0.0.1:5900` |
| Authentication | PAM — Pi username + Pi password |
| Windows client | TigerVNC Viewer (portable `.exe`) |
| VNC address | `localhost::5901` |
| Local forward | `LocalForward 5901 127.0.0.1:5900` |

Related: `PI-HTA_addresses-ports_cheatsheet.md` (SSH aliases, Tailscale IP)
