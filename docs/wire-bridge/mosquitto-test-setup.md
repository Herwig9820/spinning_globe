# Spinning Globe — Mosquitto Test Broker on the Laptop

Replaces HiveMQ Serverless (retiring end of 2026) as the test broker.
Status: working end to end since 9 Oct 2026, over both Ethernet and Wi-Fi. Live system (Pi 5) unchanged.

Placeholders are written in square brackets, e.g. `[password]`. Replace them including the brackets.

---

## 1. Architecture

### Test system (laptop `MSI-Herwig-2026`)

| From | To | How |
|---|---|---|
| ESP32 | Mosquitto (laptop) | mDNS lookup of `MSI-Herwig-2026` → IP, port 1883 |
| Node-RED | Mosquitto | `localhost:1883`, same machine, no lookup |
| Node-RED | ESP32 (ping) | IP from retained `globe/ipAddress` (global `espIP`) |

The same laptop name works at both locations (Merelbeke and Vaison): the laptop carries its name with it, and the test ESP32 finds it on whichever LAN it's on.

### Live system (Pi 5), current

| From | To | How |
|---|---|---|
| ESP32 | Mosquitto (Pi) | Literal IP `192.168.0.120` (Merelbeke) / `192.168.1.120` (Vaison), port 1883, no lookup |
| Node-RED | Mosquitto | `localhost:1883`, same machine, no lookup |
| Node-RED | ESP32 (ping) | IP from retained `globe/ipAddress` (global `espIP`) |

### Live system (Pi 5), planned after reflash

| From | To | How |
|---|---|---|
| ESP32 | Mosquitto (Pi) | mDNS lookup of `[Pi hostname]` → IP, port 1883 |
| Node-RED | Mosquitto | `localhost:1883`, same machine, no lookup |
| Node-RED | ESP32 (ping) | IP from retained `globe/ipAddress` (global `espIP`) |

- **The switch is config-only.** Replace the two IP strings in `secrets.h` with `[Pi hostname]`. The code is already the same.
- **Already verified:** the Pi answers mDNS (Avahi), and the live broker is plain 1883.
- **Result:** test and live then differ only in the hostname string.

---

## 2. Shells: which one, and how

**Use cmd, run as Administrator, for all laptop commands in this document.** To open it: Start → type `cmd` → right-click → *Run as administrator*.

Admin is required for:
- `net start` / `net stop`
- `netsh`
- `icacls` / `takeown`
- editing files under `C:\Program Files`

Mosquitto tools are run from `C:\Program Files\Mosquitto`:
```
cd "C:\Program Files\Mosquitto"
```

### PowerShell pitfalls (why cmd is the default)
- Executables in the current folder need a `.\` prefix: `.\mosquitto_passwd ...`
- An executable given as a quoted full path needs `&` in front: `& "C:\Program Files\Mosquitto\mosquitto.exe" ...`
- `sc` is an alias for `Set-Content`: `sc query mosquitto` prints nothing and silently creates a file named `query` in the current folder. Use `sc.exe query mosquitto` instead.

### cmd pitfalls
- `<` `>` `&` `|` `^` have special meaning. A placeholder like `<user>` is read as a file redirection, giving *"The system cannot find the file specified."* (This is why this doc uses `[...]`.)
- Passwords containing spaces or `& | < > ^ ( )` need double quotes.
- `%` and `"` cause trouble even inside quotes. Avoid them in test passwords.

### SSH to the Pi
- **Works from both cmd and PowerShell.**
- **If `ssh` seems to hang**, check Bitwarden's settings. With *Enable SSH agent* ticked while the SSH keys are not stored in Bitwarden, Bitwarden takes over the agent role without a key to offer. Unticking it fixed the hang.
- (Moving the SSH credentials into Bitwarden is a separate, open topic.)

### Copy/paste in an SSH session
- **Classic cmd window (no tabs):** `Ctrl+V` is passed to the Pi instead of pasting. Use right-click to paste, and select + Enter to copy.
- **Windows Terminal (tabs at the top):** `Ctrl+V` works. This is the preferred host for SSH sessions.

### Pi side (bash)
- Passwords go in single quotes: `-P '[password]'`.

---

## 3. Mosquitto configuration

### Files

| File | Purpose |
|---|---|
| `C:\Program Files\Mosquitto\mosquitto.conf` | Broker configuration, read by the service |
| `C:\ProgramData\mosquitto\passwd` | Hashed user/password list |
| `C:\ProgramData\mosquitto\mosquitto.log` | Broker log, the only diagnostic output of the service |
| `C:\ProgramData\mosquitto\mosquitto.db` | Persistence, holds retained messages across restarts |

Data files live in `C:\ProgramData\mosquitto` because the path has no spaces, which `mosquitto.conf` requires, and is outside Program Files.

### mosquitto.conf

Added at the top of the file. Edit it with `notepad "C:\Program Files\Mosquitto\mosquitto.conf"` from admin cmd. Starting Notepad from admin cmd is what allows saving under Program Files.

```
listener 1883
allow_anonymous false
password_file C:\ProgramData\mosquitto\passwd

persistence true
persistence_location C:\ProgramData\mosquitto\

log_dest file C:\ProgramData\mosquitto\mosquitto.log
log_type error
log_type warning
log_type notice
connection_messages true
```

- **Without a `listener` line**, Mosquitto 2.x runs in *local-only mode*: it accepts anonymous connections from localhost only, ignores username/password, and is unreachable from the LAN.
- **Persistence** keeps retained topics (`globe/reportBoot`, `globe/ipAddress`) across broker restarts.
- **Save as UTF-8 without BOM** (or ANSI). A BOM breaks the first config line.

### Users

| User | Used by |
|---|---|
| `spinning_globe` | ESP32 (same credentials as on HiveMQ) |
| `[Node-RED user]` | Node-RED on the laptop |

Admin cmd, in the Mosquitto folder. The password is prompted twice and is not echoed, so a typo goes unnoticed.

**First user: creates the file (`-c`).**
```
mosquitto_passwd -c C:\ProgramData\mosquitto\passwd spinning_globe
```

**Every further user, or changing an existing user's password: no `-c`.**
```
mosquitto_passwd C:\ProgramData\mosquitto\passwd [Node-RED user]
```

- ⚠ **Running a command with `-c` on an existing file wipes it**, removing all other users.
- **Options start with `-`.** The `C:` at the start of the path is the drive letter, not an option.

### File permissions (two fixes needed)

The service runs as **SYSTEM**. The files are created by different accounts, and each can lock the other out.

- **Password file:** `mosquitto_passwd` makes it readable by your own account only. The service then can't read it and exits right after starting (log: `Unable to open pwfile`). Fix: grant SYSTEM read access.
  ```
  icacls C:\ProgramData\mosquitto\passwd /grant SYSTEM:R
  ```
  ⚠ Rerun this after every `mosquitto_passwd` change, which may reset the permission.

- **Log file:** created by the service and readable by SYSTEM only. You then can't read it (`Access is denied`), and a foreground `mosquitto -v` run as admin can't write it (`Unable to open log file`). Fix: take ownership and grant Administrators access.
  ```
  takeown /f C:\ProgramData\mosquitto\mosquitto.log
  icacls C:\ProgramData\mosquitto\mosquitto.log /grant Administrators:F
  ```

### Service control (admin cmd)
```
net stop mosquitto
net start mosquitto
sc query mosquitto
```

- **Restart after every config or password change.**
- **"Started successfully" means nothing on its own:** Windows reports it before Mosquitto has read its config. Run `sc query` a few seconds later and check that it still shows `RUNNING`.
- **If it shows `STOPPED`:** read the log (section 10), or run the broker in the foreground to see the error:
  ```
  mosquitto -c "C:\Program Files\Mosquitto\mosquitto.conf" -v
  ```

---

## 4. Windows networking and firewall

Admin cmd. One-liners. What each accomplishes:

| Command | Accomplishes |
|---|---|
| `netsh advfirewall firewall add rule name="Mosquitto MQTT" dir=in action=allow protocol=TCP localport=1883 profile=private` | Lets MQTT connections from the LAN (ESP32, Pi) reach the broker. Private networks only. |
| `netsh advfirewall firewall show rule name="Mosquitto MQTT"` | Shows whether that rule exists. |
| `netsh advfirewall firewall show rule name="mDNS (UDP-In)"` | Shows whether Windows may answer mDNS questions. Built-in rule; must be `Enabled: Yes` for `Private`. |
| `powershell -Command "Get-NetConnectionProfile"` | Shows whether the active network is `Private` or `Public`. |
| `powershell -Command "Set-NetConnectionProfile -InterfaceAlias '[adapter name]' -NetworkCategory Private"` | Marks a network as Private. Adapter name as shown by the previous command. |

Notes:
- **Firewall rules don't filter traffic from the laptop to itself.** Tests from localhost prove nothing about the firewall; test from the Pi or the ESP32.
- **The network profile applies per network.** The Wi-Fi network must be Private too, not only Ethernet.

### ⚠ After every move between locations: check the network profile
- **Windows may register a known network as a new one** and give it the default `Public` profile. It identifies a network mainly by the router's MAC address plus the adapter used.
- **Possible triggers:** a router or modem firmware update, reset or replacement; a different dock or USB-Ethernet adapter; a Windows feature update.
- **Recognisable by a number appended to the name**, e.g. `homeNet1 2`.
- **On a `Public` network, the 1883 rule and mDNS are both closed.** The ESP32 then fails with `state=-2` (seen 18 Nov 2026, back at Merelbeke).

Check first, before anything else (admin cmd):
```
powershell -Command "Get-NetConnectionProfile"
```
If the active adapter shows `Public`, set it to Private with the `Set-NetConnectionProfile` command above. The ESP32 reconnects by itself within seconds.

---

## 5. Broker discovery: mDNS instead of a static IP

### Why mDNS
- The Merelbeke router (HOME1) offers no static DHCP lease. The Vaison router (HOME2) does, but a solution must work at both locations.
- A static IP is set **per network adapter**, not per laptop. The laptop has Ethernet (normally used) and Wi-Fi, so each adapter would need its own static IP, but the ESP32 can only point at one.
- A static IP set for one location would also break networking at the other.
- With mDNS, the ESP32 asks the LAN *"who is `MSI-Herwig-2026`?"* and Windows answers with its current IP. That works on any adapter, any DHCP address and either location.

### Why ordinary DNS can't do it (on this LAN)
- The Merelbeke router runs no local DNS. Via DHCP it hands out Telenet's DNS servers (e.g. `195.130.130.5`), which laptop and ESP32 query directly. Public DNS can't know LAN names.
- Shown by `nslookup spinning-globe-mqtt-bridge`, which asks DNS only: it returns `Non-existent domain`.
- To check which DNS server the ESP32 got: `Serial.println(WiFi.dnsIP());` after connect.
- Vaison not checked. Irrelevant either way, since the firmware uses mDNS.

### mDNS on the ESP32
`MDNS.end()` + `MDNS.begin(NANO_ESP32_MQTT_BRIDGE)` run in `WiFiConnection::onWiFiConnected()`, so on every WiFi connect, including after a radio teardown. This starts:
- **Responder:** makes the ESP32 reachable as `NANO_ESP32_MQTT_BRIDGE` + `.local`. No system dependency; kept for manual pings.
- **Querier:** used by `resolveBroker()` to find the broker by name. If `MDNS.begin()` fails, every resolve fails, and that looks like "broker unreachable". Log `mDNSsuccess`.

Node-RED does **not** use mDNS to find the ESP32. It pings the IP from retained `globe/ipAddress`.

### Verify laptop mDNS (from the Pi, via SSH)
```bash
ping -c 4 MSI-Herwig-2026.local
```
- **Resolves to an IP:** mDNS works.
- **Resolves, but pings time out:** harmless; Windows blocks ping by default.
- **Test on both adapters:** the IP changes between Ethernet and Wi-Fi, and both must work.

A phone is a poor test device: Android often doesn't resolve `.local` at all.

### Manual pings of the ESP32 (laptop cmd)
```
ping spinning-globe-mqtt-bridge.local
```
- **The `.local` form tests mDNS explicitly**, the path the system depends on.
- **The bare name `spinning-globe-mqtt-bridge` also works on Windows**, but only through Windows' own multicast fallback for single-label names (LLMNR/mDNS), not through DNS. It tests the same responder, but implicitly. The ESP32's `hostByName()` has no such fallback.

---

## 6. Firmware

### Build switches (`secrets.h`)

```cpp
#define MQTT_PRODUCTION 0      // 1 = Pi (live), 0 = laptop (test)
#define MQTT_USE_TLS    0      // TLS path kept for reference (HiveMQ, port 8883, test only)

#if MQTT_PRODUCTION            // Pi 5: literal IPs
  #define MQTT_SERVER_HOME1 "192.168.0.120"   // Merelbeke: static IP set on the Pi (nmcli)
  #define MQTT_SERVER_HOME2 "192.168.1.120"   // Vaison: static DHCP lease (router)
  #define MQTT_PORT_HOME1 1883
  #define MQTT_PORT_HOME2 1883
#else
  #if !(MQTT_USE_TLS)          // Mosquitto on the laptop: mDNS name
    #define MQTT_SERVER_HOME1 "MSI-Herwig-2026"
    #define MQTT_SERVER_HOME2 "MSI-Herwig-2026"
    #define MQTT_PORT_HOME1 1883
    #define MQTT_PORT_HOME2 1883
  #else                        // HiveMQ (reference only)
    #define MQTT_SERVER_HOME1 "[cluster].s1.eu.hivemq.cloud"
    #define MQTT_SERVER_HOME2 MQTT_SERVER_HOME1
    #define MQTT_PORT_HOME1 8883
    #define MQTT_PORT_HOME2 MQTT_PORT_HOME1
  #endif
#endif
```

Suggested guard against a missing define, which `#if` would otherwise silently treat as 0 (test):
```cpp
#ifndef MQTT_PRODUCTION
  #error "Define MQTT_PRODUCTION as 1 (Pi, live) or 0 (laptop, test)"
#endif
```

### TLS path (kept for reference)
- **It's guarded by `MQTT_USE_TLS`, not commented out**, so one switch re-enables it.
- **Shared client name:** both variants use one name, so the rest of the code doesn't care which client is active:
  ```cpp
  #if MQTT_USE_TLS
      WiFiClientSecure _netClient;
  #else
      WiFiClient       _netClient;
  #endif
  ```
- **Uncompiled code drifts.** Tag the last commit known to work with TLS, e.g. `git tag hivemq-tls-last`.

### resolveBroker()

Accepts both a literal IP and an mDNS name. Implemented as a private method of `MQTTmessages`, the class that calls `setServer()`. As a member it can later hold diagnostics, e.g. last resolved IP or a resolve-failure counter.

```cpp
bool MQTTmessages::resolveBroker(const char* host, IPAddress& out)
{
    IPAddress ip;
    if (ip.fromString(host)) { out = ip; return true; }   // literal IP: no lookup
    ip = MDNS.queryHost(host, 2000);                      // mDNS, blocks ≤ 2 s
    if (ip == IPAddress(0, 0, 0, 0)) return false;
    out = ip;
    return true;
}
```

- **Call it before every connect attempt**, not only at boot, so an IP change (adapter switch, DHCP renewal) is picked up.
- **A failed resolve** takes the broker-unreachable path.
- **If the core declares `queryHost(char*)`**, use `const_cast<char*>(host)`. That's safe because `queryHost()` doesn't modify the string.
- **Header (`MQTTmessages.h`):** with only `IPAddress&` in the declaration, a forward declaration `class IPAddress;` suffices. An `IPAddress` member by value (e.g. a future `_lastBrokerIp`) needs the full header.

### Connect path
```cpp
#if MQTT_USE_TLS
    _MQTTclient.setServer(loc->mqttServer, loc->mqttPort);   // TLS: name needed (SNI + certificate)
#else
    IPAddress brokerIp;
    if (!resolveBroker(loc->mqttServer, brokerIp)) { Serial.print(' '); return _mqttState; }
    _MQTTclient.setServer(brokerIp, loc->mqttPort);           // plain: pass the resolved IP
#endif
```

### PubSubClient `setServer()` overloads

| Overload | You pass | Stored as |
|---|---|---|
| `setServer(IPAddress ip, uint16_t port)` | an `IPAddress` object | a copy of the 4 bytes |
| `setServer(uint8_t* ip, uint16_t port)` | a raw 4-byte array | converted to `IPAddress`, copied |
| `setServer(const char* domain, uint16_t port)` | any string: IP text or hostname | **only the pointer** |

With the `const char*` overload:
- **The string must outlive the client.** The `knownLocations[]` literals do; a temporary `String::c_str()` doesn't.
- **The lookup happens inside PubSubClient on every `connect()`**, via `hostByName()`.

### Why the plain path must pass the IP, not the name

Given a name, PubSubClient resolves it itself with `WiFi.hostByName()`. That's ordinary unicast DNS, never mDNS:

| Host | What `hostByName()` does | Result |
|---|---|---|
| `"192.168.0.120"` (Pi) | Parses the dotted-decimal text locally; no DNS query | works |
| `"...s1.eu.hivemq.cloud"` | Public DNS (Telenet's servers, handed out by the router) | works |
| `"MSI-Herwig-2026"` | Queries the DNS server from DHCP (Telenet's, at Merelbeke); public DNS can't know LAN names | fails → `state=-2` |

- **`resolveBroker()` succeeded in every case.** The failure came from the next line passing the original string instead of `brokerIp`.
- **With the Pi, that bug was invisible**, because `hostByName()` parses an IP string locally and yields the same 4 bytes.
- **The laptop name is the first host only mDNS can resolve.** `state=-2` is the same code as a refused connection, so it looks like a broker problem.

### Why the TLS path must pass the name, not the IP
- **SNI (Server Name Indication)** is the hostname the client sends in the first, still unencrypted, TLS handshake message. HiveMQ's shared servers use it to choose the certificate and route to the right cluster.
- **The certificate check** verifies the server certificate against that same name.
- **With only an IP, both fail.** In addition, `resolveBroker()` would time out, because mDNS can't resolve internet names.

### Logging and timing
- **Log the resolved IP next to the name**, e.g. `MSI-Herwig-2026 (192.168.0.xx):1883`. That makes a name/IP mix-up visible at once.
- **The 60 s watchdog minimum was dictated by TLS handshakes.** On the plain path, a connect attempt takes up to 2 s of resolve plus the TCP connect. The value is kept for now but is no longer TLS-bound.

---

## 7. Node-RED (laptop)

One broker config node is shared by all MQTT nodes. Open it by double-clicking any MQTT node → pencil next to **Server**.

| Field | Value |
|---|---|
| Server | `localhost` |
| Port | `1883` |
| Use TLS | unticked |
| Client ID | blank (auto), or anything different from the ESP32's |
| Username / Password (Security tab) | `[Node-RED user]` / its password |

Then Update → Deploy.

- **Duplicate client IDs** make the ESP32 and Node-RED kick each other off in a loop.
- **Retained topics don't migrate from HiveMQ.** They reappear once the ESP32 has connected to Mosquitto and published them; it does so on every connect.
- **The `connectedSince` logic compares against `lastBoot`**, so the first retained replay is handled correctly.
- **The ping chain** takes the ESP32 IP from global `espIP`, filled from retained `globe/ipAddress`. It validates the IP and selects the ping flags per OS (`global.get('os').platform()`), so the function node is identical on laptop and Pi.

---

## 8. Remote access via Tailscale

Gives remote access to the test Node-RED dashboard from your own devices, just as for the Pi. The ESP32 is not on the tailnet and doesn't need to be: the ESP32 ↔ Mosquitto ↔ Node-RED chain stays on the LAN.

### Address
- **Tailnet IP:** run `tailscale ip -4` (cmd, no admin) to get the `100.x.y.z` address. The Tailscale app also shows the MagicDNS name.
- **Dashboard:** `http://[laptop 100.x IP or MagicDNS name]:1880/dashboard`

### Firewall (admin cmd)

| Command | Accomplishes |
|---|---|
| `netsh advfirewall firewall add rule name="Node-RED 1880" dir=in action=allow protocol=TCP localport=1880 profile=private` | Lets clients on Private networks, including the tailnet, reach Node-RED. |
| `powershell -Command "Get-NetConnectionProfile"` | Shows the Tailscale adapter's profile. It must be `Private` for the rule above to apply. |
| `powershell -Command "Set-NetConnectionProfile -InterfaceAlias 'Tailscale' -NetworkCategory Private"` | Marks the Tailscale adapter as Private, if needed. Alias as shown by the previous command. |

### Security
- **The test Node-RED has no editor login**, unlike production. This is acceptable because it's reachable only from:
  - Private networks (home LANs); the rule is limited to the Private profile, so it's closed on public networks such as hotel Wi-Fi
  - authenticated devices on your own tailnet
- **No open router ports or port forwarding**, the same as production.
- **Consequence:** every device on the tailnet can open the flow editor, not only the dashboard.
- **Read-only gate:** a Tailscale client arrives from a `100.x` address, not from the LAN, so the local-access gate (`socketIp`) keeps PID control locked, the same as production. Verified 11 Oct 2026.

### Limits
- Only reachable while the laptop is awake and online.
- Works identically at Merelbeke and Vaison.

### Test
Phone with Wi-Fi **off** (mobile data only) and Tailscale connected → open the dashboard URL. With Wi-Fi on, the phone might reach the laptop over the LAN and bypass the tailnet. Verified working 11 Oct 2026.

---

## 9. Testing

Each step proves one more link in the chain. Don't skip ahead.

### Step 0: after a move between locations
Check the network profile first (section 4). It must be `Private`.

### Step 1: broker running
```
sc query mosquitto
```
Expect `RUNNING`, still running a few seconds later. In PowerShell, type `sc.exe`, not `sc`.

### Step 2: local publish/subscribe (two admin cmd windows, Mosquitto folder)
Window 1:
```
mosquitto_sub -h localhost -u spinning_globe -P "[password]" -t test/# -v
```
Window 2:
```
mosquitto_pub -h localhost -u spinning_globe -P "[password]" -t test/hello -m ok
```
Window 1 prints `test/hello ok`. A silent, waiting `mosquitto_sub` means it connected; a failure exits immediately with an error.

### Step 3: authentication active
```
mosquitto_pub -h localhost -u spinning_globe -P wrong -t test/hello -m x
```
This must be refused with `not authorised`. If it's accepted, the broker is still in local-only mode: the config isn't loaded.

### Step 4: from the network (Pi via SSH)
```bash
mosquitto_sub -h MSI-Herwig-2026.local -p 1883 -u spinning_globe -P '[password]' -t 'test/#' -v
```
Publish from the laptop as in step 2; the Pi prints `test/hello ok`. This proves mDNS, firewall, broker and login together. Repeat with Ethernet unplugged to cover Wi-Fi.

If `mosquitto_sub` is missing on the Pi: `sudo apt install mosquitto-clients`.

### Step 5: ESP32
Start a subscriber on the laptop **before** the ESP32 boots:
```
mosquitto_sub -h localhost -u spinning_globe -P "[password]" -t "globe/#" -v
```
Expect, in order:
1. **Serial monitor:** the broker name resolved to the laptop's IP.
2. **Log:** `New connection from [ESP32 IP]`.
3. **Subscriber window:** `globe/...` topics arrive. Retained ones appear immediately on subscribe.

### Step 6: Node-RED
- MQTT nodes show a green **connected** status.
- Log: a connection from `::1` or `127.0.0.1` with `[Node-RED user]`.
- The dashboard shows live data.

---

## 10. The log file

`C:\ProgramData\mosquitto\mosquitto.log`

Read it once (admin cmd):
```
type C:\ProgramData\mosquitto\mosquitto.log
```
Follow it live (admin PowerShell; the one exception to "use cmd"):
```
Get-Content C:\ProgramData\mosquitto\mosquitto.log -Wait -Tail 20
```
On `Access is denied`, apply the log-file permission fix (section 3).

| Log line | Meaning |
|---|---|
| `Opening ipv4 listen socket on port 1883` | Listener active; config loaded |
| `New connection from [IP]` | TCP reached the broker; firewall and network OK |
| `New client connected from [IP] as [client ID] (... u'[user]')` | Login succeeded |
| `Client ... disconnected, not authorised` | Wrong username or password |
| `Unable to open pwfile` | SYSTEM can't read `passwd`; see the permission fix |
| No line at all for the ESP32 | It never reached the broker: firewall, network profile, or name/IP |

The log file existing at all proves the new config was loaded; local-only mode writes no file.

---

## 11. Troubleshooting: symptoms met during setup

| Symptom | Cause | Fix |
|---|---|---|
| `mosquitto_passwd` not recognized (PowerShell) | PowerShell doesn't run executables from the current folder | Use cmd, or prefix `.\` |
| Wrong password still accepted | Config not loaded: local-only mode | Edit `mosquitto.conf`, restart the service |
| `The system cannot find the file specified.` | `<placeholder>` read as a cmd redirection | Use the real value |
| `No connection could be made ... actively refused` | Service not running | `sc query`, then read the log |
| `net start` succeeds, `sc query` shows `STOPPED` | Broker exits right after start | Read the log; usually a permission or config error |
| `Unable to open log file` (foreground run) | Log file owned by SYSTEM | Log-file permission fix |
| `Access is denied` reading the log | Log file owned by SYSTEM | Log-file permission fix |
| `Unable to open pwfile` (in log) | `passwd` readable by the user account only | `icacls ... passwd /grant SYSTEM:R` |
| `mosquitto_sub` hangs silently | Not a fault: connected and waiting | Publish something |
| `ssh` to the Pi hangs | Bitwarden *Enable SSH agent* ticked without keys in Bitwarden | Untick it in Bitwarden settings |
| `Ctrl+V` does nothing in SSH | Classic console passes it to the Pi | Right-click, or use Windows Terminal |
| ESP32 `state=-2` after moving location, worked before | Windows registered the network as new (`[name] 2`) with the `Public` profile, which closes 1883 and mDNS | `Get-NetConnectionProfile`, then `Set-NetConnectionProfile ... -NetworkCategory Private` (section 4) |
| ESP32 `state=-2` right after a firmware change, broker name correct | Name passed to `setServer()`; PubSubClient tried unicast DNS | Pass the resolved `IPAddress` |
| `sc query mosquitto` prints nothing (PowerShell) | `sc` is PowerShell's alias for `Set-Content`; it created a file `query` | Use `sc.exe`; delete the stray `query` file |
| Broker "unreachable" although Mosquitto runs (ESP32) | `MDNS.begin()` failed, so every resolve fails | Check the logged `mDNSsuccess` |
| Dashboard unreachable via Tailscale | Port 1880 blocked, or Tailscale adapter not Private | Node-RED firewall rule and adapter profile (section 8) |
