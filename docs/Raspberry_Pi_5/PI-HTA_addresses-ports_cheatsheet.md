# PI-HTA — Addresses & Ports Reference

---

## Pi IP addresses

| Network | Interface | Address | How set | Notes |
|---------|-----------|---------|---------|-------|
| Tailscale (always works) | `tailscale0` | `100.66.121.78` | Tailscale | Works from anywhere |
| Home 1 LAN | `eth0` (Ethernet) | `192.168.0.119` | Static IP via nmcli (`netplan-eth0` profile) | Home 1 only — primary |
| Home 1 LAN | `wlan0` (WiFi) | `192.168.0.120` | Static IP via nmcli (`homeNet1` profile) | Home 1 only — fallback |
| Home 2 LAN | `wlan0` (WiFi) | `192.168.1.120` | Static DHCP lease (MAC `88:a2:9e:d6:a1:f6`) | Home 2 only — **the only link** |

### MAC addresses
| Interface | MAC |
|-----------|-----|
| `eth0` | `88:a2:9e:d6:a1:f5` |
| `wlan0` | `88:a2:9e:d6:a1:f6` |

> Useful for `arp -a` on Windows: if `.119` or `.120` shows a MAC not in this table,
> another device is using the Pi's address.

### Gateways
| Home | Gateway |
|------|---------|
| Home 1 | `192.168.0.1` |
| Home 2 | `192.168.1.254` |

---

## Services on the Pi

| Service | Port | Local URL | Tailscale URL | Auth |
|---------|------|-----------|---------------|------|
| Home Assistant | 8123 | `http://192.168.x.120:8123` | `http://100.66.121.78:8123` | HA account (herwig) |
| Zigbee2MQTT frontend | 8080 | `http://192.168.x.120:8080` | `http://100.66.121.78:8080` | auth_token |
| Node-RED editor | 1880 | `http://192.168.x.120:1880` | `http://100.66.121.78:1880` | adminAuth |
| Node-RED Dashboard 2 | 1880 | `http://192.168.x.120:1880/dashboard` | `http://100.66.121.78:1880/dashboard` | — |
| Mosquitto MQTT broker | 1883 | `mqtt://localhost:1883` | — | username + password |

> Replace `192.168.x.120` with `192.168.0.120` (home 1) or `192.168.1.120` (home 2)

---

## MQTT users (Mosquitto)

| Username | Used by |
|----------|---------|
| `herwig` | Manual testing, Node-RED |
| `spinning_globe` | Globe project flows |
| `zigbee2mqtt` | Zigbee2MQTT broker connection |
| `homeassistant` | Home Assistant MQTT integration |

---

## SSH access

| Alias | Address | Use |
|-------|---------|-----|
| `ssh pi` | `100.66.121.78` | Via Tailscale — works anywhere |
| `ssh pi-eth`  | `192.168.0.119` | LAN only-ethernet (home 1) |
| `ssh pi-lan1` | `192.168.0.120` | LAN only-WiFi     (home 1) |
| `ssh pi-lan2` | `192.168.1.120` | LAN only-WiFi     (home 2) |

- Key-based auth by default: the PC's key lives in Bitwarden (desktop app must be running and unlocked), the phone's in Termius
- Password login is **deliberately enabled** as a third route — the `herwig` Linux password. See `PI-HTA_SSH-key-management_cheatsheet.md` §5
- `scp` uses same aliases: `scp file.txt pi:~/destination/`

---

## NetworkManager profiles on the Pi

| Profile name | SSID | Home | IP |
|-------------|------|------|----|
| `netplan-eth0` | — (Ethernet) | Home 1 | `192.168.0.119` (static, gateway `192.168.0.1`) |
| `homeNet1`  | `homeNet1`   | Home 1 | `192.168.0.120` (static) |
| `homeNet2`  | `homeNet2`   | Home 2 | `192.168.1.120` (static DHCP lease) |

> Both WiFi networks share the same password by design. Both profiles store it
> (`psk-flags 0`) — essential on a headless Pi, and checked by `pi_healthcheck.sh` section 8.

> **`netplan-eth0`, not `home1-eth`.** The Ethernet profile was earlier documented as
> `home1-eth`; on the Pi it is `netplan-eth0`, stored by NetworkManager as netplan YAML in
> `/etc/netplan/90-NM-75a1216a-….yaml` (file dated 28 Jul 2026, the start of the current
> boot). Settings verified 20 Oct 2026: `manual`, `192.168.0.119/24`, gateway `192.168.0.1`.

> **WiFi watchdog.** After an access-point restart NetworkManager can give up on WiFi for
> good ("no secrets"). `wifi-watchdog.timer` reconnects `wlan0` within 5 minutes, in both
> homes. See `PI-HTA_wifi-watchdog_cheatsheet.md`.

---

## ESP32 (spinning globe)

| Item | Value | Notes |
|------|-------|-------|
| IP | DHCP (dynamic) | Don't rely on it |
| Hostname (mDNS) | `spinning_globe_mqtt_bridge.local` | Use this in Node-RED ping |
| MQTT broker it connects to | `192.168.x.120:1883` | Must match current home LAN |

> ✅ Broker IP is selected automatically by the ESP32 based on which WiFi network
> it connects to — no recompiling needed when moving between homes.
> Defined in firmware as `knownLocations[]`: each entry pairs a WiFi SSID with
> its corresponding MQTT broker IP and port.

---

## Docker

| Item | Value |
|------|-------|
| HA compose file | `/opt/homeassistant/docker-compose.yml` |
| HA config directory | `/opt/homeassistant/config` |
| HA container name | `homeassistant` |
| HA image | `ghcr.io/home-assistant/home-assistant:stable` |

---

Related: `SSH_tailScale-name-resolution_cheatsheet.md` (name resolution, SSH config), `PI-HTA_wifi-watchdog_cheatsheet.md` (WiFi recovery)
