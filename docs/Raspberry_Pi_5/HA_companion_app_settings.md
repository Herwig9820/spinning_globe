# PI-HTA — Home Assistant Companion App Settings (Android A36)

Consolidated reference for everything that lives **on the phone / inside the HA
Android Companion App**: server configuration, location & WiFi sensors, update
behaviour, and the Android-level settings the app depends on.

Companion document:
- `HA_server_settings.md` — everything server-side (devices, presence entities,
  YAML, automations, watchdog). The system-level **regression checklist** lives
  there (§11).

Supersedes (merged into this file):
- `HA_basic_setup_cheatsheet.md` → Part B (Companion app)
- `HA_presence_detection_cheatsheet.md` → the WiFi Connection sensor (phone-side)

Menu route abbreviated as: **☰ → Companion App → …** ("Companion App" is HA's own
term for the Android app).

---

## 1. Server configuration (single-server architecture)

One server configured (☰ → Companion App → Servers). The internal/external URL
mechanism switches home vs away automatically based on the SSID list.

| Setting | Value |
|---|---|
| Name | your choice (e.g. "Home") |
| Home Assistant URL | `http://100.66.121.78:8123` (Tailscale — external, used off the listed SSIDs) |
| Internal Connection URL | `http://192.168.0.120:8123` (LAN, wlan0 — used on listed SSIDs) |
| Home network SSIDs | `homeNet1` |
| VPN connection | OFF (Tailscale URL used directly) |
| Ethernet connected | OFF |
| Remote connection security level | less secure |
| Remotely control app & device | ON |
| Persistent connection | ALWAYS ON |

**Why the WiFi IP (`…0.120`) for Internal URL, not Ethernet (`…0.119`):** the WiFi
IP keeps working if the Pi is ever moved to a room without Ethernet. Speed
difference is negligible for the app's small JSON payloads. The Ethernet IP is
reserved for large `scp` transfers (`pi-eth` alias, SSH cheatsheet).

**Why ONE server *for a single HA instance*:** an older setup used two server
entries (LAN + Tailscale) both pointing at the **same** Pi. Consolidated to one
because the internal/external URL pattern already handles home-vs-away on its own,
and two parallel entries for one instance let their auth state drift, causing
"tracking went stale".

> This is *not* an argument against multiple servers in general. Two server entries
> are exactly right when they point at **two physically separate HA instances** —
> e.g. a Pi in each home (home 1 + a future Pi at Vaison). The rule is: one server
> entry **per instance**, not multiple entries per instance. See
> `HA_server_settings.md` §5.1 (conceptual note before §5.2) for the two-Pi setup.

**Practical notes:**
- After any server URL change, **force-stop and reopen the app** so it picks the
  right URL for the current SSID.
- Security level "less secure" is required because the URLs are plain HTTP, not
  HTTPS. Fine here — Tailscale encrypts the remote transport; LAN runs inside the
  home network.

**Symptom → cause (connectivity):**

| Symptom | Likely cause / fix |
|---|---|
| "failed to send", on cellular / away | Tailscale down on phone, or HA URL isn't the Tailscale IP |
| "failed to send", on home WiFi | SSID missing from Home Network list, or Internal URL wrong |
| Tracking repeatedly goes stale | Auth state stuck — delete and re-add the server (`HA_server_settings.md` §6.5) |

---

## 2. Sensors

☰ → Companion App → Manage sensors.

### 2.1 Geolocation (Geocoded Location) sensor

> **Naming clarification:** this sensor *does* report your current location — its
> state is a human-readable address reverse-geocoded from your GPS coordinates
> (e.g. "Rue Principale, Vaison-la-Romaine"), with the coordinates in its attributes.
> What it does **not** do is track **zone membership** — it doesn't decide whether
> you're inside `zone.home` or `zone.home_vaison`. That presence/zone logic is
> handled entirely by the **Location Sensors** group (§2.2): the `device_tracker`
> entity plus Android geofencing. So this sensor is informational (a readable
> position/address); it does not drive zone enter/leave.

| Setting | Value |
|---|---|
| Enable sensor | ON |
| Update interval | 1 minute |
| Minimum accuracy | 200 m |
| **Update sensor with location sensors** | **OFF** |

**Why "Update sensor with location sensors" = OFF:** when ON, the geocoded address
would refresh on *every* location update from the Location Sensors group. With
high-accuracy mode active and 5 s updates near a zone, that would fire reverse
geocoding constantly for no benefit. OFF means it only refreshes on its own
schedule (the ~15 min background sensor cycle). You don't consume this sensor
anywhere, so OFF is doubly correct.

### 2.2 Location Sensors — the core group

This umbrella contains **three independent sub-sensors**, each using a different OS
mechanism: **Background Location**, **Location Zone**, and **Single Accurate
Location**. Current configuration:

| Setting | Value | Notes |
|---|---|---|
| Background location | enabled | Reports position when app not in foreground — essential |
| High accuracy mode | **ON** | Now gated (see below) — not running all day |
| High accuracy mode when connected to BT services | car Bluetooth | Activates HA mode while driving |
| High accuracy mode only when entering zone | `zone.home`, `zone.home_vaison` | Activates HA mode near these zones |
| High accuracy mode trigger range for zone | 300 m | How close to a zone before HA mode kicks in |
| High accuracy mode update interval | 5 s | GPS cadence while HA mode is active |
| HA mode only when in zone **AND** BT connected (combination switch) | **OFF** | Keeps the two conditions as **OR**, not AND |
| Minimum accuracy (Background) | 200 m | Max error radius accepted (see semantics below) |
| Location sent | exact | Sends GPS coordinates (vs "zone name only") |
| Location zone | enabled | Drives zone enter/leave via Android geofencing |
| Location zone — minimum accuracy | 400 m | Deliberately loose (see below) |
| Single accurate location | enabled | One-shot precise fix on demand |
| Single accurate location — include in sensor update | **OFF** | Battery — don't fire proactively |

#### High accuracy mode — why it's now ON (and why that's fine)

The originals kept high accuracy **OFF** because continuous 5 s GPS drains the
battery. It's now **ON but gated**, which is what made "coming/leaving home" reliable
without the battery cost:

- **"Only when entering zone" (300 m trigger range)** restricts high accuracy to
  when you're within 300 m of `zone.home` or `zone.home_vaison`. Away from any zone,
  high accuracy is dormant.
- **"When connected to BT services" (car Bluetooth)** additionally activates it
  while driving.
- **Combination switch OFF = OR logic.** High accuracy turns on when *(near a
  listed zone)* **OR** *(connected to car BT)*. If this switch were ON it would be
  **AND** — high accuracy only near a zone *and* on car BT simultaneously — far too
  restrictive. OFF is correct.

Net effect: 5 s GPS only runs during the windows that matter (approaching home, or
driving), giving fast, precise zone transitions while keeping drain bounded.

#### Minimum accuracy — what the number means

"Minimum accuracy" is really a **maximum error-radius filter**: a fix is accepted
only if its reported accuracy is at or below this many metres. **Smaller number =
stricter filter.**

- **Background = 200 m:** a moderate filter for periodic reporting.
- **Location Zone = 400 m (looser, deliberate):** on arrival you're often indoors
  with a poor GPS fix. A *stricter* value here would silently discard the
  zone-entry event. The looser 400 m lets the entry event through so "coming home"
  still fires.

#### Location Zone — why enabled alongside Background

Not redundant — complementary. Background Location polls periodically; Location
Zone registers your HA zones as **OS-level geofences** (Android allows up to 100)
and fires a dedicated enter/exit event the moment you cross a boundary, without
waiting for the next background poll. This is what makes zone transitions prompt.

#### Single Accurate Location — what it's for

A quality-of-service fallback. It's used only when an incoming fix **fails the
accuracy criteria**, or when triggered by a notification command or a Tasker
**intent**. In those cases it blocks for one accurate fix before sending.

- **"Include in sensor update" = OFF:** when ON, it would proactively fire a full
  accurate fix on *every* ~15 min sensor cycle — a documented battery-drain trap.
  OFF means it only fires reactively (poor accuracy, or external command). Correct.

### 2.3 WiFi Connection sensor — required for presence

| Setting | Value |
|---|---|
| WiFi Connection | enabled |
| Resulting HA entity | `sensor.a36_herwig_wi_fi_connection` (`wi_fi` underscore, **not** `wifi`) |
| State | currently-connected SSID, e.g. `homeNet1` |

Feeds the HA template binary sensor `binary_sensor.a36_on_home_wifi`
(`HA_server_settings.md` §4.3.1). Requires Android location permission set to
**Allow all the time + precise** (Android needs location permission to read the
SSID) — see §4.

---

## 3. Update-frequency behaviour (what the logs mean)

Watched via ☰ → Companion App → Troubleshooting → Location tracking.

- **Every ~3 min:** a check runs. If position hasn't changed → logged as
  **"duplicate"**, not sent. Normal and harmless.
- **Every ~15 min:** a full update is **"sent"** regardless of duplication.
- **"failed to send"** is misleadingly named — often just "not sent because
  duplicate", or an attempt to an unreachable URL. Not necessarily a real failure.
- Note: while **high-accuracy mode is active** (near a zone or on car BT), updates
  arrive every 5 s rather than on the periodic cadence above.

---

## 4. Other phone-side settings (not in HA, not in any Pi snapshot)

These live in **Android / the app** and must be reconfigured manually on a new
phone or app reinstall — no backup captures them.

| Setting | Location on phone | Required value | Why |
|---|---|---|---|
| Battery optimization | Settings → Apps → Home Assistant → Battery | **Unrestricted** | Android kills background location otherwise |
| Location permission | Settings → Apps → Home Assistant → Permissions → Location | **Allow all the time** + precise | "Only while using" breaks background reporting AND blocks SSID reading |
| Background data | Settings → Apps → Home Assistant → Mobile data | Allow background data | Needed for reporting off-WiFi |
| Sleeping apps | Settings → Battery → Background usage limits | Tailscale removed from "Sleeping apps" (HA app couldn't be added on this device — Samsung quirk, appears harmless) | Sleeping apps lose background connectivity |
| Persistent connection | ☰ → Companion App → Servers → (server) | ALWAYS ON | Keeps a live connection for notifications/background |
| Default digital assistant | Settings → Apps → Default apps → Digital assistant app | Tasker (for voice control via Tasker actions) | — |

---

## 5. Remote control & known issues

- **Native HA action-button widgets fail on the Tailscale server** ("Unable to send
  action"). *Background:* the Companion app can place Android home-screen widgets
  that fire a Home Assistant action/script directly through the app's connection to
  a chosen server — the native "Action button" widget type. When that widget is
  bound to the **Tailscale (remote) server**, tapping it returns "Unable to send
  action" — it doesn't work reliably over the remote connection. Established
  workaround: instead of native widgets, use **Tasker webhook widgets** (home-screen
  Task Shortcuts for LAN and Tailscale) that call the `niko_on` / `niko_off` HA
  webhooks over HTTP — these work both on WiFi and remotely. See
  `HA_server_settings.md` §5.2 (webhook automations) and §7.2 (the curl script).
- After a server delete/re-add, native action widgets may need rebinding (new
  internal server ID) — another reason the Tasker webhook route is preferred for
  remote control.
- Wake-word voice on the Android Companion app is a known unresolved bug; typed HA
  Assist works in Dutch. Voice control is parked pending platform maturity or an
  ESP32 voice satellite at the Belgium install.

---

## 6. Regression checklist

The system-level integration checklist (phone ↔ server) lives in
`HA_server_settings.md` §11. Run it after any phone or HA change.
