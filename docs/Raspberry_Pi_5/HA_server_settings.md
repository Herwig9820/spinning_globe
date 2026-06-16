# PI-HTA — Home Assistant Server Settings

Consolidated reference for everything that lives **on the Pi / inside Home Assistant
itself**: devices, zones, people, the presence-detection stack (entities + YAML),
automations, the location-reporting watchdog, script-based control of the Niko
outlet, and operational tooling (Developer Tools, Home Information).

Companion document:
- `HA_companion_app_settings.md` — all Android A36 Companion-app-side settings.

Supersedes (merged into this file):
- `HA_basic_setup_cheatsheet.md` → Part A (server-side)
- `HA_presence_detection_cheatsheet.md` → all server-side parts
- `HA_location_monitoring_automations.md` → all

---

## 0. Access

HA web UI:

| Route | URL |
|---|---|
| LAN (home 1, Belgium) | `http://192.168.0.120:8123` |
| Tailscale (remote) | `http://100.66.121.78:8123` |

SSH aliases, scp flags and the Ethernet IP (`...0.119`, reserved for large
transfers via `pi-eth`) live in the SSH cheatsheet, not here.

---

## 1. Devices

### 1.1 Niko power outlet (Zigbee) — current production device

| Property | Value |
|---|---|
| Device | Niko 170-33505 power outlet |
| Path into HA | Zigbee2MQTT → Mosquitto (MQTT) → HA MQTT integration |
| Pairing route | Joined via Zigbee2MQTT frontend (port 8080), then auto-discovered by HA |
| HA discovery | Enabled via Zigbee2MQTT `homeassistant: enabled: true` |
| Entity ID | `switch.niko_power_outlet_1` (Developer Tools → States, filter `switch`) |
| Dutch entity name | `stopcontact hobbykamer`, alias `lamp hobbykamer` (for HA Assist) |
| Control surface | One custom dashboard with a single Button card |

**Where to find it:** Settings → Devices & Services → MQTT → Niko device, or
Settings → Devices & Services → Devices and filter by name.

**Key principle — no Niko hub needed.** Only the connected switch module + the
Sonoff ZBDongle-E are required. The 552-72xxx connected switch modules (installed
later, Belgium) are mains-powered Zigbee Router devices that fit standard
flush-mounting boxes.

### 1.2 HomeWizard P1 dongle — passive [VERIFY: not in the original cheatsheets]

Integrated and running **passively** — provides energy sensors, no active
automations. Highest-value future candidate noted elsewhere: shifting the
electric hot-water boiler to favourable tariff windows (Belgium prosumententarief).
HA's significance filtering moderates recorder writes from the power sensors, so
no active monitoring is needed. Expand this section if/when an automation is built.

### 1.3 Future Niko connected switch modules (Belgium install)

| Module | Type |
|---|---|
| 552-72101 | Single switch |
| 552-72102 | Double switch |
| 552-72201 | Dimmer |

All are mains-powered Zigbee Routers (they also extend the mesh).

---

## 2. Zones, Areas, Labels

**Zones** (Settings → Areas & Zones → Zones):

| entity_id | Friendly name | Purpose | Notes |
|---|---|---|---|
| `zone.home` | home location Merelbeke | Presence detection, home 1 (Belgium) | Built-in home zone, generated from Home Information (§10). entity_id is permanently `zone.home`. Radius 100–200 m; pin on the actual house; Home Information lat/long must match. |
| `zone.home_vaison` | home Vaison | Presence / high-accuracy trigger, home 2 (France) | User-created zone; entity_id slugified at creation, frozen thereafter. Referenced by the Companion app's "high accuracy only when entering zone" list. Full home-2 *automations* are still deferred — see §4.5. |

> **entity_id vs friendly name:** automations, templates, and the Companion app's
> high-accuracy list all reference the **entity_id** (`zone.home`,
> `zone.home_vaison`), not the friendly name shown in the Zones UI. `zone.home`'s
> entity_id cannot be changed (HA core assumes it). A user zone's entity_id is
> editable via Settings → Devices & Services → Entities → (zone) → settings cog,
> but changing it breaks every reference to the old id, so only do it before
> anything is wired to it.

**Areas** (Settings → Areas & Zones → Areas):
- Optional organisational groupings of devices (e.g. "Living room", "Kitchen").
  Worth populating as more Niko switches are added.

**Labels:**
- Not yet configured. Cross-cutting tagging system (e.g. tag entities "lighting"
  across areas). Optional, useful later for bulk actions.

---

## 3. People

`person.herwig` is the primary presence entity, linked to the single composite
device tracker `device_tracker.a36_combined` (which merges GPS + WiFi — see §4).

**Best practice:** trigger **all** presence automations on `person.herwig`, never
on raw device trackers. The composite/person abstraction is what automation logic
should see; the GPS / WiFi mechanics stay encapsulated underneath.

Settings → People → Herwig → "Select the devices that belong to this person":
- **Include:** `device_tracker.a36_combined`
- **Exclude:** `device_tracker.local_a36_herwig` (raw GPS — already folded into the
  composite, so adding it here would double-count).

---

## 4. Presence detection — combined GPS + WiFi

### 4.1 Architecture

```
            ┌────────────────────────────────────────────┐
            │       HA Companion App on A36 phone         │
            └────────────────────┬───────────────────────┘
                                 │
              ┌──────────────────┴───────────────────┐
              ▼                                       ▼
  device_tracker.local_a36_herwig       sensor.a36_herwig_wi_fi_connection
  (Companion app, GPS-based)            (Companion app, current SSID as string)
              │                                       │
              │                                       ▼
              │                        binary_sensor.a36_on_home_wifi
              │                        (HA template: SSID == 'homeNet1')
              │                                       │
              └──────────────┬────────────────────────┘
                             ▼
              ┌────────────────────────────────┐
              │ device_tracker.a36_combined     │
              │ (Composite tracker, OR-logic)   │
              └────────────────┬────────────────┘
                               ▼
                       ┌───────────────┐
                       │ person.herwig │
                       └───────┬───────┘
                               ▼
                  ← all presence automations
```

### 4.2 Why combined GPS + WiFi (the OR-logic rationale)

Each source alone has a weakness; OR-combined, they complement:

- **GPS alone:** accurate but slow (Android updates roughly every 1–3 min for zone
  enter/exit). Also vulnerable to Android battery optimisation killing the app.
- **WiFi alone:** very fast on arrival (sub-second AP association) but has no
  concept of *where* — only "connected to known SSID = home". Can't express "away"
  beyond "not on home WiFi".
- **Combined (OR):** WiFi gives fast detection on arrival; GPS governs departure
  (waits for actual zone exit, so a brief WiFi drop doesn't false-flag "leaving").

| Scenario | GPS | WiFi | Composite | Why |
|---|---|---|---|---|
| Arriving home | slow (1–3 min) | instant | `home` immediately | WiFi is the fast trigger |
| Leaving home | exits zone after 1–3 min | drops AP immediately | `not_home` only when GPS exits zone | WiFi-off deliberately ignored |
| WiFi off at home | still home | off | `home` | GPS keeps composite anchored |
| Phone reboots / app killed | possibly stale | stale | last state held | Watchdog (§6) catches prolonged staleness |

### 4.3 Components

#### 4.3.1 WiFi binary sensor (HA template)

In `/opt/homeassistant/config/configuration.yaml`:

```yaml
template:
  - binary_sensor:
      - name: "A36 on home WiFi"
        state: >
          {{ states('sensor.a36_herwig_wi_fi_connection') == 'homeNet1' }}
```

Result: `binary_sensor.a36_on_home_wifi` — `on` when the phone is on `homeNet1`,
`off` otherwise. Restart HA after editing, then verify in Developer Tools → States.

> The upstream sensor `sensor.a36_herwig_wi_fi_connection` is created by the
> Companion app's WiFi Connection sensor — see `HA_companion_app_settings.md` §2.3.
> Note the `wi_fi` underscore spelling.

#### 4.3.2 Composite Device Tracker (HACS — pnbruckner)

Settings → Devices & Services → + Add Integration → "Composite".

| Setup field | Value |
|---|---|
| Name | `A36 combined` |
| Entities to track | `device_tracker.local_a36_herwig` **and** `binary_sensor.a36_on_home_wifi` |
| Composite entity picture | none |
| Entities for which "all states should be used" | **none — leave empty** |
| Require movement | OFF |
| Show unknown speed as zero | OFF |

**Critical — the "all states used" option must NOT include the WiFi binary sensor.**
It controls how the composite reacts to a non-GPS source going `off`:

| WiFi sensor in "all states used"? | WiFi `on` | WiFi `off` |
|---|---|---|
| **Not selected (correct)** | drives composite → `home` immediately | ignored — GPS keeps deciding |
| Selected (wrong) | drives composite → `home` immediately | drives composite → `not_home` immediately (brittle) |

Selecting it would let a momentary WiFi drop at home (router reboot, phone sleeping)
falsely flip the composite to `not_home` and fire a spurious "leaving home". The
empty default preserves the asymmetric OR-logic that is the entire point.

Result: `device_tracker.a36_combined`.

#### 4.3.3 Person entity

See §3. `person.herwig` consumes only `device_tracker.a36_combined`.

### 4.4 Behaviour summary

| Situation | `…on_home_wifi` | `…a36_combined` | `person.herwig` |
|---|---|---|---|
| At home, WiFi on | `on` | `home` (fast) | `home` |
| At home, WiFi off (e.g. garden) | `off` | `home` (GPS holds it) | `home` |
| Leaving, on cellular | `off` | `home` → `not_home` on zone exit | `home` → `not_home` |
| Returning, WiFi connects | `off` → `on` | `not_home` → `home` (immediate) | `not_home` → `home` |
| Phone off / app killed | frozen | frozen | frozen |

### 4.5 Multi-home consideration (home-2 automations deferred)

The `zone.home_vaison` zone exists (§2) and is used by the Companion app's
high-accuracy trigger, but **full home-2 presence automations remain deferred**.
When built:

- The composite tracker's state automatically becomes the zone's friendly name
  when GPS is inside it — per-zone automations trigger on `person.herwig` changing
  to `home` (Belgium), the Vaison zone (France), `not_home` (travelling), etc.
- A second template binary sensor for `homeNet2` is optional. **Do NOT add it to
  the composite tracker** — the composite reads *any* tracked binary sensor `on`
  as "the home zone", which would falsely tag home-2 presence as home-1. Use a
  home-2 binary sensor *directly* in home-2 automations, bypassing the
  composite/person abstraction for that home.

### 4.6 Tests

| # | Description | Status |
|---|---|---|
| 1 | In-house: WiFi off at home → composite stays `home`, no false "leaving" | PASSED |
| 2 | Real-world: leaving → composite `not_home` within 1–3 min of zone exit | PASSED (high-accuracy gating, see Companion §2.2) |
| 3 | Real-world: returning → composite `home` within seconds of WiFi reconnect | PASSED |

> Tests 2 and 3 were TBC in the original presence cheatsheet; they pass now that
> high-accuracy mode is gated to zone proximity / car Bluetooth.

---

## 5. Automations

### 5.1 Presence (zone) automations

| Name | Trigger type | Entity | Zone | Event |
|---|---|---|---|---|
| coming home | Zone (under "Time and location") | `person.herwig` | `zone.home` | Enter |
| leaving home | Zone (under "Time and location") | `person.herwig` | `zone.home` | Leave |

**Critical — the trigger type MUST be Zone, NOT Geolocation:**
- **Zone** trigger = fires when a person / device tracker enters or leaves a zone
  (what you want).
- **Geolocation** trigger = fires when entities from a geolocation *integration*
  (earthquakes, weather alerts) enter a zone — wrong tool, never fires for your
  phone. This was the original bug.

**A Zone trigger is bound to one specific zone — entering a *different* zone does
not fire it.** Worth understanding the mechanism, even though there's no current
use for it:

- "coming home" is bound to `zone.home`. If the phone enters `zone.home_vaison`
  instead, the trigger does **not** fire — `zone.home_vaison` is a different zone
  entity, so it doesn't match the `zone.home` Enter trigger.
- What does happen on entering `zone.home_vaison`: high-accuracy mode activates
  (Vaison is in the phone's trigger list), the geofence fires a location update,
  and `person.herwig`'s state becomes the Vaison zone's friendly name — **not**
  `home`. So even a `state == 'home'` check wouldn't match either.
- The phone's high-accuracy **zone list** (which includes both `zone.home` and
  `zone.home_vaison`) only governs *when the phone spends battery on precise GPS*.
  It does **not** decide which automation fires — that's set entirely by each
  automation's own zone field. The two are independent.
- To *make* "coming home" also fire at Vaison (insight only — don't actually do
  this): add a **second Zone trigger** to the same automation — `person.herwig`,
  zone `zone.home_vaison`, event Enter. One Zone trigger holds a single zone, but
  an automation can have several triggers (OR'd together). The correct approach
  for a real home-2 arrival action is a *separate* automation, not overloading
  "coming home" — see §4.5.

<div style="color:#555555">

> **⎯ Conceptual note: replicating this on a second, independent HA instance (e.g. a Pi at Vaison) ⎯**
>
> *A separate Pi at Vaison is a separate HA instance — entities never cross between
> instances. The clean approach is to **duplicate this whole pattern locally on each
> Pi**, not to share anything at the HA layer:*
>
> *- Each instance has its **own `zone.home`** (from its own Home Information — so on
>   the Vaison Pi, Vaison **is** `zone.home`, not `zone.home_vaison`), its own WiFi
>   template binary sensor (matching that site's SSID, e.g. `homeNet2`), its own
>   composite tracker (same GPS-OR-WiFi logic), its own `person.herwig`, and the same
>   coming/leaving-home Zone automations on that person.*
> *- The Vaison automations therefore trigger on **that instance's** `zone.home` — the
>   `zone.home_vaison` entity only exists on the home-1 Pi, where Vaison is a secondary
>   zone.*
>
> *Companion app side: add a **second server** (☰ → Companion App → Servers). It needs
> its own Tailscale IP; the internal LAN IP need not differ from home 1 (separate
> networks, SSID-based routing, never on both at once), but the second server entry
> must list its own SSID (`homeNet2`) so the app knows when to use its internal URL vs
> Tailscale.*
>
> *The one piece that is **not** per-instance is **high-accuracy tracking** — it's a
> single phone-side setting shared across all connected servers. Its "only when
> entering zone" list just needs a zone sitting at each physical location (today
> `zone.home_vaison` covers the Vaison spot), and the Companion app fans every location
> fix out to **all** connected servers — so both instances receive the high-accuracy
> updates during those windows.*
>
> *Net: identical architecture, duplicated locally per Pi, with the phone's
> high-accuracy config as the shared layer underneath both. Conceptual only — not
> currently implemented.*

</div>

### 5.2 Webhook automations (Tasker / external triggers)

| Name | Trigger | Action |
|---|---|---|
| Niko On | Webhook, ID `niko_on`, methods POST + PUT | Turn on Niko outlet |
| Niko Off | Webhook, ID `niko_off`, methods POST + PUT | Turn off Niko outlet |

**Critical webhook setting** (caused a long debug session):
- **"Only accessible from the local network"** must be **UNCHECKED** to allow
  Tailscale (remote) requests.
- Even when it *appeared* unchecked, HA silently blocked remote requests until the
  box was toggled **on → save → off → save** to force re-apply. If remote webhooks
  fail with HA logging *"Received remote request for local webhook"*, re-toggle.
- Where to find it: open the automation → click the webhook trigger → gear/settings
  icon on the trigger card → popup with GET/HEAD/POST/PUT checkboxes and, at the
  bottom, "Only accessible from the local network".

### 5.3 Entrance-light automation (planned, Belgium)

Design (not yet implemented): zone entry after dark → outlet on → auto-off after
5 min unless manually overridden. Approach: `wait_for_trigger` +
`continue_on_timeout` + `mode: single`. Open question: behaviour if the outlet is
already on upon arrival.

---

## 6. Location-reporting watchdog

Two automations + one helper that detect when the phone stops reporting location
and notify **once per transition** (no flooding).

**Catches** the "catastrophic" class: phone off, app crashed, server unreachable,
location permission revoked, tracker silent for any reason.
**Does not catch** fast transient blips (< 60 min), e.g. brief Tailscale drops
while away — a finer-grained Tailscale watchdog is on the roadmap (§6.5).

### 6.1 Components

| Component | Entity ID | Purpose |
|---|---|---|
| Helper (input_boolean) | `input_boolean.location_reporting_stale` | State machine: `off` = healthy, `on` = stale |
| Automation 1 | `Location reporting going stale` | Fires once when phone silent 60+ min |
| Automation 2 | `Location reporting recovered` | Fires once when phone resumes |
| Notify channel | `notify.mobile_app_a36_herwig` | Android push |

### 6.2 Watched entity

`device_tracker.local_a36_herwig` — the raw Companion-app tracker (one entity per
phone, regardless of server URL routing). The trigger watches its `last_reported`
metadata attribute, which ticks on every update **regardless of state change**.

### 6.3 Automation 1 — going stale

- **Trigger (Template):**
  ```jinja
  {{ (now() - states.device_tracker.local_a36_herwig.last_reported) > timedelta(minutes=60) }}
  ```
- **Condition:** `input_boolean.location_reporting_stale` is `off` (ensures single
  notification).
- **Actions (in order):**
  1. `input_boolean.turn_on` → `input_boolean.location_reporting_stale`
  2. `notify.mobile_app_a36_herwig`
     - Title: `HA: location reporting stale`
     - Message: `⚠️ Phone location reporting has gone stale (no update in 60+ min). May need server re-add in HA Companion.`

### 6.4 Automation 2 — recovered

- **Trigger (Template):**
  ```jinja
  {{ (now() - states.device_tracker.local_a36_herwig.last_reported) < timedelta(minutes=15) }}
  ```
- **Condition:** `input_boolean.location_reporting_stale` is `on`.
- **Actions (in order):**
  1. `input_boolean.turn_off` → `input_boolean.location_reporting_stale`
  2. `notify.mobile_app_a36_herwig`
     - Title: `HA: location reporting recovered`
     - Message: `✅ Phone location reporting has resumed.`

### 6.5 Recovery procedure when the alert fires

When "going stale" arrives:

1. Open HA Companion App on the phone.
2. Settings → Companion app → **Servers**.
3. Tap the server entry.
4. **Delete** the server.
5. **Add server** →
   - URL: `http://100.66.121.78:8123` (Tailscale — works from anywhere, including
     re-adding while away).
   - Name: your chosen label.
   - Log in.
6. Accept the "less secure / allow cleartext" prompt (Tailscale encrypts transport).
7. Re-configure server settings:
   - **Internal Connection URL:** `http://192.168.0.120:8123`
   - **Home Network SSIDs:** `homeNet1`
8. Verify reporting resumes (Settings → Companion app → Troubleshooting →
   Location tracking).
9. The "recovered" notification should arrive within 15 min.

> ⚠ Native HA action widgets bound to the old server may need rebinding after the
> re-add (the server gets a new internal ID). This is one reason the Tasker
> webhook widgets are the established remote-control workaround — see
> `HA_companion_app_settings.md`.

### 6.6 Test (passed)

1. Disabled Companion → Manage sensors → Background location.
2. Waited ~60 min → "going stale" arrived, helper → `on`.
3. Re-enabled Background location.
4. Within ~15 min → "recovered" arrived, helper → `off`.
   Both transitions clean, single notification each.

### 6.7 Future improvements (deferred)

- **Layer 2 — Tailscale watchdog:** Node-RED ping to the phone's Tailscale IP
  every 5 min, same state-machine pattern. Catches Tailscale issues earlier than
  Layer 1's 60-min window. Build only if a **third** incident occurs.
- **Email fallback:** add SMTP notification for cases where push delivery itself
  fails.
- **Persistent HA banner:** add `notify.persistent_notification` for at-desk
  visibility inside HA.

---

## 7. Controlling the Niko outlet from a script (on the Pi)

Two methods. The distinction is **which protocol the caller can speak**, not where
it physically sits.

### 7.1 MQTT publish (canonical) — TESTED, WORKING

Talks **directly to Mosquitto**, bypassing HA entirely.

```bash
#!/bin/bash
source ~/scripts/lamp-common.sh
require_online
mosquitto_pub "${MOSQ_ARGS[@]}" -t "${TOPIC_BASE}/set" -m '{"state":"ON"}'
```

(The "off" variant publishes `'{"state":"OFF"}'`.) Broker host, credentials,
`TOPIC_BASE` and the `require_online` helper live in `~/scripts/lamp-common.sh`.

Why this is cleanest:
- **Fewest hops:** script → Mosquitto → Zigbee2MQTT → device.
- **No dependency on HA / automations.** Unaffected by edits to `niko_on` or the
  webhook "local network only" checkbox.
- **Honest failure:** if `mosquitto_pub` fails, it's a real failure.
- **Correct architectural layer:** controlling a Zigbee device is exactly what the
  MQTT layer is for.

### 7.2 Webhook + curl (HTTP-only fallback) — NOT YET TESTED

Use only when the caller cannot reach the broker and is limited to HTTP
(e.g. Tasker on the phone). Goes **through HA**: curl → HA webhook → `niko_on`
automation → HA MQTT integration → Mosquitto → device.

```bash
#!/usr/bin/env bash
# niko_webhook.sh — switch the Niko outlet via HA webhook (HTTP-only fallback)
# Usage: ./niko_webhook.sh on | off

set -euo pipefail

# Choose one:
#   HA_HOST="192.168.0.120:8123"     # LAN (home 1)
#   HA_HOST="100.66.121.78:8123"     # Tailscale (remote)
HA_HOST="100.66.121.78:8123"

case "${1:-}" in
  on)  WEBHOOK="niko_on"  ;;
  off) WEBHOOK="niko_off" ;;
  *)   echo "Usage: $0 on|off" >&2; exit 1 ;;
esac

curl -fsS -X POST "http://${HA_HOST}/api/webhook/${WEBHOOK}" \
  && echo "Sent: ${WEBHOOK}" \
  || { echo "Failed to reach HA at ${HA_HOST}" >&2; exit 1; }
```

Caveats specific to the webhook method:
- `curl -X POST` is correct; a plain GET (or browser) returns **HTTP 405 Method Not
  Allowed** — expected, not a setup error.
- HA returns **HTTP 200 even for a non-existent webhook ID** (deliberate, to stop
  attackers probing valid IDs). So a 200 / curl success does **not** prove the
  automation fired — confirm via the outlet state or the automation trace. A key
  reason MQTT (§7.1) is preferred where possible.

**Rule of thumb:** caller can reach Mosquitto (port 1883) — localhost, LAN, or
Tailscale → §7.1 (MQTT). Caller is HTTP-only and can't reach the broker (phone via
Tasker) → §7.2 (webhook).

---

## 8. configuration.yaml — consolidated YAML

Everything currently hand-written in `/opt/homeassistant/config/configuration.yaml`.
Automations live in the UI / `automations.yaml`; the watchdog templates are shown
in §6 in their automation context.

```yaml
# --- Presence: WiFi template binary sensor (§4.3.1) ---
template:
  - binary_sensor:
      - name: "A36 on home WiFi"
        state: >
          {{ states('sensor.a36_herwig_wi_fi_connection') == 'homeNet1' }}
```

Edit via SSH (`sudo nano`) or SCP download → Notepad++ → re-upload. Restart HA
after any change, then verify in Developer Tools → States.

---

## 9. Developer Tools

Settings → Developer Tools. Tabs: **YAML, States, Actions, Template, Events,
Statistics, Assist** (labels vary by version).

Most useful — **States:**
- Filter box to search entities (e.g. `device_tracker`).
- Shows each entity's current state and attributes.
- Key entities for geofencing:
  - `person.herwig` — top level; what automations trigger on.
  - `device_tracker.a36_combined` — composite of GPS + WiFi.
  - `device_tracker.local_a36_herwig` — raw Companion GPS, feeds composite.
  - `binary_sensor.a36_on_home_wifi` — template, `on` when on `homeNet1`.
  - `sensor.a36_herwig_wi_fi_connection` — current SSID as string (filter `a36` or
    `wi_fi`, **not** `wifi`).
- Tracker states: `home`, `not_home`, `<zone name>`, `unknown`, `unavailable`.
  `unknown` / `unavailable` = no recent location report; zone triggers cannot fire
  from these.

---

## 10. Home Information

Settings → System → Home Information holds home location (lat/long), unit system,
time zone, currency, country. The home location here **must match the Home zone**
(§2). Currently set to the Belgium first home (Merelbeke).

---

## 11. Regression checklist (system-level integration test)

Run after **any** phone or HA change. Verification is mostly server-side here;
items 3–4 confirm the phone↔server path end-to-end.

1. Developer Tools → States → `person.herwig` shows `home` when home (not `unknown`).
2. Developer Tools → States → `binary_sensor.a36_on_home_wifi` is `on` on `homeNet1`.
3. Location tracking screen shows successful "sent" on WiFi **and** off-WiFi
   (Tailscale).
4. Tasker widgets switch the outlet on/off — on WiFi **and** with WiFi off
   (Tailscale).
5. The two presence automations still use a **Zone** trigger on `person.herwig`
   (not Geolocation, not a raw device tracker).
6. The two webhook automations still have "Only accessible from local network"
   **unchecked** (re-toggle if remote requests fail — §5.2).

---

## 12. Key gotchas (consolidated)

- **Zone vs Geolocation trigger:** Geolocation fires only on earthquake/weather
  feed entities; presence needs a **Zone** trigger (§5.1).
- **WiFi sensor name:** `sensor.a36_herwig_wi_fi_connection` — `wi_fi` underscore,
  not `wifi`. Filtering on `wifi` finds nothing.
- **Composite tracker custom repo:** not in the default HACS registry; added as a
  custom repository (`https://github.com/pnbruckner/ha-composite-tracker`, type
  Integration).
- **"All states used" trap:** must stay empty for the WiFi sensor, or a momentary
  WiFi drop falsely flips the composite to `not_home` (§4.3.2).
- **Webhook "local network only" silent block:** toggle on→save→off→save to
  re-apply (§5.2).
- **Webhook returns HTTP 200 for non-existent IDs:** success ≠ automation fired;
  confirm via outlet state / trace (§7.2).
- **Server auth drift:** if tracking repeatedly goes stale, delete and re-add the
  server (§6.5); rebind native action widgets afterwards.
- **Phone presence is not safety-grade:** never use phone-only presence as the sole
  input for safety-critical automations (e.g. heating) — silent "stuck home"
  failure risk.
