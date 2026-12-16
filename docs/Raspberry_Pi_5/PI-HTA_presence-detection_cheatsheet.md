# PI-HTA — Presence detection cheatsheet

*Home 1 (Belgium) — how HA knows Herwig is home. Created 7 December 2026.*

---

## 1. The chain

```
PHONE (Companion app)                  HOME ASSISTANT
─────────────────────                  ──────────────
[1] High accuracy       ┐
[2] Zone geofence       ├─ position ──► device_tracker.local_a36_herwig ──┐
[3] Background location ┘                                                 │
                                                                          ├─► device_tracker.a36_combined
[4] WiFi connection ───── SSID ─────► sensor.a36_herwig_wi_fi_connection  │                │
                                        │                                 │                ▼
                                        ▼                                 │          person.herwig
                                       binary_sensor.a36_on_home_wifi ────┘                │
                                                                                           ▼
                                                                             automations (driveway light)
```

- Sources [1], [2] and [3] all deliver a **position** and end up in the same GPS tracker.
- Source [4] delivers **no position**, only the name of the connected WiFi network.
- The **composite tracker** updates whenever one of its inputs updates. The GPS tracker can
  make it "home" **and** "away"; the home-WiFi binary sensor only makes it "home" — its
  `off` is ignored (default `all_states: false`, because a GPS input is present). On
  arrival: whichever says "home" first wins. On leaving: only the GPS tracker counts.
- **`person.herwig`** has one tracker linked to it: the composite tracker. Automations use
  the person.

---

## 2. Where a position comes from

The HA app never measures a position itself. **Every position comes from Android** — more
precisely from Google Play Services' *fused location* service, which combines GPS, WiFi
scans (nearby networks, no connection needed), mobile network towers and the motion
sensors.

The three location sources differ only in **what the app asks Android for**:

| | The app asks Android… | Who decides *when* a position arrives |
|---|---|---|
| [1] High accuracy | "Give me a precise position every 5 s, continuously." | **The app** — it sets the interval; Android keeps GPS on and delivers a fix every few seconds |
| [2] Zone geofence | No stream of positions. Only: "Wake me up when the phone crosses this circle." | **Android** — it watches the boundary in the background; on a crossing it wakes the app, which then sends one position to HA |
| [3] Background location | "Give me a position now and then — battery first." | **Android** — it delivers at a moment of its own choosing, combining requests from all apps to save power, often in batches |

Embedded analogy: [1] is **polling** at a fixed rate, [2] is an **interrupt** on a boundary
crossing, [3] is **low-priority polling** where the scheduler decides.

---

## 3. The four sources

| | Source | Triggered by | Typical rate / delay | Power | Arrives in HA as |
|---|---|---|---|---|---|
| [1] | **High accuracy** | The app's request for a continuous precise stream — only while switched on (see §4, Settings) | Every ~5–7 s (observed ~7 s) | High (GPS permanently on) | GPS tracker |
| [2] | **Zone geofence** | Android detecting a crossing of a zone boundary | Near-instant when GPS is already active (car); about a minute or so on foot | Very low | GPS tracker |
| [3] | **Background location** | Android, at a moment of its own choosing | Typically every 1–3 min | Low | GPS tracker |
| [4] | **WiFi connection** | Android reporting that the phone connected to a WiFi network | The moment the connection is made — on arrival usually the **last** of the four (in range → scan → connect → IP address). Counts for **arriving only** (see §1) | None extra | WiFi sensor → template binary sensor |

---

## 4. Settings

### In the Companion app (phone)

Settings → Companion app → Manage sensors:

| Sensor / setting | Value | Why |
|---|---|---|
| Background location | on | Source [3] |
| Location zone | **on** | Source [2] — and required for the zone condition of high accuracy |
| High accuracy mode | on | Source [1] |
| — Bluetooth condition | car Bluetooth | Switches [1] on when the car connects |
| — Zone trigger range | 300 m | Switches [1] on in a 300 m band around the zone |
| — Combine conditions | **off** = Bluetooth **OR** zone band | Either condition is enough |
| — Update interval | 5 s | Rate of [1] |
| Wi-Fi connection | on | Source [4] |

High accuracy with a zone trigger range: **on** when entering the 300 m band, **off** again
when entering the zone itself (and the reverse when leaving).

Location history (diagnosis, see §6): Settings → Companion app → Troubleshooting →
Location tracking → **enabled**.

### In Home Assistant

| Entity | Role |
|---|---|
| `device_tracker.local_a36_herwig` | GPS tracker — sources [1], [2], [3] |
| `sensor.a36_herwig_wi_fi_connection` | Name of the connected WiFi — source [4] (note the `wi_fi` spelling) |
| `binary_sensor.a36_on_home_wifi` | Template: `on` when the WiFi sensor equals `homeNet1` |
| `device_tracker.a36_combined` | Composite tracker (HACS `ha-composite-tracker`) — inputs: GPS tracker + home-WiFi binary sensor |
| `person.herwig` | Linked to the composite tracker only |

---

## 5. Arriving and leaving

### Arriving — observed 7 Dec 2026, by car

App location history:

| Time | App log | Meaning |
|---|---|---|
| 7:55 → 8:02 | High accuracy updates every ~7 s | [1] active the whole drive (car Bluetooth) |
| 8:02 | Zone entered | [2] fired; [1] switches off (entering the zone) |
| 8:05 | Background location | Only [3] remains |

HA Activity: at **8:02:33** GPS tracker → Home, composite tracker → Home, `person.herwig`
→ Home, driveway light automation triggered — one chain, same second. Home WiFi ([4])
connected later.

### Arriving on foot

No car Bluetooth, so [1] depends on the 300 m band. Entering that band is itself a geofence
crossing, detected at low power — so [1] switches on with some delay. The 300 m is the
margin for that delay: about 4 minutes of walking. If [1] is on by the time you reach the
zone, the arrival is as fast as by car; if not, [2] at low power does it, a little later.
[4] comes in at the door. *Walking test still to do.*

### Leaving

High accuracy can't speed up its own trigger: on foot it only switches on **after** the
geofence has detected the exit — and that detection runs at low power.

| Leaving… | What detects it | Speed |
|---|---|---|
| by car | Car Bluetooth switches [1] on *before* you move → [2] fed with fresh GPS | Seconds |
| on foot | [2] at low power (cell towers, WiFi scans, motion); [1] follows only afterwards | A minute or two |

[4] doesn't help here: losing the home WiFi is ignored by the composite tracker (§1).
This only matters for automations that react to leaving.

---

## 6. Diagnosing an arrival

Two logs, matched on time:

1. **HA** → sidebar → **Activity** (formerly "Logbook") → time range + entities
   `person.herwig`, `device_tracker.local_a36_herwig`, `binary_sensor.a36_on_home_wifi`.
   Note the exact time of **A36 Herwig → Home**.
   Alternative: sidebar → **History** — same entities as timelines, one above the other.
2. **Phone** → Settings → Companion app → Troubleshooting → Location tracking. Keeps 48 h.
   Each update shows its **source** and **result** ("Sent", or skipped with a reason).
   If the list shows only minutes, tap an entry for its details. The **Sent** entry at the HA time from step 1 is the
   source that made you home.

| HA shows first | Source |
|---|---|
| A36 Herwig → Home, app log has a high-accuracy entry at that second | [1] |
| A36 Herwig → Home, app log has "zone entered" at that second | [2] |
| A36 Herwig → Home, app log has "Background location" at that second | [3] |
| A36 on home wifi → On, before the GPS tracker | [4] |

---

Related: `PI-HTA_addresses-ports_cheatsheet.md` (HA URLs).
