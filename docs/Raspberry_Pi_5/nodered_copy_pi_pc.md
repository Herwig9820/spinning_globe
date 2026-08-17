# Copying Node-RED between Pi and PC

*Spinning Globe project — 17 August 2026*

| Machine | Broker |
|---|---|
| **Pi** | Mosquitto, local |
| **PC** | HiveMQ, cloud |

Only `flows.json` travels between machines. Credentials never do — each machine
has its own `credentialSecret` (stored separately in Bitwarden), so
`flows_cred.json` is not portable between them.

---

## Pi → PC

### 1. Quit Node-RED on the PC

### 2. Make a Pi snapshot and copy it to the PC

See `…\spinning_globe\docs\Raspberry_Pi_5PI-HTA_backup-restore-cheatsheet`

### 3. Safety backup

In `C:\Users\herwi\.node-red`, back up both `flows.json` and `flows_cred.json`.

### 4. Copy the flows file

From:
```
…\spinning_globe\Raspberry_Pi_5\nr_snapshot\flows\Spinning globe flows
```
To:
```
C:\Users\herwi\.node-red\flows.json
```

> **Notes**
> 1. The flows file naming differs between source and destination.
> 2. Do **not** copy the credentials file.

### 5. Start Node-RED and edit the two machine-specific items

**5a. `IP test and connection` flow → `ping ESP32` exec node**

| | Command | Flags |
|---|---|---|
| Pi | `ping -c 1 -W 1 spinning_globe_mqtt_bridge.local` | `-c` count, `-W` timeout in **seconds** |
| PC | `ping -n 1 -w 1000 spinning_globe_mqtt_bridge.local` | `-n` count, `-w` timeout in **milliseconds** |

**5b. Any MQTT In or Out node → broker config node**

*Connection tab:*

| | Server | Port | TLS |
|---|---|---|---|
| Pi | `localhost` | 1883 | Off |
| PC | `e303fcc2b2f344838220e08b26e702b3.s1.eu.hivemq.cloud` | 8883 | On |

*Security tab:* retype username and password, as set in the slave firmware's
`secrets.h` (`MQTT_USER`, `MQTT_PASS`).

> Credentials are keyed by config node ID. They survive if the broker node
> keeps its ID, but a new or renamed node arrives with **empty** fields — and
> the password box renders as dots either way, so it looks identical.
> Retyping is always safe; assuming it is fine is not.

### 6. Deploy and check

- Console log shows `Connected to broker: mqtts://…`
- No unknown-node warnings (in case the Pi has gained a palette node the PC lacks)

### 7. Restart Node-RED once more

Confirm the broker connects unattended. This is what proves the credentials are
actually stored, rather than only live in memory from the dialog.

---

## PC → Pi

Same procedure, with the two machine-specific edits inverted.
