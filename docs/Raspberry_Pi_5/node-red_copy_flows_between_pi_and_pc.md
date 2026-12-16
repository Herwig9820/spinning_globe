# Copying Node-RED flows between Pi and PC

*Spinning Globe project — revised 6 December 2026*

| Machine | Host | Broker |
|---|---|---|
| **Pi** | `pi-hta` (home 1, permanent) | Mosquitto, local |
| **PC** | `msi-herwig-2026` (dev, test rig) | Mosquitto, local |

> 📋 **HiveMQ is no longer used** (its free tier ended). Both machines now run their
> own Mosquitto with the same connection settings — see "After copying" below.

---

## What travels, what doesn't

| File | Travels? | Why |
|---|---|---|
| `Spinning globe flows.json` | **yes** | the flows themselves |
| `Spinning globe flows_cred.json` | **no** | encrypted with each machine's own `credentialSecret` |
| `settings.js` | **no** | machine-specific by design — this is what keeps the flows portable |

Both machines use the **same flows filename**, set via `flowFile` in `settings.js`.
Node-RED derives the credentials filename from it, so the `_cred` file must
always match the flows file name.

---

## One-time setup (both machines)

Already done on both — verify only if something behaves oddly.

In `settings.js`:

```javascript
flowFile: "Spinning globe flows.json",

credentialSecret: "<from Bitwarden — different per machine>",

contextStorage: {
    default: { module: "localfilesystem" },
},

functionGlobalContext: {
    os: require('os')
},
```

`os` is what lets the `build ping command` function node choose Linux or Windows
`ping` flags automatically. Without it that node throws and the ping never runs.

---

## Before copying, either direction

1. **Deploy on the source machine.** The flows file on disk is only written on
   deploy — undeployed edits are not in it.
2. **Stop Node-RED on the destination.** It holds flows in memory and rewrites
   the file on every deploy; copying underneath a running instance loses work.

> Do **not** use `.Spinning globe flows.json.backup` as a safety copy —
> Node-RED overwrites that file itself on every deploy. Make your own,
> under your own name.

---

## Pi → PC

**On the Pi** — copy to a space-free name first, to avoid quoting problems:

```bash
cp '/home/herwig/.node-red/Spinning globe flows.json' ~/flows_export.json
```

**On the PC** (PowerShell):

```powershell
scp herwig@pi-hta:~/flows_export.json "C:\Users\herwi\.node-red\flows_new.json"
```

Then, with Node-RED stopped:

```powershell
cd "$env:USERPROFILE\.node-red"
copy "Spinning globe flows.json" "flows_pc_backup.json"
move /Y flows_new.json "Spinning globe flows.json"
node-red
```

---

## PC → Pi

**On the PC** (PowerShell):

```powershell
scp "C:\Users\herwi\.node-red\Spinning globe flows.json" herwig@pi-hta:~/flows_new.json
```

**On the Pi:**

```bash
node-red-stop
cp '/home/herwig/.node-red/Spinning globe flows.json' '/home/herwig/.node-red/flows_pi_backup.json'
mv ~/flows_new.json '/home/herwig/.node-red/Spinning globe flows.json'
node-red-start
```

`node-red-start` also tails the log, so the startup block appears directly.
Ctrl+C leaves the tail without stopping the service.

---

## After copying — check the broker credentials

Open any MQTT In or Out node → pencil beside **Server** → broker config node.

*Connection tab:* identical on both machines since HiveMQ was dropped — travels
with the flows, no edit needed.

| | Server | Port | TLS |
|---|---|---|---|
| Pi | `localhost` | 1883 | Off |
| PC | `localhost` | 1883 | Off |

*Security tab:* verify username and password, as set in the slave firmware's
`secrets.h` (`MQTT_USER`, `MQTT_PASS`). They must also exist as a user on **that
machine's** Mosquitto — the Pi and the PC each have their own broker and their own
user list.

> Credentials are keyed by config node ID. They survive if the broker node keeps
> its ID, but a new or renamed node arrives with **empty** fields — and the
> password box renders as dots either way, so it looks identical.
> Retyping is always safe; assuming it is fine is not.

Then **Deploy**.

The `ping ESP32` exec node needs **no** edit — Command is `ping`, *Append
msg.payload* is ticked, and the function node ahead of it supplies the flags
for the platform it finds itself on.

---

## Verify

1. Startup log shows the correct flows filename, and **not**
   `Creating new flow file` — that would mean the name doesn't match
   `flowFile` and Node-RED has started empty.
2. `Connected to broker: …` appears without intervention.
3. No unknown-node warnings (a palette node present on one machine but not the other).
4. Context sidebar → Global → refresh: `espIP` holds the ESP32's address,
   arriving from the retained `globe/ipAddress` topic.
5. Restart Node-RED once more and confirm the broker still connects
   unattended — this is what proves the credentials are stored on disk
   rather than only live in memory from the dialog.
6. **Ping chain** (only meaningful when Node-RED and the ESP32 are on the same
   LAN): the guard grants access within ~10 s and the dashboard controls enable.

---

## A note on quoting

The flows filename contains spaces, so every shell command touching it needs
quoting. Unquoted, the shell splits it into three arguments:

```bash
rm .Spinning globe flows.json.backup     # tries to remove three files
rm '.Spinning globe flows.json.backup'   # correct
```

The `ls -la` listing shows such names in quotes — those are added by `ls` for
readability and are not part of the filename.

For `scp`, a remote path with spaces is processed by **two** shells — the local
one and the remote one — so it needs nested quoting. Copying to a space-free
temporary name first, as above, avoids the problem entirely.
