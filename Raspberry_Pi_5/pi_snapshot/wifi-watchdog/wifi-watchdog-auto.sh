#!/bin/bash
# Run automatically every 5 min by wifi-watchdog.timer - not meant to be run by hand.
# Re-activate wlan0 if NetworkManager has given up on it
# (e.g. "no secrets" failure after a router reboot - see 18 Oct 2026 incident).
state=$(nmcli -t -f DEVICE,STATE dev | awk -F: '$1=="wlan0"{print $2}')
if [ "$state" = "disconnected" ]; then
    logger -t wifi-watchdog "wlan0 disconnected - asking NetworkManager to reconnect"
    nmcli device connect wlan0 >/dev/null 2>&1 || logger -t wifi-watchdog "reconnect attempt failed - will retry"
fi
