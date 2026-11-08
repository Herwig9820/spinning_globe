# Pi configuration snapshot

Snapshot of the Raspberry Pi 5 configuration.

This is documentation, not deployment. Files here are static records:
copies of config files, command output, and setup notes. They are not
synced from the live Pi automatically.

To restore on a new Pi:
1. Install Pi OS (full image) on USB SSD
2. Apply settings from system_info.txt and network_config.txt
3. Install services per apt_packages.txt
4. Apply Mosquitto config from mosquitto/ (mosquitto.conf + conf.d/*.conf)
5. Restore Node-RED flows from nodered/Spinning globe flows.json
6. Install zigbee2mqtt (config + coordinator_backup.json from zigbee2mqtt/)
7. Install the WiFi watchdog from wifi-watchdog/
   (see PI-HTA_wifi-watchdog_cheatsheet.md §5.2)
8. (Optional) Re-run all the gotchas to remind yourself which broke last time

For restoring single files onto a running Pi, use the restore map in
PI-HTA_backup-restore-cheatsheet.md, Part 2 Scenario 1.
