# Honda EU3200i to Victron GX Bridge

ESP32-C6 firmware that connects to a Honda EU3200i generator over Bluetooth LE and presents it to a stock Victron GX device (Cerbo GX or similar, Venus OS) as a Deep Sea Electronics DSE 4620 generator controller over Modbus TCP. The GX then shows the Honda's run state, output power, voltage, current, fuel level, run hours and alerts, and can stop it.

The generator has no remote start. The bridge can only stop it and switch Eco mode on or off. Starting is still done with the pull cord.

Built with plain ESP-IDF and NimBLE. No ESPHome or Arduino.

## Features

- Telemetry from the Honda BT unit: engine running/stopped, Eco state, AC power, voltage, current, fuel level, run hours.
- Honda alerts (ECU, inverter and BT unit frames) mapped to the closest DSE 4620 alarms, so they show up as GX notifications.
- Stop from the GX: a DSE stop command (register 4104/4105, key 35733 with its ones' complement) is translated to the Honda BLE stop command. The stop is only sent when the GX explicitly writes it and the generator is connected and running.
- Shelly Gen2+ emulation (Shelly Plus 2PM profile) so the GX Switch pane gets two switches:
  - `switch:0` "Honda Eco": toggles Eco mode.
  - `switch:1` "Honda Stop": momentary; sends the stop command.
- Web UI on port 80 with Status, Maintenance, Settings and Logs tabs: live status, BLE scan and pairing, WiFi list, maintenance tracker, storage mode, admin password and OTA firmware upload.
- Up to 6 saved WiFi networks with a priority order.
- Maintenance tracker based on the EU3200i manual intervals (hours or calendar, whichever comes first), stored in its own NVS key.
- Event log (last 100 entries) and a raw CAN frame view at `/api/can_debug`.
- Optional Modbus RTU over RS485 (off by default).
- Storage mode (deep sleep) to keep power draw low when the generator is off.

## Hardware

- ESP32-C6 SuperMini (default)
- Seeed Studio XIAO ESP32-C6 (onboard antenna, or external u.FL antenna selected in menuconfig)

The board is powered over USB. Tested with a Honda EU3200i (BT name prefix `EBKJ`). The BLE scan also recognizes the name prefixes `EAMT`, `EEJD`, `EBMC` and `EBJC`, but those models have not been tested, and the command and alert decoding follows the EU3200i.

## Build and flash

Requires ESP-IDF v5.4.

```bash
idf.py set-target esp32c6
idf.py menuconfig      # optional: Honda-Victron Bridge Configuration (board, Modbus, BLE scan)
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

The mdns component is fetched by the component manager on the first build.

Later updates can be uploaded from the web UI (Settings, Firmware OTA Update) using `build/honda_victron_bridge.bin`.

## First setup

1. Power the board. With no saved WiFi network it starts an open access point named `Honda-Victron-Bridge` at `192.168.4.1`. Connect to it and open `http://192.168.4.1/`.
2. In Settings, add the WiFi network the GX is on. This can be a normal network or the GX's own access point (the Cerbo GX AP uses `172.24.24.1`). The bridge joins it and the fallback AP shuts off.
3. Find the bridge's IP address in your router or on the GX. Its DHCP hostname is `honda-bridge`.
4. Pair the generator: turn on the generator's Bluetooth, open Settings, Bluetooth Generator, run Scan BLE, pick the generator, enter its 8-character Bluetooth code and choose Save & Pair. After 2 failed codes the bridge stops retrying so the Honda does not lock out pairing; fix the code and use Update Code & Retry.
5. Change the admin password (see Security).

## Victron GX setup

Both integrations are on stock Venus OS; nothing needs to be installed on the GX.

Modbus (telemetry, alarms, stop from the GX generator controls):

1. Settings, Integrations, Modbus Devices, add the bridge IP address, port 502, unit ID 1.
2. The generator appears in the device list as a genset.

Shelly (Eco and Stop switches):

1. Settings, Integrations, Shelly Devices, add the bridge by IP address if it is not discovered.
2. Open the bridge in that list and enable both channels.
3. "Honda Eco" and "Honda Stop" then appear in the Switch pane.

The Shelly endpoints are not password protected, because the Venus OS Shelly integration does not support Shelly authentication.

### Stopping when the battery is charged

The GX generator start/stop function can stop the generator on battery SoC. The bridge reports the generator as a DSE controller in Auto mode, but the GX only sends its stop when it considers the run to be one it started. Check this on your own setup before relying on it. The Honda Stop switch always works as a manual stop while the generator is running.

## Storage mode and power

Storage mode is on by default. After the bridge has not seen the paired generator for 120 minutes, it turns WiFi off and deep sleeps, waking every 5 minutes for a 6-second BLE-only scan. If the generator is advertising, it boots normally; otherwise it goes back to sleep. It does not sleep while the generator is connected, while a client is on the fallback AP, during OTA, or before a generator or WiFi network is configured.

While asleep the bridge is offline, so the GX drops the genset and the switches until the generator runs again. Turn storage mode off in Settings if you want it reachable all the time. The idle time and wake interval are adjustable there.

Current draw has not been measured and published here.

## Security

- The web UI default login is user `admin`, password `bridge`. It protects all changes (WiFi, pairing, stop, Eco, settings, OTA). Change it under Settings, Admin Password.
- Read-only endpoints (`/api/status`, `/api/events`, `/api/maint`, `/api/can_debug`) and the Shelly endpoints do not require the password. `/api/status` includes the saved WiFi network names and the paired generator's MAC and name, but no passwords.
- The fallback AP is open. It is only up while no saved network is reachable.

## Test

`tools/test_dse_driver.py` runs the DSE register map against Victron's `dbus-modbus-client` DSE driver. It needs Python with pymodbus 2.x and a checkout of `victronenergy/dbus-modbus-client`, found at `../dbus-modbus-client` relative to the repo or set with `DBUS_MODBUS_CLIENT_DIR`.

## Disclaimer

The Honda Bluetooth protocol was reverse engineered and is not documented by Honda. This project is not affiliated with Honda or Victron Energy. Use it at your own risk. Do not rely on it as the only way to stop the generator.
