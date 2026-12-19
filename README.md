# Honda EU3200i to Victron GX Bridge

ESP32-C6 firmware that connects to a Honda EU3200i generator over Bluetooth LE and exposes it to a stock Victron GX device (Cerbo GX or similar running Venus OS) over WiFi — no GX mods or scripts required.

It shows up on the GX as a generator over Modbus TCP (live power, voltage, current, fuel level, run hours, alerts, and stop control) and as two Shelly switches in the Switch pane (**Honda Eco** and **Honda Stop**).

The EU3200i has no remote start, so starting is still done with the pull cord. The bridge can monitor the generator, toggle Eco mode, and stop it.

Thanks to https://github.com/ksanislo/honda_generator for documenting the Honda protocol.

## Features

- **Live generator telemetry on the GX:** run state, Eco mode, AC power, voltage, current, fuel level, run hours, and alerts.
- **Remote stop & Eco mode:** stop the generator from the GX Genset controls or Switch pane, and toggle Eco mode from the Switch pane.
- **Built-in web UI:** live status, BLE scan and pairing, WiFi setup (up to 6 saved networks in priority order), maintenance tracker (EU3200i manual intervals), storage mode settings, event log, and OTA firmware updates.
- **Storage mode (deep sleep):** turns WiFi off after 2 hours without seeing the generator and wakes periodically for a brief BLE scan so it draws minimal power in an RV or off-grid setup.
- **Optional Modbus RTU over RS485** (off by default).

## Screenshots

![GX Generator tile showing Stopped, the Autostart toggle, and the Manual Start button](docs/images/gx-generator.png)
*GX Generator tile: the Honda appears as a generator with the Autostart toggle and Manual Start button.*

![GX Switch pane with the EU3200i Honda Eco toggle and Honda Stop button](docs/images/gx-switches.png)
*GX Switch pane: **Honda Eco** toggle and **Honda Stop** button on the EU3200i card.*

![GX Tanks view showing the Fuel tank level](docs/images/gx-fuel-tank.png)
*GX Tanks view: the generator fuel level reported as **Fuel tank**.*

## Hardware

- ESP32-C6 SuperMini (default)
- Seeed Studio XIAO ESP32-C6 (onboard or external u.FL antenna, selectable in `menuconfig`)

Powered over USB. Tested with a Honda EU3200i (`EBKJ`). Other Honda Bluetooth models (`EAMT`, `EEJD`, `EBMC`, `EBJC`) are recognized in the BLE scan, though untested.

## Build and flash

Built with plain ESP-IDF v5.4 (no ESPHome or Arduino).

```bash
idf.py set-target esp32c6
idf.py menuconfig      # optional: Honda-Victron Bridge Configuration
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

Later firmware updates can be uploaded from the web UI under **Settings → Firmware OTA Update** using `build/honda_victron_bridge.bin`.

## Setup and usage

### 1. Connect the bridge to WiFi
1. Power the ESP32 over USB (in an RV/camper, you can plug it straight into the Cerbo GX's power-only USB port).
2. On first boot (or whenever no saved network is reachable), it starts an open WiFi network named `Honda-Victron-Bridge`. Connect with your phone or laptop and open `http://192.168.4.1/`.
3. Under **Settings**, add the WiFi network your GX is on — either your normal WiFi or the Cerbo GX's built-in WiFi access point. You can save up to 6 networks in priority order. Once connected, the setup AP turns off.
4. Change the default admin password (`admin` / `bridge`) under **Settings**.

### 2. Pair the generator (Bluetooth)
1. Turn on the generator (or its Bluetooth) so it is advertising.
2. Open the bridge web UI → **Settings → Bluetooth Generator**, tap **Scan BLE**, pick your generator, enter its 8-character Bluetooth code, and save. (It stops after 2 failed attempts so the generator doesn't lock out pairing.)

### 3. Add to the Victron GX
Both integrations are built into stock Venus OS; nothing needs to be installed on the GX.
1. **Shelly first (easiest way to get the IP):** Go to **Settings → Integrations → Shelly Devices** (tap **Refresh** if needed). The bridge should auto-discover and display its IP address. Enable both channels so **Honda Eco** and **Honda Stop** appear in the Switch pane.
2. **Modbus second:** Take that IP address from Shelly Devices and add it under **Settings → Integrations → Modbus Devices** (port `502`, unit ID `1`). The generator will then appear under **Settings → Devices → Genset**.

### 4. Everyday use
- Pull-start the generator normally — the bridge connects over Bluetooth automatically (immediately if awake, or within 5 minutes when waking from Storage Mode).
- Monitor output, fuel level, run hours, and alerts on the GX touchscreen or VRM.
- Use the GX **Switch pane** to toggle **Honda Eco** or tap **Honda Stop** (always works while the generator is running).
- **GX stop quirk:** Because the EU3200i has no remote start, the GX's built-in **Generator** stop control (and auto-stop on battery SoC / timer) only activates if Venus OS thinks it started the run. Toggling **Manual start** on the GX (or having auto-start active) won't start the engine, but it enables the GX shutoff so you can stop it from the GX Generator screen or let it auto-stop when charged.

## Storage mode and power

Storage mode is enabled by default. After 2 hours without seeing the paired generator, the bridge turns WiFi off and enters deep sleep, waking every 5 minutes for a quick BLE scan. When the generator turns on, the bridge wakes and reconnects automatically.

While asleep the bridge is offline on the GX until the generator runs again. You can disable storage mode or adjust the timers under **Settings**.

## Security

- Web UI default login is `admin` / `bridge` (protects all changes, stop/Eco controls, and OTA). Change it under **Settings → Admin Password**.
- The Shelly endpoints are unauthenticated because Venus OS does not support Shelly authentication.
- The fallback setup AP is open and only runs when no saved WiFi network is reachable.

## Disclaimer

The Honda Bluetooth protocol is reverse-engineered and not documented by Honda. This project is not affiliated with Honda or Victron Energy. Use at your own risk, and do not rely on it as the only way to stop the generator.
