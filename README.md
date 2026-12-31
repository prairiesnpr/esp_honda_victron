# Honda EU3200i to Victron GX Bridge

ESP32-C6 firmware that connects to a Honda EU3200i generator over Bluetooth LE and exposes it to a stock Victron GX device (Cerbo GX or similar running Venus OS) over WiFi.

It shows up on the GX as a generator over Modbus TCP (live power, voltage, current, fuel level, run hours, alerts, and stop control) and as two Shelly switches in the Switch pane (**Honda Eco** and **Honda Stop**).

Thanks to https://github.com/ksanislo/honda_generator for documenting the Honda protocol.

## Features

- **Live generator telemetry on the GX:** run state, Eco mode, AC power, voltage, current, fuel level, run hours, and alerts.
- **Remote stop & Eco mode:** stop the generator from the GX Genset controls or Switch pane, and toggle Eco mode from the Switch pane.
- **Built-in web UI:** live status, BLE scan and pairing, WiFi setup (up to 6 saved networks in priority order), maintenance tracker (EU3200i manual intervals), storage mode settings, event log, and OTA firmware updates.
- **Storage mode (deep sleep):** turns WiFi off after 2 hours without seeing the generator and wakes periodically for a brief BLE scan so it draws minimal power.

## Screenshots

<img src="docs/images/gx-generator.png" width="720" alt="GX overview showing the Generator tile Running, Manually started, with the Autostart toggle and Manual Stop button">

*GX overview: the Honda running, shown as a generator with the Autostart toggle and **Manual Stop** button.*

<img src="docs/images/gx-switches.png" width="720" alt="GX Switch pane with the EU3200i Honda Eco toggle and Honda Stop button">

*GX Switch pane: **Honda Eco** toggle and **Honda Stop** button on the EU3200i card.*

<img src="docs/images/gx-fuel-tank.png" width="720" alt="GX Tanks view showing the Fuel tank level">

*GX Tanks view: the generator fuel level reported as **Fuel tank**.*

<img src="docs/images/gx-devices.png" width="720" alt="GX Settings, Devices list showing the EU3200i Running at 29 W and Fuel tank (26)">

*GX **Settings → Devices**: the EU3200i genset (Running, 29 W) and its **Fuel tank** listed alongside the other devices.*

<img src="docs/images/gx-genset-device.png" width="720" alt="GX EU3200i genset device page showing run time, control status, genset status, and AC Phase L1 127 V, 0.4 A, 29 W">

*GX **EU3200i** genset page: run time, control and genset status, error codes, and live AC voltage, current, and power.*

## Hardware

- ESP32-C6 SuperMini (default)

Powered over USB. Tested with a Honda EU3200i (`EBKJ`).

## Build and flash

Built with ESP-IDF v5.4.

ESP32-C6 (WiFi only):

```bash
idf.py set-target esp32c6
idf.py build
idf.py -p <port> flash
```

ESP32-S3 (defaults to USB NIC / CDC-ECM; `idf.py menuconfig` -> Honda-Victron Bridge Configuration -> Network transport to switch to WiFi):

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p <port> flash
```

When switching targets, run `idf.py fullclean` first (or delete `sdkconfig`) so the target-specific defaults apply.

Status LED (compile-time, `idf.py menuconfig` -> Honda-Victron Bridge Configuration):

| Target / board | LED type | GPIO | Notes |
| --- | --- | --- | --- |
| ESP32-C6 SuperMini | Plain GPIO, active high | 8 | unchanged |
| Seeed XIAO ESP32-C6 | Plain GPIO, active low | 15 | unchanged |
| Waveshare ESP32-S3 Mini | WS2812 RGB, RGB order | 21 | default on S3 |
| Generic ESP32-S3 SuperMini | WS2812 (often GRB) | 48 | set `CONFIG_BRIDGE_LED_GPIO=48` and GRB order |

Symbols: `BRIDGE_LED_TYPE` (plain GPIO or WS2812), `BRIDGE_LED_GPIO`, `BRIDGE_LED_ACTIVE_LOW` (plain GPIO only), `BRIDGE_LED_WS2812_ORDER` (RGB or GRB). The LED lights (dim green on WS2812) while the bridge is connected to the Honda. If red and green look swapped on a WS2812, flip the color order.

The web UI header shows the running firmware: git commit, build date/time, OTA partition, chip and transport.

## Setup and usage

### 1. Connect the bridge to WiFi
1. Power the ESP32 over USB.
2. On first boot (or whenever no saved network is reachable), it starts an open WiFi network named `Honda-Victron-Bridge`. Connect to it and open `http://192.168.4.1/`.
3. Under **Settings**, add the WiFi network your GX is on — either your normal WiFi or the Cerbo GX's built-in WiFi access point.
4. Change the default admin password (`admin` / `bridge`) under **Settings**.

### 2. Pair the generator (Bluetooth)
1. Start the generator, you have 30 seconds to pair the device.
2. Open the bridge web UI → **Settings → Bluetooth Generator**, tap **Scan BLE**, pick your generator, enter its 8-character Bluetooth code, and save. 

3. To remove the saved generator, use **Settings → Bluetooth Generator → Forget generator**. This clears the generator, its Bluetooth code, and all BLE bonds, then restarts the bridge.

### 3. Add to the Victron GX
Both integrations are built into stock Venus OS; nothing needs to be installed on the GX.
1. **Shelly:** Go to **Settings → Integrations → Shelly Devices** (tap **Refresh** if needed). The bridge should auto-discover and display its IP address. Enable both channels so **Honda Eco** and **Honda Stop** appear in the Switch pane.
2. **Modbus:** Take that IP address from Shelly Devices and add it under **Settings → Integrations → Modbus Devices** (port `502`, unit ID `1`). The generator will then appear under **Settings → Devices → Genset**.

### 4. Everyday use
- Pull-start the generator normally — the bridge connects over Bluetooth automatically (immediately if awake, or within 5 minutes when waking from Storage Mode).
- Monitor output, fuel level, run hours, and alerts on the GX touchscreen or VRM.
- Use the GX **Switch pane** to toggle **Honda Eco** or tap **Honda Stop** (always works while the generator is running).
- **GX stop quirk:** Because the EU3200i has no remote start, the GX's built-in **Generator** stop control (and auto-stop on battery SoC / timer) only activates if Venus OS thinks it started the run. Toggling **Manual start** on the GX (or having auto-start active) won't start the engine, but it enables the GX shutoff so you can stop it from the GX Generator screen or let it auto-stop when charged.
- **GX overview after a pull-start:** If the generator is started outside the GX, **Devices → Genset** shows it running, but the main overview can show it as stopped. The overview reads the Venus OS generator start/stop service, whose state reflects whether the GX itself requested the run. This is related to the GX stop quirk above; the generator can still be running normally.
- **Low fuel and maintenance alerts:** Low fuel and maintenance due are shown in the bridge web UI, but they are intentionally not forwarded to the GX as generator alarms. Victron's generator start/stop treats any active generator warning or error as a remote fault and stops controlling start/stop, which can block auto-stop when the battery reaches its charge target. For low-fuel alerts, set a VRM alarm rule on the generator **Fuel tank** level instead.

## Storage mode and power

Storage mode is enabled by default on WiFi builds and off by default on USB NIC builds, because deep sleep drops the USB link and the genset disappears from the GX until the bridge wakes. When enabled, after 2 hours without seeing the paired generator, the bridge turns WiFi off and enters deep sleep, waking every 5 minutes for a quick BLE scan. When the generator turns on, the bridge wakes and reconnects automatically.

While asleep the bridge is offline on the GX until the generator runs again. You can disable storage mode or adjust the timers under **Settings**.

## Security

- Web UI default login is `admin` / `bridge` (protects all changes, stop/Eco controls, and OTA). Change it under **Settings → Admin Password**.
- The Shelly endpoints are unauthenticated since Venus OS does not support Shelly authentication.
- The fallback setup AP is open and only runs when no saved WiFi network is reachable.

## Disclaimer

This was a heavily vibecoded project, it's tested and works on my setup, your results may vary.