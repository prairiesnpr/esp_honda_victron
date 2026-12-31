# Honda EU3200i to Victron GX Bridge

ESP32 firmware that connects to a Honda EU3200i generator over Bluetooth LE and exposes it to a stock Victron GX device (Cerbo GX or similar running Venus OS).

**Both the ESP32-S3 (USB NIC) and ESP32-C6 (WiFi) builds work.** This firmware has been tested with a Honda EU3200i.

The bridge shows up on the GX as a generator over Modbus TCP (live power, voltage, current, fuel level, run hours, alerts, and stop control) and as two Shelly switches in the Switch pane (**Honda Eco** and **Honda Stop**).

Thanks to https://github.com/ksanislo/honda_generator for documenting the Honda protocol.

## Quick install (already-flashed board)

1. **Connect the bridge.**
   - **ESP32-S3 USB NIC:** Plug it into a GX USB port using a data-capable USB cable and the board's native USB connector. The web UI is at `http://172.25.25.1/`. This address is on the GX's USB network; if your computer can't reach it, forward the port through SSH to the GX (`ssh -L 8080:172.25.25.1:80 root@<gx-address>`) and open `http://localhost:8080/`.
   - **ESP32-C6 or other WiFi build:** Power the board over USB. Connect to its open WiFi network `Honda-Victron-Bridge` and open `http://192.168.4.1/`. Under **Settings**, add the WiFi network your GX is on (your normal WiFi or the Cerbo GX's built-in WiFi access point). After the bridge joins, open its new IP address, shown under the GX's **Shelly Devices**.
2. Log in with `admin` / `bridge` and change the password under **Settings → Admin Password**.
3. **Pair the generator.** Start the generator, and pair within 30 seconds: in the bridge web UI, go to **Settings → Bluetooth Generator**, tap **Scan BLE**, pick your generator, enter the 8-character Bluetooth code from its sticker, and tap **Save & Pair**. Leaving the code blank saves `00000000`.
4. **Add the bridge to the GX.** Both integrations are built into stock Venus OS.
   - **Shelly:** Go to **Settings → Integrations → Shelly Devices** (tap **Refresh** if needed). For the USB NIC, add `172.25.25.1` as a manual Shelly IP if it isn't discovered automatically. Enable both channels so **Honda Eco** and **Honda Stop** appear in the Switch pane.
   - **Modbus:** Add the same IP address (`172.25.25.1` for USB, or the bridge's WiFi IP) under **Settings → Integrations → Modbus Devices** (port `502`, unit ID `1`). The generator appears under **Settings → Devices → Genset**.

Later firmware updates can be uploaded through the web UI's **Firmware OTA Update** card, using an image built for the same chip.

### If pairing fails

If pairing fails, especially after moving to another board or restoring a saved configuration, go to **Settings → Bluetooth Generator → Forget generator** and confirm. This clears the saved generator, its Bluetooth code, and all Bluetooth bonds, then restarts the bridge. Restart the generator and, within 30 seconds, scan for it again and tap **Save & Pair** using the code printed on the generator's sticker. Don't leave the code blank unless your generator uses `00000000`.

## Choosing a board

The **ESP32-S3 with USB NIC is preferred**:

- A single USB cable to the GX powers the board and carries data. No WiFi setup or WiFi credentials are needed, and the bridge never starts a setup access point.
- The wired link doesn't depend on the vehicle or trailer WiFi, so WiFi dropouts don't interrupt generator data or control.
- The address is fixed: the bridge is `172.25.25.1` and assigns the GX `172.25.25.2`. Add `172.25.25.1` as a manual Shelly IP on the GX. The USB link doesn't change the GX's default route or DNS.
- It supports storage sleep, which puts the bridge into deep sleep when the generator hasn't been seen and wakes periodically to check for it.

The USB NIC requires a GX running Venus OS with USB CDC-ECM support (the Linux `cdc_ether` driver), as on the Cerbo GX. No additional GX software is needed.

Use the **ESP32-C6** if the GX has no free USB port or you want to place the bridge away from the GX, closer to the generator. It uses WiFi to reach the GX. The ESP32-S3 can also be configured to use WiFi.

| Board | Build target | Default connection |
| --- | --- | --- |
| Waveshare ESP32-S3 Mini (ESP32-S3-Zero) | `esp32s3` | USB NIC (CDC-ECM) |
| ESP32-C6 SuperMini | `esp32c6` | WiFi |
| Seeed Studio XIAO ESP32-C6 | `esp32c6` | WiFi; select this board in menuconfig |

## Build and flash

Install plain [ESP-IDF v5.4](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32s3/get-started/index.html) and activate its environment. All boards need at least 4 MB flash.

**ESP32-S3 (preferred, USB NIC):**

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p <port> flash
```

**ESP32-C6 (WiFi):**

```bash
idf.py set-target esp32c6
idf.py build
idf.py -p <port> flash
```

Both targets use the common `sdkconfig.defaults`, followed by the target-specific `sdkconfig.defaults.esp32s3` (USB NIC, Waveshare ESP32-S3 Mini) or `sdkconfig.defaults.esp32c6` (WiFi only, ESP32-C6 SuperMini). These defaults apply when `sdkconfig` is first created. `idf.py set-target` resets `sdkconfig`, so use it whenever you switch targets or want to reapply the defaults.

For optional settings, run `idf.py menuconfig` between setting the target and building, then open **Honda-Victron Bridge Configuration**. See [ESP-IDF: build system](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32s3/api-guides/build-system.html) and [project configuration](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32s3/api-reference/kconfig.html).

- **Network transport to the Victron GX:** ESP32-S3 defaults to **USB NIC (CDC-ECM USB Ethernet to the Cerbo)** and can be switched to **WiFi**. ESP32-C6 supports WiFi only.
- **Target Board:** choose **Waveshare ESP32-S3 Mini (ESP32-S3-Zero)**, **ESP32-C6 SuperMini**, or **Seeed Studio XIAO ESP32-C6**. The XIAO uses its onboard ceramic antenna by default; enable **XIAO ESP32-C6: Use external u.FL antenna** if needed.

### Status LED

The LED settings are compiled into the firmware and are in the same menuconfig menu.

| Board | LED type | GPIO |
| --- | --- | --- |
| Waveshare ESP32-S3 Mini | WS2812 RGB, RGB order | 21 |
| Generic ESP32-S3 SuperMini | WS2812 (often GRB) | 48 (set manually) |
| ESP32-C6 SuperMini | Plain GPIO, active high | 8 |
| Seeed Studio XIAO ESP32-C6 | Plain GPIO, active low | 15 |

Settings are **Status LED type**, **Status LED GPIO**, **Plain GPIO LED is active low**, and **WS2812 color byte order**. After switching a C6 build to the XIAO, check that the LED GPIO is 15 and active low is enabled. A generic S3 SuperMini needs its GPIO changed to 48 and usually GRB order. The LED lights (dim green on WS2812) while the bridge is connected to the generator. If red and green look swapped on a WS2812, flip the color order.

On the ESP32-S3, USB NIC uses the native USB pins GPIO19/20, so avoid those pins for other uses. Its serial console is UART0; the ESP32-C6 console is USB Serial/JTAG.

The web UI header shows the running firmware: git commit, build date/time, OTA partition, chip and transport.

## Features

- **Live generator telemetry on the GX:** run state, Eco mode, AC power, voltage, current, fuel level, run hours, and alerts.
- **Remote stop & Eco mode:** stop the generator from the GX Genset controls or Switch pane, and toggle Eco mode from the Switch pane.
- **Built-in web UI:** live status, BLE scan and pairing, WiFi setup for WiFi builds (up to 6 saved networks in priority order), maintenance tracker (EU3200i manual intervals), storage mode settings, event log, and OTA firmware updates.
- **Storage mode (deep sleep):** enters deep sleep after 2 hours without seeing the generator and wakes periodically for a brief BLE scan so it draws minimal power.

## Everyday use

- Pull-start the generator normally — the bridge connects over Bluetooth automatically (immediately if awake, or within 5 minutes when waking from Storage Mode).
- Monitor output, fuel level, run hours, and alerts on the GX touchscreen or VRM.
- Use the GX **Switch pane** to toggle **Honda Eco** or tap **Honda Stop** (always works while the generator is running).
- **GX stop quirk:** Because the EU3200i has no remote start, the GX's built-in **Generator** stop control (and auto-stop on battery SoC / timer) only activates if Venus OS thinks it started the run. Toggling **Manual start** on the GX (or having auto-start active) won't start the engine, but it enables the GX shutoff so you can stop it from the GX Generator screen or let it auto-stop when charged.
- **GX overview after a pull-start:** If the generator is started outside the GX, **Devices → Genset** shows it running, but the main overview can show it as stopped. The overview reads the Venus OS generator start/stop service, whose state reflects whether the GX itself requested the run. This is related to the GX stop quirk above; the generator can still be running normally.
- **Low fuel and maintenance alerts:** Low fuel and maintenance due are shown in the bridge web UI, but they are intentionally not forwarded to the GX as generator alarms. Victron's generator start/stop treats any active generator warning or error as a remote fault and stops controlling start/stop, which can block auto-stop when the battery reaches its charge target. For low-fuel alerts, set a VRM alarm rule on the generator **Fuel tank** level instead.

## Storage mode and power

Storage mode is supported by both USB NIC and WiFi builds. It is enabled by default on WiFi builds and off by default on USB NIC builds, because deep sleep drops the USB link and the genset disappears from the GX until the bridge wakes. When enabled, after 2 hours without seeing the paired generator, the bridge enters deep sleep, waking every 5 minutes for a quick BLE scan. When the generator turns on, the bridge wakes and reconnects automatically.

While asleep the bridge is offline on the GX until the generator runs again. Enable or disable storage mode and adjust the timers under **Settings → Storage Mode (Deep Sleep)**.

## Security

- Web UI default login is `admin` / `bridge` (protects all changes, stop/Eco controls, and OTA). Change it under **Settings → Admin Password**.
- The Shelly endpoints are unauthenticated since Venus OS does not support Shelly authentication. On USB NIC builds, Shelly switch control is accepted only from the USB subnet.
- On WiFi builds, the fallback setup AP is open and only runs when no saved WiFi network is reachable.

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

## Disclaimer

This was a heavily vibecoded project, it's tested and works on my setup, your results may vary.
