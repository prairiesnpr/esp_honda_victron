# Honda EU3200i to Victron GX Bridge

ESP32-S3 bridge that connects a Honda EU3200i generator over Bluetooth and shows it on a Victron Cerbo GX as a generator (Modbus TCP) and as the Shelly switches Honda Eco and Honda Stop.

## Install

You need a flashed ESP32-S3 bridge.

### 1. Plug in

Plug the bridge into a Cerbo GX USB port. It appears as a USB network device at `172.25.25.1`.

### 2. Web UI

Open `http://172.25.25.1/` (login `admin` / `bridge`).
- Settings → Admin Password: change the password.
- Start the generator. Settings → Bluetooth Generator → Scan BLE, pick the generator, enter its Bluetooth code, then Save & Pair.

### 3. Cerbo

1. Settings → Integrations → Shelly Devices. If the bridge isn't listed, add `172.25.25.1` manually. Enable both channels (Honda Eco, Honda Stop).
2. Settings → Integrations → Modbus Devices: add `172.25.25.1`, port 502, unit ID 1.

### 4. Verify

With the generator running, it shows under Settings → Devices as a genset, and Honda Eco / Honda Stop appear in the Switch pane.

## Developers

Standard ESP-IDF v5.4 project, target esp32s3 (ESP32-C6 target also supported); see the [ESP-IDF Get Started docs](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32s3/get-started/index.html). Update firmware from the web UI OTA card.
