# IoT-Based Desktop Posture Analyst

This project is a local, privacy-friendly ESP32 posture-awareness prototype for Birmingham City University, Project 1 (L403P1). It is not a medical diagnostic device.

## Hardware

| Component | ESP32 connection |
|---|---|
| MPU6050 SDA | GPIO21 |
| MPU6050 SCL | GPIO22 |
| MPU6050 AD0 | GND |
| Left FSR | GPIO32 through a voltage divider |
| Right FSR | GPIO33 through a voltage divider |
| LED | GPIO25 through 330 Ω |
| Buzzer MOSFET driver input | GPIO26 |
| Sensor power | 3.3V |
| Ground | Common GND |

Use an original ESP32 development board. The ADC1 pins GPIO32 and GPIO33 avoid conflict with the ESP32 Wi-Fi radio.

### FSR wiring

For each FSR, connect 3.3V to one FSR terminal, the other FSR terminal to the selected ADC pin, and a 10 kΩ resistor from that ADC pin to GND. Place the 100 nF capacitor across the ADC pin and GND, close to the ESP32. This arrangement provides a voltage divider and ADC decoupling. Do not connect a large DC load to the ADC pin.

MPU6050 VCC is 3.3V, GND is common ground, SDA is GPIO21, SCL is GPIO22, and AD0 is GND.

### LED wiring

Connect GPIO25 to the 330 Ω resistor, then to the LED anode. Connect the LED cathode to GND.

### Buzzer wiring

Do not drive the buzzer directly from GPIO26. Use a suitable low-side logic-level MOSFET: GPIO26 through a gate resistor to the MOSFET gate, source to GND, and drain to the buzzer negative terminal. Supply the active buzzer from 3.3V or its documented supply rail. Add the MOSFET flyback or reverse-bias protection required by the selected buzzer module. Keep common ground.

Mount the MPU6050 securely between the shoulder blades. Mount one FSR beneath each side of a seat pad.

## macOS setup

Run these commands on Apple Silicon macOS:

```bash
/bin/bash -c "$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)"
brew install arduino-cli node
arduino-cli config init
arduino-cli config add board_manager.additional_urls \
  https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32@3.3.4
```

Verify the core and identify the board:

```bash
arduino-cli core list
arduino-cli board list
```

The firmware uses ESP32 Arduino Core 3.x API compatibility. The pinned core is 3.3.4. Do not build against an incompatible ESP32 core or ESP8266 packages.

## Configuration

Edit `PostureAnalyst/config.h` before deployment:

- Set `AP_PASSWORD` to a unique private password of at least eight characters.
- Confirm the GPIO assignments.
- Confirm thresholds only if the prototype specification is changed.

The local network name is `PostureAnalyst`.

## Compile

From the workspace:

```bash
cd "/Users/bishes/Smart Desktop Posture Analyst"
arduino-cli compile --fqbn esp32:esp32:esp32 PostureAnalyst \
  --build-path build
```

For a board-specific FQBN, first run `arduino-cli board listall esp32`. Replace `esp32:esp32:esp32` if the board requires a specific variant, while retaining `esp32:esp32`.

## Upload

Identify the USB port:

```bash
arduino-cli board list
```

Then upload, for example:

```bash
arduino-cli upload -p /dev/cu.usbserial-0001 \
  --fqbn esp32:esp32:esp32 PostureAnalyst
```

If `/dev/cu.usbserial-0001` differs, use the detected port.

## Serial monitor

```bash
arduino-cli monitor -p /dev/cu.usbserial-0001 -c baudrate=115200
```

Commands:

- `e`: perform empty-seat calibration.
- `c`: perform seated calibration after a successful `e`.
- `m`: toggle buzzer mute.

## Calibration

1. Restart the ESP32 after changing sensor placement.
2. Empty the chair and send `e`.
3. Wait for `SUCCESS: Empty-seat calibration complete.`
4. Sit comfortably and remain relatively still, then send `c`.
5. Wait for `SUCCESS: Seated calibration complete.`

Calibration is RAM-only and is not retained across a restart. The seated difference for both FSR channels must exceed 100 ADC counts.

## Dashboard

Connect to the private Wi-Fi network `PostureAnalyst`, enter the configured password, and open the IP printed in the serial monitor. The dashboard normally reports `http://192.168.4.1/`.

The dashboard refreshes status every second and history every five seconds. The CSV button downloads `/api/history.csv`. The ESP32 has no internet dependency.

## Software tests

Run host-side logic tests:

```bash
cd "/Users/bishes/Smart Desktop Posture Analyst"
mkdir -p build/tests
g++ -std=c++17 -Wall -Wextra -pedantic \
  tests/posture_logic_test.cpp \
  -o build/tests/posture_logic_test
./build/tests/posture_logic_test
```

Verify dashboard JavaScript syntax:

```bash
python3 - <<'PY'
import re
text = open("PostureAnalyst/dashboard.h", "r", encoding="utf-8").read()
match = re.search(r"<script>(.*?)</script>", text, re.DOTALL)
assert match
open("build/dashboard.js", "w", encoding="utf-8").write(match.group(1))
PY
node --check build/dashboard.js
```

## HTTP API

Exactly these read-only endpoints are provided:

- `GET /`
- `GET /api/status`
- `GET /api/history`
- `GET /api/history.csv`

No calibration, threshold, or buzzer control endpoint is exposed over HTTP.

## Development-only testing

The C++ logic test uses deterministic values. It is isolated from normal firmware and never modifies live sensor readings or presents simulated values as hardware measurements.

## Production UI preview

Open the development-only production preview without attaching it to firmware:

```bash
cd "/Users/bishes/Smart Desktop Posture Analyst"
python3 -m http.server 4173 --directory tests
# Open http://127.0.0.1:4173/dashboard_preview.html
```

The preview is explicitly labelled as deterministic demo data. It must not be used to claim live hardware measurements. The firmware dashboard served by ESP32 uses only `/api/status` and `/api/history` and does not contain demo fallbacks.
