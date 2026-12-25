# Motor Station

Remote motor control and monitoring over MQTT. An **ESP32** drives a 12 V DC motor through an H-bridge and measures its speed, current and vibration. A single-page **web app** (`MotorStation_App.html`) shows the readings live, records them to CSV, and lets one authorised "owner" control the motor from any browser.

```
 ESP32 (motor + sensors)  <--  MQTT over broker.emqx.io  -->  Web app (browser)
        TCP :1883                                               WebSocket TLS :8084
```

---

## Features

**Firmware (ESP32)**
- Motor control: on/off, PWM duty 0-100 %, forward/reverse.
- Safe direction change: the motor is stopped and held off for 1.5 s before it may run in the new direction.
- Measurements, all averaged over 2 s windows:
  - Motor current (hall current sensor, 100 mV/A).
  - Speed in RPM (IR sensor and a 4-arm fan, sliding 5 s window).
  - Vibration (piezo + MCP6002, AC RMS in mV).
- Zero-current auto-calibration at start-up, and re-tracking while the motor is idle.
- 16x2 I2C LCD showing the same values that are sent to the web app.
- Secure owner control: HMAC-SHA256 signed commands with a one-time nonce (replay protection). The key never travels over MQTT.
- Fail-safe: the motor stops if the owner session expires (12 s without a command or heartbeat) or is released.
- MQTT "last will": the broker publishes `offline` if the ESP32 drops off.
- Serial commands for current-gain calibration.

**Web app**
- Live readings: speed, motor current, applied PWM, vibration.
- Status banner: RUNNING / STOPPED / SENSOR FAULT / DATA STALE / CONTROLLER OFFLINE.
- Data recording to CSV (opens in Excel or Google Sheets).
- Control panel: take/release control, state, speed slider with quick buttons, direction.
- Large **STOP MOTOR** button always visible.
- Event log, light/dark theme, mobile-friendly.
- Single HTML file, no build step (loads `mqtt.js` from a CDN).

---

## Hardware

| Part | Role |
|---|---|
| ESP32 (38-pin) | Main controller |
| 12 V DC motor + H-bridge | Motor and driver (ENA = PWM, IN1/IN2 = direction) |
| Hall current sensor (100 mV/A, 2.5 V zero) | Motor current |
| IR sensor + 4-arm fan | Speed (one pulse per arm) |
| Piezo + MCP6002 (biased at 1.65 V) | Vibration |
| 16x2 LCD with I2C backpack (0x27) | Local display |
| 2 x 7805 regulators | 5 V rails |
| 3S pack (3 x 3.7 V cells) | Power |

### ESP32 pins

| Function | GPIO | Notes |
|---|---|---|
| Current sensor | 36 | ADC1, through a 14.5 k / 22 k divider (+ 1 k) |
| IR sensor | 39 | Input only, interrupt on RISING |
| Vibration | 34 | ADC1, signal centred at 1.65 V |
| Motor PWM (ENA) | 32 | |
| Motor IN1 | 26 | |
| Motor IN2 | 27 | |
| LCD SDA | 33 | I2C |
| LCD SCL | 25 | I2C |

> The current sensor output (about 2.5 V at zero) is scaled down by the divider so it never exceeds the ESP32 ADC range. Keep the motor stopped at power-up so the zero point can be calibrated.

---

## Software setup

### Firmware

1. Install the **ESP32 board package** in the Arduino IDE.
2. Install these libraries from the Library Manager:
   - `PubSubClient` by Nick O'Leary
   - `LiquidCrystal I2C` by Frank de Brabander
3. Open the sketch and edit the settings at the top:
   ```cpp
   const char* WIFI_SSID     = "your-wifi-name";
   const char* WIFI_PASSWORD = "your-wifi-password";
   const char* OWNER_KEY     = "a-long-random-string";   // 16+ characters
   ```
   If `OWNER_KEY` is empty (`""`), remote control is disabled and the station is spectator-only.
4. If the LCD stays blank, change its address from `0x27` to `0x3F`.
5. Select your ESP32 board, upload, and open the Serial Monitor at **115200** baud.

### Web app

No installation needed. Open `MotorStation_App.html` in a browser (or host it on any static web server). It needs internet access to load the MQTT library and reach the broker.

---

## MQTT configuration

Both sides must use the same broker and topics.

| Setting | Firmware | Web app |
|---|---|---|
| Broker | `broker.emqx.io:1883` (TCP) | `wss://broker.emqx.io:8084/mqtt` |
| Telemetry topic | `motorstation/demo-k7q2/telemetry` | same |
| Status topic | `motorstation/demo-k7q2/status` | same |
| Command topic | `motorstation/demo-k7q2/cmd` | same |

> **Important:** `broker.emqx.io` is a public test broker with no login, so anyone who guesses your topics can read your telemetry. Change `demo-k7q2` to your own random string **in both the firmware and the web app**. Commands are protected by the HMAC key, but the telemetry is not encrypted.

---

## How to use

1. Power the ESP32. Wait until the Serial Monitor shows `WiFi: connected` and `MQTT: connected`.
2. Open the web app and press **Connect**. The banner changes to *Connected* and live data appears.
3. Type the **owner key** (the same as `OWNER_KEY` in the firmware) and press **Take control**.
4. Set the **direction**, move the **speed** slider, then press **Running**. The speed applies only while the state is *Running*.
5. Press **STOP MOTOR** at any time to stop immediately.
6. Press **Release control** (or close the page) when you finish. The motor stops automatically.

Only one owner session can be active at a time. If another session holds control, wait about 12 s for its lease to expire.

### Recording data

Press **Start recording**, and **Stop & save CSV** when done (or **Save CSV** to download it again). Columns:

`timestamp, elapsed_s, state, direction, command_pwm_pct, applied_pwm_pct, speed_rpm, current_mA, vibration_mg, sensor_fault`

---

## Telemetry format

The ESP32 publishes a JSON message every 2 s, and immediately after each command:

```json
{"rpm":1200,"rw":0,"cur":85,"vib":12,"duty":50,"mode":0,"dir":0,"flags":0,"target":0,
 "on":1,"cd":50,"own":1,"n":"1a2b3c4d","ack":1234,"res":0}
```

| Field | Meaning |
|---|---|
| `rpm` | Speed in RPM (`null` while the 5 s window is warming up) |
| `rw` | Warm-up seconds left |
| `cur` | Motor current, mA |
| `vib` | Vibration (RMS) |
| `duty` | PWM duty currently applied, % |
| `cd` | PWM duty commanded by the owner, % |
| `dir` | Direction: 0 forward, 1 reverse |
| `on` | Motor state: 1 running, 0 stopped |
| `own` | 1 if an owner session is active |
| `flags` | Bit 0 = current sensor out of range |
| `n` | Nonce to use in the next command |
| `ack` / `res` | ID and result of the last command |

Result codes (`res`): `0` OK, `1` bad key or format, `2` another owner is active, `3` stale nonce, `4` invalid operation or value.

---

## Command protocol

Commands are sent as text on the `cmd` topic:

```
id|sid|op|val|nonce|hmac
```

- `id`: increasing command number (the ESP32 echoes it in `ack`).
- `sid`: session ID (1-12 letters/digits).
- `op`: one of `hb` (heartbeat/login), `rel` (release), `on`, `off`, `duty` (0-100), `dir` (0 or 1).
- `val`: the value for the operation (`0` when not used).
- `nonce`: the latest nonce from telemetry. It changes after every accepted command, so a captured command cannot be replayed.
- `hmac`: `HMAC-SHA256(OWNER_KEY, "id|sid|op|val|nonce")` as 64 hex characters.

The web app sends a heartbeat every 4 s while you hold control, to keep the 12 s lease alive.

---

## Serial commands (calibration)

Open the Serial Monitor at 115200 baud with line ending set to **New Line**:

| Command | Action |
|---|---|
| `g75` | With the motor running at a known load, make the current reading equal 75 mA (saved in flash) |
| `gr` | Reset the current gain to the default |
| `z` | Re-measure the zero point (motor must be stopped) |

---

## Safety

- Keep the motor **stopped at power-up** so the current-sensor zero is calibrated correctly.
- The motor is **off at power-up** until the owner turns it on.
- The motor stops automatically when the owner session expires or is released.
- Direction changes always include a 1.5 s coast pause. Never reverse a spinning motor directly.
- Use a strong, private `OWNER_KEY` and your own topic names.

---

## Troubleshooting

| Problem | Check |
|---|---|
| LCD blank | Change address `0x27` to `0x3F`; check SDA = GPIO33, SCL = GPIO25 |
| Web app stays on "Waiting" | ESP32 powered and connected to WiFi? Same topics in both files? |
| "Wrong owner key" | The key in the web app must match `OWNER_KEY` exactly |
| "Another session is in control" | Wait about 12 s, then take control again |
| SENSOR FAULT banner | Current sensor wiring or divider; the ADC reading is near 0 V or saturated |
| RPM shows "warming up" | Normal for the first 5 s after the motor starts |
| Current reads wrong | Calibrate the zero with `z` (motor stopped) and the gain with `g<mA>` |

---

## Project files

| File | Description |
|---|---|
| `MotorStation.ino` | ESP32 firmware |
| `MotorStation_App.html` | Web app (monitoring, control, CSV recording) |
| `README.md` | This file |
