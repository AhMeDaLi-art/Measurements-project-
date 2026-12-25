# Motor Station

Remote motor control and monitoring over MQTT. An **ESP32** drives a 12 V DC gear motor through an **H-bridge (L298N)** and measures its speed, current and vibration. A single-page **web app** (`MotorStation_App.html`) shows the readings live, records them to CSV, and lets one authorised "owner" control the motor from any browser.

```
 ESP32 (motor + sensors)  <--  MQTT over broker.emqx.io  -->  Web app (browser)
        TCP :1883                                               WebSocket TLS :8084
```

---

## Features

**Firmware (ESP32)**

* Motor control: on/off, PWM duty 0-100 %, forward/reverse.
* Safe direction change: the motor is stopped and held off for 1.5 s before it may run in the new direction.
* Measurements, all averaged over 2 s windows:
  * Motor current (hall current sensor, 100 mV/A; 5 A module). Note: it sits on the 12 V supply ahead of the L298N and the ESP32 regulator, so it reads the 12 V pack current (motor + ESP32), not the separate 7.4 V peripheral rail.
  * Speed in RPM (IR sensor and a 4-arm fan, sliding 5 s window).
  * Vibration (piezo + MCP6002 conditioning, AC RMS in mV; the OPA2134 dual op-amp is the part in the current circuit documentation).
* Zero-current auto-calibration at start-up, and re-tracking while the motor is idle.
* 16x2 I2C LCD showing the same values that are sent to the web app.
* Secure owner control: HMAC-SHA256 signed commands with a one-time nonce (replay protection). The key never travels over MQTT.
* Fail-safe: the motor stops if the owner session expires (12 s without a command or heartbeat) or is released.
* MQTT "last will": the broker publishes `offline` if the ESP32 drops off.
* Serial commands for current-gain calibration.

**Web app**

* Live readings: speed, motor current, applied PWM, vibration.
* Status banner: RUNNING / STOPPED / SENSOR FAULT / DATA STALE / CONTROLLER OFFLINE.
* Data recording to CSV (opens in Excel or Google Sheets).
* Control panel: take/release control, state, speed slider with quick buttons, direction.
* Large **STOP MOTOR** button always visible.
* Event log, light/dark theme, mobile-friendly.
* Single HTML file, no build step (loads `mqtt.js` from a CDN).

---

## Hardware

### Components

| Part | Role |
| --- | --- |
| ESP32 38-pin development board | Main controller; reads the three sensors, drives the L298N, talks to the LCD |
| 12 V battery / 3S pack (3 x 3.7 V cells) | Main power source for the motor and the ESP32 regulator |
| 7.4 V battery / 2S pack (2 x 3.7 V cells) | Dedicated peripheral power source for the current sensor and the LCD regulator |
| H-bridge (L298N module) | Motor driver (ENA = PWM, IN1/IN2 = direction, OUT1/OUT2 = motor) |
| 12 V DC motor (gear motor) | Load, connected only to the H-bridge outputs |
| Hall current sensor (100 mV/A, 2.5 V zero; 5 A module) | Measures current in the 12 V battery/motor supply path |
| IR sensor + 4-arm fan | Speed (one pulse per arm) |
| Piezo sensor | Vibration pick-up |
| Piezo amplifier: MCP6002 (original) / OPA2134 (circuit documentation) | Conditions the piezo signal (one channel used) |
| 2 x 7805 TO-220 regulators (U1, U3) | 5 V rails: one on the 12 V pack (ESP32), one on the 7.4 V pack (current sensor & LCD) |
| 16x2 LCD with I2C backpack (0x27) | Local display |
| Resistors, capacitors, 2 diodes | Biasing, scaling, filtering, piezo conditioning |

### Power architecture

* **12 V power source (3S pack):** The 12 V battery positive goes **through the current sensor first**. The sensor's second terminal is the switched 12 V node that feeds the **L298N 12 V pin** and the input of **Regulator 1 (7805)**.
  * Regulator 1 output: 5 V to the **ESP32 VIN** pin (with a 1 uF electrolytic capacitor).
* **7.4 V power source (2S pack):** Feeds the input of **Regulator 2 (7805)**.
  * Regulator 2 output: 5 V peripheral rail for the **current sensor VCC** and the **LCD VCC** (with a 1 uF electrolytic capacitor).
* **3.3 V rail:** The ESP32 3.3 V output supplies the IR sensor and the OPA2134.
* **Common ground:** All grounds (12 V battery negative, 7.4 V battery negative, both regulators, L298N, sensors, LCD, OPA2134 Vss, piezo negative) are common.
* Because the current sensor sits on the 12 V path ahead of the L298N and Regulator 1, its reading is the **12 V pack current** (motor + ESP32), **not** the peripheral rail (LCD/current sensor). The zero calibration at start-up removes the idle ESP32 load only if the motor is stopped.

### ESP32 pins

| Function | GPIO | Notes |
| --- | --- | --- |
| Current sensor | 36 | ADC1, input only; sensor OUT through the resistor network (4.7 k / 10 k / 22 k / 1 k) with a 1 uF capacitor to ground. The firmware assumes a 14.5 k / 22 k divider (ratio 0.603) |
| IR sensor | 39 | Input only, interrupt on RISING; sensor OUT through a 1 k series resistor |
| Vibration | 34 | ADC1, input only; OPA2134 output through a 1 k series resistor, signal centred at 1.65 V |
| Motor PWM (ENA) | 32 |  |
| Motor IN1 | 26 | Direction input 1 |
| Motor IN2 | 27 | Direction input 2 |
| LCD SDA | 33 | I2C |
| LCD SCL | 25 | I2C |

> The current sensor output (about 2.5 V at zero) is scaled down by the resistor network so it never exceeds the ESP32 ADC range. Keep the motor stopped at power-up so the zero point can be calibrated.

### Signal conditioning

**Current sensor (GPIO36).** The sensor OUT feeds the resistor divider network (4.7 k, two 10 k, 22 k and a 1 k output resistor) and a 1 uF electrolytic capacitor to ground, which together scale the 2.5 V zero point into the ESP32 ADC range and filter the signal.

**Infrared sensor (GPIO39).** The IR sensor is powered from the ESP32 3.3 V. Its OUT passes through a 1 k series resistor to GPIO39.

**Piezo sensor (GPIO34).** The piezo negative goes to ground and its positive terminal goes to the OPA2134 non-inverting input (Vin1+), together with a 1 M resistor and two diodes. The OPA2134 feedback network uses a 100 k feedback resistor with 3.3 nF and 10 nF ceramic capacitors (low-pass filtering), a 100 k bias resistor, and a 10 uF electrolytic capacitor to stabilise the bias node. The amplifier output goes through a 1 k resistor to GPIO34. The second op-amp channel is unused.

### Resistor and capacitor values used

| Designation | Value | Apparent function |
| --- | --- | --- |
| Resistor | 4.7 kΩ | Part of the current-sensor/analog input network |
| Resistor (1) | 10 kΩ | Between the current-sensor resistor network and another 10 kΩ resistor |
| Resistor (2) | 22 kΩ | Current-sensor analog network |
| Resistor (3) | 1 kΩ | Piezo conditioning input |
| Resistor (4) | 1 kΩ | Between the IR output and the ESP32 input |
| Resistor (5) | 1 MΩ | Piezo/OPA2134 input network |
| Resistor (6) | 100 kΩ | OPA2134 feedback/bias network |
| Resistor (7) | 100 kΩ | ESP32 3.3 V rail and analog bias network |
| Resistor (8) | 2.2 kΩ | Between two resistor-network nodes |
| Resistor (9) | 100 kΩ | Piezo/OPA2134 network |
| Resistor (10) | 10 kΩ | Piezo signal and capacitor network |
| Resistor (11) | 1 kΩ | Between the OPA2134 output network and ESP32 GPIO34 |
| Electrolytic capacitors | 1 uF x4, 10 uF x1 | Signal coupling, filtering, supply bypassing, bias stabilisation |
| Ceramic capacitors | 3.3 nF, 10 nF | Piezo amplifier filtering |

### LCD wiring (16x2, I2C backpack)

| LCD pin | Connects to |
| --- | --- |
| GND | GND |
| VCC | 5 V (Regulator 2 output, powered by the 7.4 V pack) |
| SDA | GPIO33 |
| SCL | GPIO25 |

The I2C address is `0x27` by default (some backpacks use `0x3F`). If the screen powers on but shows nothing, adjust the contrast potentiometer on the back of the backpack.

### L298N wiring

| L298N pin | Connects to |
| --- | --- |
| 12V | Current sensor terminal 2 (switched 12 V node) |
| GND | Common ground |
| ENA | GPIO32 (PWM) |
| IN1 | GPIO26 |
| IN2 | GPIO27 |
| OUT1 / OUT2 | The two motor terminals only |
| IN3, IN4, ENB, OUT3, OUT4, 5V | Not connected |

The motor terminals have no separate ground connection; both go only to the H-bridge outputs, and direction is changed by reversing the output polarity.



---

## Firmware calibration offsets

The values on the LCD and in the telemetry are not the raw readings. The firmware applies these corrections when each 2 s window closes:

| Value | Correction in the sketch |
| --- | --- |
| Current (`cur`) | The measured value minus 2600 mA (0 stays 0); the gain from `g<mA>` is applied before this |
| Vibration (`vib`) | The measured RMS multiplied by 2 (values under 3 mV are forced to 0) |
| Speed (`rpm`) | The measured RPM divided by 2.5 |

These match the bench calibration of this unit. Change them in `closeCurrentWindow()` if you rebuild the hardware.

---

## LCD display

The 16x2 LCD shows the same numbers that are sent to the web app. The values are calculated once per 2 s window, so the LCD, the website and the Serial Monitor always match. The screen refreshes every 0.5 s and switches between two pages every 3 s.

**Page 1 - speed and current**

```
RPM: 1200
Cur: 85 mA
```

* While the 5 s RPM window is filling, the first line shows `RPM: wait 3s` (the seconds left).
* When the motor is stopped, RPM and current both show 0.

**Page 2 - vibration, duty and status**

```
Vib:12mV D:50%
FWD MQTT:ok OWN
```

| Field | Meaning |
| --- | --- |
| `Vib` | Vibration (AC RMS) |
| `D` | PWM duty currently applied, % |
| `FWD` / `REV` / `STP` | Forward, reverse or stopped |
| `MQTT:ok` / `MQTT:no` | Broker connection state |
| `OWN` / `---` | An owner session is active / nobody has control |

If no LCD is found at address `0x27` when the ESP32 starts, the firmware prints `LCD not found at 0x27 (try 0x3F)` on the Serial Monitor and keeps running without the display.

---

## Software setup

### Firmware

1. Install the **ESP32 board package** in the Arduino IDE.
2. Install these libraries from the Library Manager:
   * `PubSubClient` by Nick O'Leary
   * `LiquidCrystal I2C` by Frank de Brabander
3. Open the sketch and edit the settings at the top:

   ```cpp
   const char* WIFI_SSID     = "your-wifi-name";
   const char* WIFI_PASSWORD = "your-wifi-password";
   const char* OWNER_KEY     = "a-long-random-string";   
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
| --- | --- | --- |
| Broker | `broker.emqx.io:1883` (TCP) | `wss://broker.emqx.io:8084/mqtt` |
| Telemetry topic | `motorstation/demo-k7q2/telemetry` | same |
| Status topic | `motorstation/demo-k7q2/status` | same |
| Command topic | `motorstation/demo-k7q2/cmd` | same |

> **Important:** `broker.emqx.io` is a public test broker with no login, so anyone who guesses your topics can read your telemetry. Change `demo-k7q2` to your own random string **in both the firmware and the web app**. Commands are protected by the HMAC key, but the telemetry is not encrypted.

---

## How to use

1. Power both battery packs (12 V and 7.4 V) using a switch. Wait until the Serial Monitor shows `WiFi: connected` and `MQTT: connected`.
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
| --- | --- |
| `rpm` | Speed in RPM (`null` while the 5 s window is warming up) |
| `rw` | Warm-up seconds left |
| `cur` | Current, mA |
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

* `id`: increasing command number (the ESP32 echoes it in `ack`).
* `sid`: session ID (1-12 letters/digits).
* `op`: one of `hb` (heartbeat/login), `rel` (release), `on`, `off`, `duty` (0-100), `dir` (0 or 1).
* `val`: the value for the operation (`0` when not used).
* `nonce`: the latest nonce from telemetry. It changes after every accepted command, so a captured command cannot be replayed.
* `hmac`: `HMAC-SHA256(OWNER_KEY, "id|sid|op|val|nonce")` as 64 hex characters.

The web app sends a heartbeat every 4 s while you hold control, to keep the 12 s lease alive.

---

## Serial commands (calibration)

Open the Serial Monitor at 115200 baud with line ending set to **New Line**:

| Command | Action |
| --- | --- |
| `g75` | With the motor running at a known load, make the current reading equal 75 mA (saved in flash) |
| `gr` | Reset the current gain to the default |
| `z` | Re-measure the zero point (motor must be stopped) |

---

## Safety

* Keep the motor **stopped at power-up** so the current-sensor zero is calibrated correctly.
* The motor is **off at power-up** until the owner turns it on.
* The motor stops automatically when the owner session expires or is released.
* Direction changes always include a 1.5 s coast pause. Never reverse a spinning motor directly.
* This circuit currently has **no fuses** on either the 12 V or 7.4 V battery pack; double-check all wiring for shorts before powering on, and keep the battery leads insulated.
* Use a strong, private `OWNER_KEY` and your own topic names.

---

## Troubleshooting

| Problem | Check |
| --- | --- |
| LCD blank | Check that the 7.4 V pack and Regulator 2 (5 V) are powered; change address `0x27` to `0x3F`; check SDA = GPIO33, SCL = GPIO25; turn the contrast potentiometer on the backpack; look for `LCD not found` in the Serial Monitor |
| Web app stays on "Waiting" | ESP32 powered and connected to WiFi? Same topics in both files? |
| "Wrong owner key" | The key in the web app must match `OWNER_KEY` exactly |
| "Another session is in control" | Wait about 12 s, then take control again |
| SENSOR FAULT banner | Check 7.4 V / Regulator 2 power to the current sensor, plus the sensor wiring and divider; the ADC reading is near 0 V or saturated |
| RPM shows "warming up" | Normal for the first 5 s after the motor starts |
| Current reads wrong | Calibrate the zero with `z` (motor stopped) and the gain with `g<mA>` |
| Vibration always 0 or saturated | Check the OPA2134 supply (3.3 V may be too low for it), the 1.65 V bias node and the 1 k series resistor to GPIO34 |
| Motor does not run | Check 12 V pack, L298N 12 V and common GND, ENA/IN1/IN2 wiring, and the L298N 5 V logic supply / jumper |

---

## Project files

| File | Description |
| --- | --- |
| `MotorStation.ino` | ESP32 firmware |
| `MotorStation_App.html` | Web app (monitoring, control, CSV recording) |
| `README.md` | This file |
