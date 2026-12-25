# IMU Sensor — MPU6050 Sketch Collection

A set of Arduino/ESP32 sketches for the InvenSense **MPU6050** 6-DoF IMU, ranging
from single-axis serial demos up to a WiFi-connected gripper sensor suite for a
robot arm. All sketches use the Adafruit MPU6050 driver (no raw register access)
and print at **115200 baud**.

## Sketches

### Single-axis demos (any Arduino-compatible board)

| Sketch | Board | Description |
|---|---|---|
| `Accelerometer_x/` | Uno/Nano/ESP32 | Prints X-axis acceleration (m/s²) every 700 ms |
| `Accelerometer_y/` | Uno/Nano/ESP32 | Prints Y-axis acceleration (m/s²) every 700 ms |
| `Accelerometer_z/` | Uno/Nano/ESP32 | Prints Z-axis acceleration (m/s²) every 700 ms (~+9.8 when flat) |
| `Rotation_x/` | Uno/Nano/ESP32 | Prints X-axis rotation rate (rad/s and deg/s) every 700 ms |
| `Rotation_y/` | Uno/Nano/ESP32 | Prints Y-axis rotation rate (rad/s and deg/s) every 700 ms |
| `Rotation_z/` | Uno/Nano/ESP32 | Prints Z-axis rotation rate (rad/s and deg/s) every 700 ms |

### Combined sense demos (any Arduino-compatible board)

| Sketch | Board | Description |
|---|---|---|
| `RotationSense/` | Uno/Nano/ESP32 | Streams all three gyro axes (rad/s and deg/s) at ~10 Hz |
| `MotionSense/` | Uno/Nano/ESP32 | Prints an accel/gyro snapshot when the MPU6050's on-chip motion detection fires (interrupt status polled over I2C — no INT wire needed) |
| `DistanceSense/` | Uno/Nano/ESP32 | Experimental dead-reckoning: integrates X-axis acceleration into velocity and distance (cm) with bias calibration, dead zone, decay and stillness detection. A teaching demo — double-integrated IMU data drifts |

### MPU-Viewer

| Sketch | Board | Description |
|---|---|---|
| `MPU-Viewer/` | Uno/Nano (AVR) | Full viewer: EEPROM-persisted offset calibration, 5-sample moving average, complementary-filter roll/pitch, periodic auto-recalibration when stationary, temperature readout. AVR-only as written (uses the raw `EEPROM` API without `EEPROM.begin()`) |

### ESP32 gripper suite

Three sketches for an MPU6050 mounted on the gripper of a 6-DoF robot arm.

| Sketch | Board | Description |
|---|---|---|
| `ESP32_Gripper_Sensor/` | ESP32 | Madgwick AHRS pose + guard functions (collision, free-fall, sudden tilt). Streams JSON packets over UDP and USB serial at 100 Hz; drives an e-stop output pin when a guard latches. Includes `udp_listener.py` receiver |
| `ESP32_Gripper_Teach/` | ESP32 | Teach-by-demonstration: hold BOOT while moving the arm to record a quaternion + raw-IMU trajectory to SPIFFS at 100 Hz (30 s cap); replay as CSV over serial |
| `ESP32_Gripper_Payload/` | ESP32 | Payload-presence detection: compares the averaged gravity vector at the same arm pose before vs. after a grasp; baseline and threshold persist in NVS |

## Hardware

- **MPU6050** breakout board (e.g. GY-521) — accelerometer + gyroscope + temperature
- **Arduino Uno/Nano** (or compatible) for the demo sketches; `MPU-Viewer` requires an AVR board for its EEPROM usage
- **ESP32 dev board** for the gripper suite (uses the built-in BOOT button on GPIO0; `ESP32_Gripper_Sensor` also drives GPIO25 as an e-stop output for the arm controller)
- A host computer on the same WiFi network to run `udp_listener.py` (gripper sensor only)

No other sensors or actuators are used — the gripper sketches sense and signal but do not drive servos themselves.

### Parts

<table>
  <tr>
    <td align="center" valign="top" width="33%"><img src="docs/components/gy521.jpg" width="250" alt="GY-521 board with the MPU6050"><br><b>GY-521 (MPU6050)</b><br>Accelerometer, gyroscope, temperature</td>
    <td align="center" valign="top" width="33%"><img src="docs/components/arduino_uno.jpg" width="250" alt="Arduino Uno R3"><br><b>Arduino Uno</b><br>Demo sketches and <code>MPU-Viewer</code></td>
    <td align="center" valign="top" width="33%"><img src="docs/components/esp32.jpg" width="250" alt="ESP32 dev board"><br><b>ESP32 dev board</b><br>Gripper suite</td>
  </tr>
</table>

The photos show the type of part, not this exact build. Credits: [docs/CREDITS.md](docs/CREDITS.md).

## Wiring

### Arduino Uno/Nano (single-axis, combined demos, MPU-Viewer)

| MPU6050 | Uno/Nano |
|---|---|
| VCC | 3.3 V (GY-521 boards with an onboard regulator also accept 5 V) |
| GND | GND |
| SDA | A4 |
| SCL | A5 |
| AD0 | GND (I2C address 0x68) |

**Wiring picture**

![MPU6050 to Arduino Uno wiring](docs/wiring_uno.png)

**Schematic**

![MPU6050 to Arduino Uno wiring, schematic](docs/schematic_uno.svg)

### ESP32 (gripper suite; also valid for the demo sketches on ESP32)

| MPU6050 / signal | ESP32 |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | GPIO21 |
| SCL | GPIO22 |
| AD0 | GND (I2C address 0x68) |
| Zero/record button | GPIO0 (BOOT button — already on the dev board) |
| E-stop output (`ESP32_Gripper_Sensor` only) | GPIO25 → arm controller e-stop input |

**Wiring picture**

![MPU6050 to ESP32 wiring](docs/wiring_esp32.png)

**Schematic**

![MPU6050 to ESP32 wiring, schematic](docs/schematic_esp32.svg)

The gripper sketches call `Wire.begin(21, 22)` explicitly and run I2C at 400 kHz.
The demo sketches use the board's default I2C pins (A4/A5 on Uno/Nano, 21/22 on ESP32).

Full hookup for `ESP32_Gripper_Sensor` (zero button + e-stop output):

**Wiring picture**

![ESP32 gripper sensor wiring](docs/wiring_gripper.png)

**Schematic**

![ESP32 gripper sensor wiring, schematic](docs/schematic_gripper.svg)

## Required libraries

Install via the Arduino IDE **Library Manager** (exact names):

| Library | Used by |
|---|---|
| **Adafruit MPU6050** | all sketches |
| **Adafruit Unified Sensor** | all sketches (provides `Adafruit_Sensor.h`) |
| **Adafruit BusIO** | dependency of Adafruit MPU6050 (the IDE offers to install it automatically) |

Everything else ships with the board cores: `Wire`, `EEPROM` (AVR),
and on ESP32: `WiFi`, `WiFiUdp`, `Preferences`, `SPIFFS`, `FS`.

## Usage

All sketches: open the Serial Monitor at **115200 baud**.

### Single-axis and combined demos

Upload and watch the stream, e.g.:

```
Accel X: 0.12 m/s^2
---
```

```
Rot Z: 0.012 rad/s (0.69 deg/s)
---
```

`DistanceSense` calibrates for about a second at startup — keep the sensor
completely still until it prints `Calibration successful.` It only prints lines
while motion is detected.

### MPU-Viewer

On first boot (or after clearing EEPROM) it calibrates for ~2 s — keep the
sensor still and flat, Z-axis up. Offsets are saved to EEPROM and reloaded on
subsequent boots. Output repeats blocks of filtered acceleration, rotation
(rad/s and deg/s), estimated roll/pitch (deg) and temperature.

### ESP32_Gripper_Sensor + udp_listener.py

1. Edit the user-config block at the top of the sketch: set `WIFI_SSID`,
   `WIFI_PASS` (placeholders `YOUR_SSID` / `YOUR_PASS` as shipped) and
   `UDP_DEST` to the IP of the machine that will run the listener.
2. Upload. If WiFi doesn't connect within 10 s the sketch continues in
   serial-only mode.
3. On the receiving machine:

   ```bash
   python3 udp_listener.py          # default port 5555
   python3 udp_listener.py 6000     # custom port (must match UDP_PORT)
   ```

Packet format (one JSON object per line/datagram):

```json
{"t":12345,"q":[1.0000,0.0000,0.0000,0.0000],"rpy":[0.00,0.00,0.00],"a_g":1.002,"w_dps":0.5,"coll":0,"ff":0,"tilt":0,"estop":0}
```

Buttons: short-press BOOT to capture the zero pose (persisted in NVS),
hold BOOT >2 s to clear the collision/tilt latches. GPIO25 goes HIGH while any
guard is active.

### ESP32_Gripper_Teach

Hold BOOT and move the arm by hand to record (up to 30 s); release to stop.
Serial commands: `p` replays the stored trajectory as CSV
(`t_ms,qw,qx,qy,qz,ax,ay,az,gx,gy,gz`), `i` prints file info, `x` clears it.

### ESP32_Gripper_Payload

Serial commands: `b` captures the empty-gripper baseline at the grasp pose
(hold the arm still for ~2 s), `c` re-measures at the same pose and reports the
gravity-vector delta and DETECTED / not detected, `t <value>` sets the
detection threshold in m/s² (persisted in NVS).

## Photos

Wiring pictures, schematics and part photos are in `docs/`. Photos of the real build go in `docs/photos/`.

<!-- Drop photos of your build into docs/photos/ and uncomment:
![Assembled build](docs/photos/build.jpg)
-->

## Troubleshooting

- **"Failed to find MPU6050 chip" / "MPU6050 not found"** — check SDA/SCL
  wiring and power. The MPU6050's I2C address is **0x68 with AD0 low** (the
  default these sketches use) and **0x69 with AD0 high**; if your breakout ties
  AD0 high, pass the address explicitly: `mpu.begin(0x69)`.
- **Garbage in the Serial Monitor** — set it to 115200 baud.
- **Calibration** — `DistanceSense`, `MPU-Viewer` and the `b` command of
  `ESP32_Gripper_Payload` average readings at startup/on demand. Keep the
  sensor perfectly still (and, for `MPU-Viewer`, flat with Z up) or the offsets
  will be wrong; `DistanceSense` refuses to start if it detects movement.
- **`udp_listener.py` prints nothing** — confirm the ESP32 got an IP (printed
  at boot), that `UDP_DEST` is the listener machine's IP, the ports match, and
  that no firewall blocks inbound UDP on that port.
- **MPU-Viewer on ESP32** — not supported as written: the sketch uses the AVR
  `EEPROM` API without `EEPROM.begin()`.

---

Built by **Kassam Dakhlalah** - Robotics & AI Developer, Dubai UAE. 
Portfolio: **[kassam-dakhlalah.com](https://kassam-dakhlalah.com)** | [CV](https://kassam-dakhlalah.com/assets/Kassam-Dakhlalah-CV.pdf)
