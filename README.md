# Smart Alcohol Detection and Vehicle Control System

An ESP32-based smart car that checks for alcohol with an MQ-3 sensor, limits or locks the motors based on the reading, watches for fire with a flame sensor, and sends push alerts to your phone. Everything is controlled from a mobile-friendly web dashboard that the ESP32 serves itself, so no app or external server is needed.

This was our B.E. Computer Science major project at **Vemana Institute of Technology** (VTU), 2026-27.

**Team:** Nithin C H, Nithin S, Samarth Kiran Basutkar, Ranjith P
**Guide:** Dr. Suma S

---

## What it does

| Alcohol reading (raw ADC) | Level   | What the car does                         |
|---------------------------|---------|-------------------------------------------|
| 0 - 499                   | SAFE    | Drives normally (full speed)              |
| 500 - 1000                | WARNING | Speed capped at 50% (PWM 127)             |
| 1001 - 4095               | HIGH    | Motors stopped and locked, alert sent     |

- The warning limit and the lock are **latched**. They stay on until **Reset Alcohol Limit / Lock** is pressed on the dashboard, and the reset only works when the reading is back in the safe range.
- **Fire** shows a warning on the dashboard and sends a push alert, but it does **not** lock the car, so it can still be moved away from danger.
- A **10-second startup countdown** runs at power-on. No drive command is accepted until it ends.
- **Press-and-hold driving.** The car only moves while a button is held, and it stops on its own if commands stop for 1 second.
- **Push alerts** go out through [ntfy](https://ntfy.sh) with a Google Maps link to the phone's last shared location.

> **Note:** The thresholds are demo values, not blood-alcohol (BAC) measurements. The MQ-3 is not a certified breathalyser. This is an academic prototype and must not be used as a real vehicle safety device.

## Hardware

- ESP32 Dev Module (30-pin)
- MQ-3 alcohol sensor (through a 10k / 15k voltage divider)
- HW-484 flame sensor (digital output)
- L298N motor driver + 4 DC gear motors + 4-wheel chassis
- 2 x 18650 Li-ion cells + LM2596 buck converter
- Android phone with hotspot and mobile data

### Wiring

| Module pin       | ESP32 pin       | Notes                                      |
|------------------|-----------------|--------------------------------------------|
| MQ-3 AO          | GPIO 34         | Through the 10k / 15k divider (5 V -> ~3 V) |
| HW-484 DO        | GPIO 35         | LOW = no flame, HIGH = flame               |
| L298N ENA / ENB  | GPIO 25 / 33    | PWM speed (remove the ENA/ENB jumpers)     |
| L298N IN1 / IN2  | GPIO 27 / 14    | Left motor pair direction                  |
| L298N IN3 / IN4  | GPIO 18 / 19    | Right motor pair direction                 |
| Buzzer           | GPIO 26         | Disabled in software until a driver is fitted |

All modules must share a common ground.

## Software setup

1. Install the **Arduino IDE** (2.x).
2. In **Boards Manager**, install **esp32 by Espressif Systems**, version **3.0.0 or newer**. The sketch will not compile on the older 2.x core.
3. Open `firmware/ESP32_Smart_Car/ESP32_Smart_Car.ino`.
4. Edit these lines near the top of the sketch:
   ```cpp
   const char* PHONE_HOTSPOT_SSID = "YOUR_HOTSPOT_NAME";
   const char* PHONE_HOTSPOT_PASSWORD = "YOUR_HOTSPOT_PASSWORD";
   const char* NTFY_TOPIC = "your-unique-topic-name";
   ```
   Pick a long, random topic name, because anyone who knows it can read your alerts.
5. Select **Tools -> Board -> ESP32 Dev Module**, choose the port and click **Upload**.
6. Open the **Serial Monitor** at **115200 baud**.

No extra libraries are needed. `WiFi`, `WebServer`, `HTTPClient` and `WiFiClientSecure` come with the ESP32 core.

## Running it

1. Turn on the phone's hotspot and mobile data, then power the car.
2. The Serial Monitor prints the dashboard address, for example `http://192.168.43.57`, and repeats it every 5 seconds. Open it in the phone browser.
3. If the hotspot is not found within about 15 seconds, the ESP32 starts its own Wi-Fi network instead:
   - **SSID:** `ESP32_SMART_CAR`
   - **Password:** `12345678`
   - **Dashboard:** `http://192.168.4.1`

   Driving works in this mode, but push alerts do not, because there is no internet.
4. Install the **ntfy** app and subscribe to your topic name.
5. Wait for the 10 s countdown, share your location from the **Live Location** card, and drive by holding the arrow buttons (or W A S D on a laptop).

## Dashboard routes

| Route          | Purpose                                        |
|----------------|------------------------------------------------|
| `/`            | Dashboard page                                 |
| `/move`        | Drive command (`dir`, `speed`, `n` = new press) |
| `/stop`        | Stop (`e=1` for emergency stop)                |
| `/speed`       | Set requested speed (0-255)                    |
| `/status`      | Full car status as JSON                        |
| `/location`    | Store the phone's latitude/longitude           |
| `/resetSafety` | Clear the latched limit/lock (only when safe)  |

## Repository layout

```
smart-alcohol-detection-vehicle/
|-- README.md
|-- firmware/
|   `-- ESP32_Smart_Car/
|       `-- ESP32_Smart_Car.ino   (firmware + embedded dashboard)
|-- docs/                         (project report, circuit diagram)
`-- images/                       (photos of the prototype)
```
