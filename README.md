# Gesture-Controlled Robotic Hand

A robotic hand that mirrors human finger movements in real-time. A PC running MediaPipe hand tracking detects fingertip positions from a webcam feed and streams servo angles to an ESP32 over UDP, which drives 5 servos to replicate the hand pose.

## Preview

![Robotic Hand](images/image1.jpeg)

## Demo Video

[Watch demo](demo/demo.mp4)

## Circuit Diagram

![Circuit Diagram](circuit%20diagram/circuit_diagram.png)

## How It Works

1. PC webcam captures video feed
2. MediaPipe detects hand landmarks (21 points per hand)
3. For each of the 5 fingertips, distance from wrist is measured and normalized to a 0-1 extension ratio
4. Extension ratio mapped to servo angle (8°-172°)
5. Exponential smoothing (EMA) applied to reduce jitter, with max step limiting per update
6. Angles sent as UDP packet `"a,b,c,d,e"` to ESP32 at 25Hz
7. ESP32 parses packet and writes angles to 5 servos, one per finger
8. Watchdog detaches servos if no packet received for 2 seconds (prevents jitter on disconnect)

## Hardware

| Component | Details |
|---|---|
| Microcontroller | ESP32 |
| Servos | 5x standard servo (SG90 or similar) |
| Power | **5V 5A adapter required** — 5 servos under load draw significant current; USB power or weaker adapters will cause brownouts and erratic servo behavior |
| Webcam | Any USB webcam or laptop camera |

## Wiring

| Finger | Servo | ESP32 Pin | Notes |
|---|---|---|---|
| Pinky | Servo 0 | GPIO 18 | Mechanically mirrored — angle inverted in code |
| Ring | Servo 1 | GPIO 19 | |
| Middle | Servo 2 | GPIO 21 | |
| Index | Servo 3 | GPIO 22 | |
| Thumb | Servo 4 | GPIO 23 | |

All servo signal pins connect to ESP32 GPIOs above. Servo VCC connects to the 5V 5A adapter (not ESP32 5V pin — insufficient current). Servo GND and ESP32 GND must share a common ground.

> **Important:** Use a dedicated 5V 5A power adapter for the servos. Powering 5 servos from ESP32's onboard 5V regulator or USB will cause voltage drops, random resets, and erratic servo jitter under load.

## Setup

### ESP32 Side

1. Open `hand_esp32.ino` in Arduino IDE
2. Install `ESP32Servo` library via Library Manager
3. Set your WiFi password in `WIFI_PASS` (minimum 8 characters for WPA2)
4. Flash to ESP32
5. ESP32 starts as WiFi Access Point — SSID `RoboHand`, IP `192.168.4.1`

### PC Side

1. Connect PC to the `RoboHand` WiFi network
2. Install Python dependencies:
   ```bash
   pip install mediapipe opencv-python
   ```
3. Run the controller:
   ```bash
   python python-controller/hand_tracker.py
   ```
4. Show your hand to the webcam — the robotic hand mirrors your finger movements
5. Press `q` to quit

## Configuration

In `python-controller/hand_tracker.py`:

```python
ESP32_IP = "192.168.4.1"   # Must match ESP32 softAP IP
ESP32_PORT = 4210
SEND_HZ = 25               # UDP send rate
SMOOTH_ALPHA = 0.82         # Higher = smoother but less responsive
MAX_STEP = 8                # Max degrees change per update
MIN_ANGLE = 8
MAX_ANGLE = 172
```

These angle limits must match `ANGLE_MIN` and `ANGLE_MAX` in `hand_esp32.ino`.

## Debugging Notes

- If servos jitter constantly, check power supply — this is almost always a power issue, not a code issue
- Pinky servo (GPIO 18) is mechanically mirrored in the build, so its angle is inverted in firmware via `SERVO_MIRROR[]` — adjust if your mechanical design differs
- Watchdog freezes (detaches) servos after 2 seconds without a packet — prevents constant PWM jitter when the PC disconnects
- `SMOOTH_ALPHA` controls the tradeoff between responsiveness and smoothness — lower values respond faster but show more hand-tracking noise

## What I Learned Building This

- Raw MediaPipe landmark positions are noisy frame-to-frame — exponential moving average smoothing combined with a max-step limiter was necessary to get stable servo motion without lag
- UDP was chosen over TCP for this application because dropped packets are acceptable (next packet arrives in 40ms) and UDP avoids the connection overhead and retransmission delays that would cause visible lag
- Servo power delivery is the most common failure point in multi-servo projects — a 5V 5A adapter eliminated jitter that was originally misdiagnosed as a software smoothing issue

---

**Author:** Dinesh Kunjeda
**GitHub:** github.com/iamdk-16
**License:** MIT
