/**
 * @project  RoboHand UDP Servo Controller
 * @board    ESP32
 * @author   DK
 * @date     June 2026
 * @brief    Receives UDP packets "a,b,c,d,e" from PC (MediaPipe),
 *           drives 5 servos to mirror detected hand pose.
 *
 * Hardware:
 *   - Servo 0 (Pinky)   on GPIO 18  [mirrored]
 *   - Servo 1 (Ring)    on GPIO 19
 *   - Servo 2 (Middle)  on GPIO 21
 *   - Servo 3 (Index)   on GPIO 22
 *   - Servo 4 (Thumb)   on GPIO 23
 *
 * Libraries:
 *   - ESP32Servo by Kevin Harrington (install via Library Manager)
 *   - WiFi.h, WiFiUDP.h (built-in ESP32 core)
 *
 * Network:
 *   - ESP32 runs as SoftAP: SSID "RoboHand", pass "robohand123"
 *   - PC connects to this AP, then streams UDP to 192.168.4.1:4210
 */

#include <WiFi.h>
#include <WiFiUDP.h>
#include <ESP32Servo.h>

// === NETWORK CONFIG ===
#define WIFI_SSID       "RoboHand"
#define WIFI_PASS       "YOUR_WIFI_PASSWORD"  // min 8 chars for WPA2
#define UDP_PORT        4210

// === SERVO PINS ===
const uint8_t SERVO_PINS[5] = {18, 19, 21, 22, 23};  // Pinky, Ring, Middle, Index, Thumb

// GPIO 18 (Pinky) is mechanically mirrored — invert its angle
const bool SERVO_MIRROR[5] = {true, false, false, false, false};

// === SERVO ANGLE LIMITS (must match Python MIN_ANGLE / MAX_ANGLE) ===
constexpr int ANGLE_MIN = 8;
constexpr int ANGLE_MAX = 172;

// === TIMING ===
constexpr uint32_t WATCHDOG_MS = 2000;   // freeze servos if no packet for this long

// === GLOBALS ===
Servo g_servos[5];
WiFiUDP g_udp;
uint32_t g_lastPacketMs = 0;
bool g_frozen = false;

// === FUNCTION PROTOTYPES ===
void initServos();
void initWiFi();
bool parsePacket(const char* buf, int len, int angles[5]);
void applyAngles(const int angles[5]);
void freezeServos();

// ============================================================
void setup() {
    Serial.begin(115200);
    initServos();
    initWiFi();
    g_udp.begin(UDP_PORT);
    g_lastPacketMs = millis();
    Serial.println("UDP server ready on port " + String(UDP_PORT));
}

// ============================================================
void loop() {
    int packetSize = g_udp.parsePacket();

    if (packetSize > 0) {
        char buf[64] = {0};
        int len = g_udp.read(buf, sizeof(buf) - 1);  // null-terminate safe

        int angles[5] = {0};
        if (parsePacket(buf, len, angles)) {
            // re-attach if servos were frozen by watchdog
            if (g_frozen) {
                for (int i = 0; i < 5; i++) {
                    g_servos[i].attach(SERVO_PINS[i], 500, 2400);
                }
                g_frozen = false;
            }
            applyAngles(angles);
            g_lastPacketMs = millis();

#ifdef DEBUG_MODE
            Serial.printf("RX: %d %d %d %d %d\n",
                angles[0], angles[1], angles[2], angles[3], angles[4]);
#endif
        }
    }

    // Watchdog: if PC disconnects, stop jitter by detaching servos
    if (!g_frozen && (millis() - g_lastPacketMs > WATCHDOG_MS)) {
        freezeServos();
        g_frozen = true;
        Serial.println("Watchdog: no packets — servos frozen");
    }
}

// ============================================================
// === HELPER FUNCTIONS ===

void initServos() {
    for (int i = 0; i < 5; i++) {
        g_servos[i].attach(SERVO_PINS[i],
                           500,   // min pulse µs (open)
                           2400); // max pulse µs (closed) — tune per servo
        g_servos[i].write(90);    // center all fingers on boot
    }
    delay(500); // let servos reach 90° before network starts
}

void initWiFi() {
    WiFi.softAP(WIFI_SSID, WIFI_PASS);
    Serial.println("AP started. IP: " + WiFi.softAPIP().toString());
    // softAPIP() will print 192.168.4.1 — must match ESP32_IP in Python
}

// Parses "8,172,90,45,120" into angles[5].
// Returns true if exactly 5 valid values were parsed.
bool parsePacket(const char* buf, int len, int angles[5]) {
    char tmp[64];
    memcpy(tmp, buf, len);
    tmp[len] = '\0';

    int count = 0;
    char* token = strtok(tmp, ",");
    while (token != nullptr && count < 5) {
        int val = atoi(token);
        // clamp to safe range — never trust raw network data
        angles[count++] = constrain(val, ANGLE_MIN, ANGLE_MAX);
        token = strtok(nullptr, ",");
    }
    return (count == 5);
}

void applyAngles(const int angles[5]) {
    for (int i = 0; i < 5; i++) {
        int a = SERVO_MIRROR[i] ? (ANGLE_MAX + ANGLE_MIN - angles[i]) : angles[i];
        g_servos[i].write(a);
    }
}

// Hold last position without PWM jitter — detach releases the signal pin
void freezeServos() {
    for (int i = 0; i < 5; i++) {
        g_servos[i].detach();
    }
}
