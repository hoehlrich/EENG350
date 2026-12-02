/*
 * EENG350 Final Demo - I2C link test, Arduino side.
 *
 * Checks the Pi -> Arduino link without the motors or the controller.
 * Every message the Pi writes is printed over Serial as raw bytes, followed
 * by what final.ino would make of it, or why it would drop it.
 *
 * Run vision/final.py or vision/send_marker.py on the Pi and watch the
 * serial monitor at 115200 baud. `i2cdetect -y 1` on the Pi should show 08.
 * If messages arrive faster than they can be printed, some are skipped and
 * the next line says how many.
 *
 * I2C protocol (same as final.ino, see ../../../README.md), little-endian
 *     byte 0      MARKER_MSG_ID (0x02)
 *     byte 1      count         markers in this frame, 0 to 3, nearest first
 *     byte 2      seq           frame counter
 *     byte 3-20   3 slots of 6 bytes: angle_cdeg int16 (0.01 deg, + = left),
 *                 distance_mm uint16, arrow (0 unknown, 1 left, 2 right,
 *                 3 none), yaw_deg int8
 *     byte 21     checksum      low byte of the sum of bytes 1 to 20
 *   The Arduino sends nothing back.
 *
 * Hardware
 *   Raspberry Pi GPIO2 (SDA, pin 3)  -> Arduino A4 (SDA)
 *   Raspberry Pi GPIO3 (SCL, pin 5)  -> Arduino A5 (SCL)
 *   Raspberry Pi GND (pin 6)         -> Arduino GND
 */

#include <Wire.h>

const uint8_t I2C_ADDRESS   = 0x08;
const uint8_t MARKER_MSG_ID = 0x02;
const uint8_t MAX_MSG = 32;          // longest message kept for printing (the Wire buffer)
const uint8_t MAX_SEEN = 3;

// Keep the same as in final.ino
struct __attribute__((packed)) Seen {
    int16_t  angle_cdeg;    // camera axis to marker [0.01 deg], positive = left
    uint16_t distance_mm;   // camera to marker along the floor [mm]
    uint8_t  arrow;         // 0 unknown, 1 left, 2 right, 3 none
    int8_t   yaw_deg;       // card yaw, for logs only
};
struct __attribute__((packed)) FrameMsg {
    uint8_t count;          // markers in m[], nearest first
    uint8_t seq;            // frame counter
    Seen    m[MAX_SEEN];
};
const uint8_t MSG_LENGTH = sizeof(FrameMsg) + 2;   // + ID byte + checksum = 22

// Filled by receiveEvent, printed by loop
volatile uint8_t msg[MAX_MSG];
volatile uint8_t msg_len = 0;
volatile bool new_msg = false;
volatile unsigned int skipped = 0;   // messages overwritten before they were printed

// Called when the Pi writes. Stores the bytes for loop() to print.
void receiveEvent(int howMany) {
    uint8_t n = 0;

    if (new_msg) skipped++;
    while (Wire.available()) {
        uint8_t c = Wire.read();
        if (n < MAX_MSG) {
            msg[n] = c;
            n++;
        }
    }
    msg_len = n;
    new_msg = true;
}

void setup() {
    // I2C slave with the internal 5 V pull-ups turned off (the Pi has its own)
    Wire.begin(I2C_ADDRESS);
    digitalWrite(SDA, LOW);
    digitalWrite(SCL, LOW);
    Wire.onReceive(receiveEvent);

    Serial.begin(115200);
    Serial.println(F("Ready! Waiting for I2C messages at address 0x08"));
}

void loop() {
    uint8_t copy[MAX_MSG];
    uint8_t n;
    unsigned int missed;

    if (!new_msg) return;

    // Copy the message with interrupts off so it can't change mid-print
    noInterrupts();
    n = msg_len;
    for (uint8_t i = 0; i < n; i++) {
        copy[i] = msg[i];
    }
    missed = skipped;
    skipped = 0;
    new_msg = false;
    interrupts();

    if (missed > 0) {
        Serial.print(F("("));
        Serial.print(missed);
        Serial.println(F(" not printed)"));
    }
    Serial.print(n);
    Serial.print(F(" bytes:"));
    for (uint8_t i = 0; i < n; i++) {
        Serial.print(F(" "));
        Serial.print(copy[i]);
    }
    Serial.print(F("  -> "));

    // The same three checks as final.ino
    if (n != MSG_LENGTH) {
        Serial.print(F("dropped: wrong length, expected "));
        Serial.println(MSG_LENGTH);
        return;
    }
    if (copy[0] != MARKER_MSG_ID) {
        Serial.println(F("dropped: wrong message ID"));
        return;
    }
    uint8_t sum = 0;
    for (uint8_t i = 1; i < MSG_LENGTH - 1; i++) sum += copy[i];
    if (sum != copy[MSG_LENGTH - 1]) {
        Serial.print(F("dropped: checksum should be "));
        Serial.println(sum);
        return;
    }

    FrameMsg f;
    memcpy(&f, copy + 1, sizeof(FrameMsg));
    Serial.print(F("frame "));
    Serial.print(f.seq);
    if (f.count == 0) {
        Serial.println(F(": no marker"));
        return;
    }
    for (uint8_t i = 0; i < f.count && i < MAX_SEEN; i++) {
        Serial.print(i == 0 ? F(": ") : F("; "));
        Serial.print(f.m[i].angle_cdeg / 100.0, 2);
        Serial.print(F(" deg, "));
        Serial.print(f.m[i].distance_mm / 1000.0, 3);
        Serial.print(F(" m, arrow "));
        uint8_t a = f.m[i].arrow;
        Serial.print(a == 1 ? F("left") : a == 2 ? F("right") : a == 3 ? F("none") : F("unknown"));
    }
    Serial.println();
}
