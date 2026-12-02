/*
  PART 1 firmware v2: VLC tag on the Arduino Nano 33 BLE Sense.
  Wiring (see Part 1 schematic):
    D2 -> R1 2.2k -> BC547 base (LED driver)
    D3 -> reed switch or wire -> GND   (closed = LOW = item on rod)

  TEST_MODE 0 : normal use. A reed/wire state change sends the item ID as a
                Manchester-coded light burst, repeated REPEATS times.
  TEST_MODE 1 : measurement mode. Send the character 'g' over USB serial and the
                tag sends exactly TEST_BURSTS bursts (alternating LIFTED/RETURNED),
                then prints "TEST DONE bursts=N repeats=R". tools/vlc_measure.py
                uses this to know exactly how many frames were transmitted.
*/
#include <Arduino.h>
#include "vlc_frame.h"

#define LED_PIN       2
#define REED_PIN      3

#define ITEM_ID       0x0001   // change per tag
#define REPEATS       4        // frames per burst
#define TEST_MODE     0        // 1 = measurement mode, 0 = reed switch mode
#define TEST_BURSTS   20       // bursts per measurement run
#define TEST_GAP_MS   600      // pause between bursts in test mode

static bool stableLifted = false;
static bool lastRaw = false;
static uint32_t tChange = 0;

// Sends one frame. Chip timing is scheduled against micros() so it does not drift.
static void sendFrame(uint16_t id, uint8_t status) {
    uint8_t bits[VLC_FRAME_BITS];
    int n = vlc_build_bits(id, status, bits);

    uint32_t t = micros();
    for (int i = 0; i < n; i++) {
        uint8_t first = bits[i] ? 1 : 0;      // bit 1 -> chips 1,0 ; bit 0 -> chips 0,1
        digitalWrite(LED_PIN, first);
        t += VLC_CHIP_US;
        while ((int32_t)(micros() - t) < 0) {}
        digitalWrite(LED_PIN, first ? 0 : 1);
        t += VLC_CHIP_US;
        while ((int32_t)(micros() - t) < 0) {}
    }
    digitalWrite(LED_PIN, LOW);
}

static void sendBurst(uint16_t id, uint8_t status) {
    Serial.print("TX item 0x");
    Serial.print(id, HEX);
    Serial.println(status ? " LIFTED" : " RETURNED");
    for (int r = 0; r < REPEATS; r++) {
        sendFrame(id, status);
        if (r < REPEATS - 1) delay(random(30, 120));   // random gap against collisions
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    pinMode(REED_PIN, INPUT_PULLUP);
    randomSeed(analogRead(A0));

    lastRaw = stableLifted = (digitalRead(REED_PIN) == HIGH);  // no event at boot
    Serial.println("VLC tag ready");
#if TEST_MODE
    Serial.println("TEST_MODE: send 'g' to start a measurement run");
#endif
}

void loop() {
#if TEST_MODE
    if (Serial.available()) {
        char c = (char)Serial.read();
        if (c == 'g') {
            Serial.println("TEST START");
            for (int i = 0; i < TEST_BURSTS; i++) {
                sendBurst(ITEM_ID, (i % 2) ? 0 : 1);   // alternate so repeats of one burst never merge with the next
                delay(TEST_GAP_MS);
            }
            Serial.print("TEST DONE bursts=");
            Serial.print(TEST_BURSTS);
            Serial.print(" repeats=");
            Serial.println(REPEATS);
        }
    }
#else
    bool raw = (digitalRead(REED_PIN) == HIGH);          // HIGH = magnet away = lifted
    if (raw != lastRaw) {
        lastRaw = raw;
        tChange = millis();
    }
    if (raw != stableLifted && (millis() - tChange) > 30) {   // 30 ms debounce
        stableLifted = raw;
        sendBurst(ITEM_ID, stableLifted ? 1 : 0);
    }
#endif
}
