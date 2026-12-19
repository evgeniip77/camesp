// Sensor calibration for Camera Platform V4.8-24V (Arduino Nano, same wiring as the controller).
// Motors are NEVER driven: all BTS7960 PWM pins are held LOW. Serial Monitor 115200, line ending any.
//
// Sensors: AS5600 analog out, burned once to OUTS=1 (10..90%) with AS5600_OTP_Programmer_V1, like V4.8.
// Step 1 - sensor range (before mounting a sensor, or with the shaft free to turn a full turn):
//   send R, turn each sensor shaft slowly through two full turns, send M.
//   Enter the printed MIN/MAX into tiltL/tiltR/pan in Camera_Platform_Controller_V4_8_24V.cpp
//   and into RAW_MIN/RAW_MAX below (they must match the controller, or the zero check fails).
// Step 2 - zero (sensors mounted, platform at mechanical 0/0: TILT level, PAN centred):
//   send P to see live values, then Z to write the zero record to EEPROM, then L to read it back.
// Then upload the controller. It prints "EEPROM ZERO LOADED" and the same three numbers on boot.
#include <Arduino.h>
#include <EEPROM.h>

const uint8_t SENSORS[3] = {A0, A1, A2};            // TILT L, TILT R, PAN
const char *const NAMES[3] = {"TILT L", "TILT R", "PAN   "};
const uint8_t MOTOR_PINS[6] = {5, 3, 6, 9, 10, 11};  // BTS7960 RPWM/LPWM of all three drivers
// Same as Motor.rawMin/rawMax in the controller (enter the measured values here too).
const int RAW_MIN[3] = {100, 103, 104};
const int RAW_MAX[3] = {949, 952, 952};
// Record format = controller loadZero(): 'C','P','2',version, L,R,P (uint16 LE), CRC16-CCITT of bytes 0..9.
const int EEPROM_BASE = 32;
const uint8_t RECORD_SIZE = 12, RECORD_VERSION = 1;

int seenMin[3], seenMax[3];
bool live = false;
unsigned long lastPrint = 0;

int readMedian(uint8_t pin) {
    int v[9];
    analogRead(pin);
    for (uint8_t i = 0; i < 9; ++i) v[i] = analogRead(pin);
    for (uint8_t i = 0; i < 8; ++i)
        for (uint8_t j = i + 1; j < 9; ++j)
            if (v[j] < v[i]) { int t = v[i]; v[i] = v[j]; v[j] = t; }
    return v[4];
}
uint16_t crc16(const uint8_t *data, uint8_t size) {
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 0; i < size; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8; ++bit)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}
void put16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
uint16_t get16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }

void resetRange() {
    for (uint8_t i = 0; i < 3; ++i) { seenMin[i] = 1023; seenMax[i] = 0; }
}
void printRange() {
    for (uint8_t i = 0; i < 3; ++i) {
        Serial.print(NAMES[i]); Serial.print(F("  MIN=")); Serial.print(seenMin[i]);
        Serial.print(F("  MAX=")); Serial.print(seenMax[i]);
        // AS5600 burned to OUTS=1 gives ~10..90% (V4.8: ~100..950). Near 0/1023 = OUTS=0 (not burned) or a bad wire.
        if (seenMin[i] < 50 || seenMax[i] > 990) Serial.print(F("  <- NOT 10..90%: AS5600 NOT BURNED (OUTS=1)?"));
        Serial.println();
    }
    Serial.println(F("Controller: Motor tiltL/tiltR/pan = {..., rawMin, rawMax, ...}"));
}
void printLive(const int *raw) {
    for (uint8_t i = 0; i < 3; ++i) {
        Serial.print(NAMES[i]); Serial.print('='); Serial.print(raw[i]); Serial.print(F("  "));
    }
    Serial.println();
}
bool readRecord(bool report) {
    uint8_t b[RECORD_SIZE];
    for (uint8_t i = 0; i < RECORD_SIZE; ++i) b[i] = EEPROM.read(EEPROM_BASE + i);
    const bool ok = b[0] == 'C' && b[1] == 'P' && b[2] == '2' && b[3] == RECORD_VERSION &&
                    crc16(b, 10) == get16(b + 10);
    if (report) {
        if (!ok) { Serial.println(F("EEPROM: NO VALID ZERO RECORD")); return false; }
        Serial.print(F("EEPROM ZERO  L=")); Serial.print(get16(b + 4));
        Serial.print(F("  R=")); Serial.print(get16(b + 6));
        Serial.print(F("  P=")); Serial.println(get16(b + 8));
    }
    return ok;
}
void writeZero(const int *raw) {
    for (uint8_t i = 0; i < 3; ++i)
        if (raw[i] < RAW_MIN[i] || raw[i] > RAW_MAX[i]) {
            Serial.print(NAMES[i]); Serial.println(F(" OUTSIDE RAW_MIN..RAW_MAX - ZERO NOT WRITTEN"));
            return;
        }
    uint8_t b[RECORD_SIZE] = {'C', 'P', '2', RECORD_VERSION};
    put16(b + 4, raw[0]); put16(b + 6, raw[1]); put16(b + 8, raw[2]);
    put16(b + 10, crc16(b, 10));
    for (uint8_t i = 0; i < RECORD_SIZE; ++i) EEPROM.update(EEPROM_BASE + i, b[i]);
    Serial.println(F("ZERO WRITTEN"));
    readRecord(true);
}

void setup() {
    for (uint8_t i = 0; i < 6; ++i) { digitalWrite(MOTOR_PINS[i], LOW); pinMode(MOTOR_PINS[i], OUTPUT); }
    Serial.begin(115200);
    resetRange();
    Serial.println(F("SENSOR CALIBRATION 24V - MOTORS OFF"));
    Serial.println(F("R=reset range  M=show range  P=live on/off  Z=write zero (platform at 0/0)  L=read EEPROM"));
    readRecord(true);
}

void loop() {
    int raw[3];
    for (uint8_t i = 0; i < 3; ++i) {
        raw[i] = readMedian(SENSORS[i]);
        if (raw[i] < seenMin[i]) seenMin[i] = raw[i];
        if (raw[i] > seenMax[i]) seenMax[i] = raw[i];
    }
    if (live && millis() - lastPrint >= 200) { lastPrint = millis(); printLive(raw); }
    if (!Serial.available()) return;
    char c = Serial.read(); if (c >= 'a' && c <= 'z') c -= 32;
    if (c == 'R') { resetRange(); Serial.println(F("RANGE RESET - TURN THE SHAFTS")); }
    else if (c == 'M') printRange();
    else if (c == 'P') live = !live;
    else if (c == 'Z') writeZero(raw);
    else if (c == 'L') readRecord(true);
}
