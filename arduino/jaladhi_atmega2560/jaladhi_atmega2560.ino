// Low-level sensors of Jaladhi on the ATmega2560 (Arduino Mega 2560).
//
//   Serial   USB to the Jetson Nano, 115200 baud, lines of NMEA 0183 (see jaladhi_control/nmea.py)
//   Serial1  RS485 through a MAX485, 4800 baud 8N1, Modbus RTU: RS-FSJT-N01 (wind speed,
//            address 1) and RS-FXJT-N01 (wind direction, address 2)
//   Serial2  Blue Robotics Ping2, 115200 baud 8N1, Ping protocol
//
// Both wind sensors leave the factory with address 1. Give the direction sensor address 2 first:
// connect it alone, send "alamat 2" over USB, switch it off and on.
//
// The Ping2 works with 3.3 V logic and stands 5 V, so no level shifter is needed. It draws up to
// 0.9 A for a moment, so feed it from its own 5 V supply.

#include "protokol.h"

const uint8_t PIN_ARAH = 22;  // DE and RE of the MAX485 together: HIGH = send
const uint8_t PIN_LED = 13;  // blinks when both wind sensors and the sonar answer
const uint8_t ALAMAT_LAJU = 1, ALAMAT_ARAH = 2;
const float SENSOR_BAWAH_AIR = 0.14;  // m, transducer below the water line
const unsigned long BATAS = 120;  // ms to wait for an answer

enum Giliran { TANYA_LAJU, TUNGGU_LAJU, TANYA_ARAH, TUNGGU_ARAH };

ModbusReader angin;
PingReader sonar;
uint16_t laju = 0;  // 0.1 m/s
uint16_t arah = 0;  // degrees from the bow, clockwise
unsigned long laju_kapan = 0, arah_kapan = 0, dalam_kapan = 0;
unsigned long tanya_kapan = 0, ping_kapan = 0, kirim_kapan = 0;
uint8_t giliran = TANYA_LAJU;
char perintah[24];
uint8_t panjang = 0;

void kirim_modbus(const uint8_t *b, uint8_t n)
{
  while (Serial1.available()) {
    Serial1.read();
  }
  digitalWrite(PIN_ARAH, HIGH);
  Serial1.write(b, n);
  Serial1.flush();  // until the last bit has left
  digitalWrite(PIN_ARAH, LOW);
}

void tanya(uint8_t alamat, uint16_t daftar)
{
  uint8_t b[8];
  angin.expect(alamat, 1);
  kirim_modbus(b, modbus_read(b, alamat, daftar, 1));
  tanya_kapan = millis();
}

void baca_angin()
{
  while (Serial1.available()) {
    angin.add(Serial1.read());
  }
  const unsigned long lama = millis() - tanya_kapan;
  if (giliran == TANYA_LAJU && lama > 100) {
    tanya(ALAMAT_LAJU, 0x0000);
    giliran = TUNGGU_LAJU;
  } else if (giliran == TUNGGU_LAJU && angin.ready()) {
    laju = angin.value(0);
    laju_kapan = millis();
    giliran = TANYA_ARAH;
  } else if (giliran == TANYA_ARAH && lama > 100) {
    tanya(ALAMAT_ARAH, 0x0001);
    giliran = TUNGGU_ARAH;
  } else if (giliran == TUNGGU_ARAH && angin.ready()) {
    arah = angin.value(0);
    arah_kapan = millis();
    giliran = TANYA_LAJU;
  } else if (giliran == TUNGGU_LAJU && lama > BATAS) {
    giliran = TANYA_ARAH;  // no answer: go on with the other sensor
  } else if (giliran == TUNGGU_ARAH && lama > BATAS) {
    giliran = TANYA_LAJU;
  }
}

void baca_sonar()
{
  while (Serial2.available()) {
    if (sonar.add(Serial2.read())) {
      dalam_kapan = millis();
    }
  }
  if (millis() - ping_kapan > 200) {
    uint8_t b[12];
    Serial2.write(b, ping_request(b, PING_DISTANCE_SIMPLE));
    ping_kapan = millis();
  }
}

bool baru(unsigned long kapan)
{
  return kapan && millis() - kapan < 1500;
}

void kirim_nmea()
{
  char isi[40], a[10], b[10];
  const bool ada_angin = baru(laju_kapan) && baru(arah_kapan), ada_dalam = baru(dalam_kapan);
  if (ada_angin) {
    dtostrf(laju / 10.0, 1, 1, a);
    snprintf(isi, sizeof isi, "WIMWV,%u.0,R,%s,M,A", arah % 360, a);
    nmea_line(Serial, isi);
  }
  if (ada_dalam && sonar.confidence() >= 50) {
    dtostrf(sonar.distance_mm() / 1000.0, 1, 2, a);
    dtostrf(SENSOR_BAWAH_AIR, 1, 2, b);
    snprintf(isi, sizeof isi, "SDDPT,%s,%s", a, b);
    nmea_line(Serial, isi);
  }
  digitalWrite(PIN_LED, ada_angin && ada_dalam ? !digitalRead(PIN_LED) : LOW);
}

// "alamat 2": new Modbus address for the one wind sensor that is connected
void jalankan_perintah()
{
  int alamat = 0;
  if (sscanf(perintah, "alamat %d", &alamat) == 1 && alamat >= 1 && alamat <= 247) {
    uint8_t b[8];
    kirim_modbus(b, modbus_write(b, ALAMAT_LAJU, MODBUS_ADDRESS_REGISTER, alamat));
    Serial.println(F("alamat dikirim, matikan lalu nyalakan sensornya"));
  }
}

void baca_perintah()
{
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      perintah[panjang] = 0;
      jalankan_perintah();
      panjang = 0;
    } else if (panjang < sizeof perintah - 1) {
      perintah[panjang++] = c;
    }
  }
}

void setup()
{
  pinMode(PIN_ARAH, OUTPUT);
  digitalWrite(PIN_ARAH, LOW);
  pinMode(PIN_LED, OUTPUT);
  Serial.begin(115200);
  Serial1.begin(4800);
  Serial2.begin(115200);
}

void loop()
{
  baca_angin();
  baca_sonar();
  baca_perintah();
  if (millis() - kirim_kapan >= 500) {  // twice a second, like the simulation
    kirim_kapan = millis();
    kirim_nmea();
  }
}
