// Low-level sensors of Jaladhi on the ATmega2560 (Arduino Mega 2560).
//
//   Serial   USB to the Jetson Nano, 115200 baud, lines of NMEA 0183 (see jaladhi_control/nmea.py)
//   Serial1  RS485 through a MAX485, 4800 baud 8N1, Modbus RTU: RS-FSJT-N01 (wind speed,
//            address 1) and RS-FXJT-N01 (wind direction, address 2)
//   Serial2  Blue Robotics Ping2, 115200 baud 8N1, Ping protocol
//
// Both wind sensors leave the factory with address 1. Give the direction sensor address 2 first:
// connect it alone, send "address 2" over USB, switch it off and on.
//
// The Ping2 works with 3.3 V logic and stands 5 V, so no level shifter is needed. It draws up to
// 0.9 A for a moment, so feed it from its own 5 V supply.

#include "protocol.h"

const uint8_t PIN_SEND = 22;  // DE and RE of the MAX485 together: HIGH = send
const uint8_t PIN_LED = 13;  // blinks when both wind sensors and the sonar answer
const uint8_t ADDRESS_SPEED = 1, ADDRESS_DIRECTION = 2;
const float SONAR_DEPTH = 0.14;  // m, transducer below the water line
const unsigned long ANSWER_TIME = 120;  // ms to wait for an answer

enum Step { ASK_SPEED, WAIT_SPEED, ASK_DIRECTION, WAIT_DIRECTION };

ModbusReader wind;
PingReader sonar;
uint16_t speed = 0;  // 0.1 m/s
uint16_t direction = 0;  // degrees from the bow, clockwise
unsigned long speed_time = 0, direction_time = 0, depth_time = 0;
unsigned long ask_time = 0, ping_time = 0, send_time = 0;
uint8_t step = ASK_SPEED;
char command[24];
uint8_t command_length = 0;

void send_modbus(const uint8_t *b, uint8_t n)
{
  while (Serial1.available()) {
    Serial1.read();
  }
  digitalWrite(PIN_SEND, HIGH);
  Serial1.write(b, n);
  Serial1.flush();  // until the last bit has left
  digitalWrite(PIN_SEND, LOW);
}

void ask(uint8_t address, uint16_t reg)
{
  uint8_t b[8];
  wind.expect(address, 1);
  send_modbus(b, modbus_read(b, address, reg, 1));
  ask_time = millis();
}

void read_wind()
{
  while (Serial1.available()) {
    wind.add(Serial1.read());
  }
  const unsigned long elapsed = millis() - ask_time;
  if (step == ASK_SPEED && elapsed > 100) {
    ask(ADDRESS_SPEED, 0x0000);
    step = WAIT_SPEED;
  } else if (step == WAIT_SPEED && wind.ready()) {
    speed = wind.value(0);
    speed_time = millis();
    step = ASK_DIRECTION;
  } else if (step == ASK_DIRECTION && elapsed > 100) {
    ask(ADDRESS_DIRECTION, 0x0001);
    step = WAIT_DIRECTION;
  } else if (step == WAIT_DIRECTION && wind.ready()) {
    direction = wind.value(0);
    direction_time = millis();
    step = ASK_SPEED;
  } else if (step == WAIT_SPEED && elapsed > ANSWER_TIME) {
    step = ASK_DIRECTION;  // no answer: go on with the other sensor
  } else if (step == WAIT_DIRECTION && elapsed > ANSWER_TIME) {
    step = ASK_SPEED;
  }
}

void read_sonar()
{
  while (Serial2.available()) {
    if (sonar.add(Serial2.read())) {
      depth_time = millis();
    }
  }
  if (millis() - ping_time > 200) {
    uint8_t b[12];
    Serial2.write(b, ping_request(b, PING_DISTANCE_SIMPLE));
    ping_time = millis();
  }
}

bool fresh(unsigned long when)
{
  return when && millis() - when < 1500;
}

void send_nmea()
{
  char line[40], a[10], b[10];
  const bool wind_ok = fresh(speed_time) && fresh(direction_time), depth_ok = fresh(depth_time);
  if (wind_ok) {
    dtostrf(speed / 10.0, 1, 1, a);
    snprintf(line, sizeof line, "WIMWV,%u.0,R,%s,M,A", direction % 360, a);
    nmea_line(Serial, line);
  }
  if (depth_ok && sonar.confidence() >= 50) {
    dtostrf(sonar.distance_mm() / 1000.0, 1, 2, a);
    dtostrf(SONAR_DEPTH, 1, 2, b);
    snprintf(line, sizeof line, "SDDPT,%s,%s", a, b);
    nmea_line(Serial, line);
  }
  digitalWrite(PIN_LED, wind_ok && depth_ok ? !digitalRead(PIN_LED) : LOW);
}

// "address 2": new Modbus address for the one wind sensor that is connected
void run_command()
{
  int address = 0;
  if (sscanf(command, "address %d", &address) == 1 && address >= 1 && address <= 247) {
    uint8_t b[8];
    send_modbus(b, modbus_write(b, ADDRESS_SPEED, MODBUS_ADDRESS_REGISTER, address));
    Serial.println(F("address sent, switch the sensor off and on"));
  }
}

void read_command()
{
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      command[command_length] = 0;
      run_command();
      command_length = 0;
    } else if (command_length < sizeof command - 1) {
      command[command_length++] = c;
    }
  }
}

void setup()
{
  pinMode(PIN_SEND, OUTPUT);
  digitalWrite(PIN_SEND, LOW);
  pinMode(PIN_LED, OUTPUT);
  Serial.begin(115200);
  Serial1.begin(4800);
  Serial2.begin(115200);
}

void loop()
{
  read_wind();
  read_sonar();
  read_command();
  if (millis() - send_time >= 500) {  // twice a second, like the simulation
    send_time = millis();
    send_nmea();
  }
}
