// Runs the unchanged sketch on a computer against imitations of the two wind sensors, the Ping2
// and the clock, and prints what the Jetson would get. run_test.py builds it and checks the lines.
//
//   fake_board [share of damaged bytes] [address]
//
// With a second argument the direction sensor still has the factory address and is alone on the
// bus.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <utility>
#include <vector>

#define F(x) x
#define LOW 0
#define HIGH 1
#define INPUT 0
#define OUTPUT 1

static unsigned long now_us = 0;
static int pins[70];

unsigned long millis() { return now_us / 1000; }
void pinMode(int, int) {}
void digitalWrite(int p, int v) { pins[p] = v; }
int digitalRead(int p) { return pins[p]; }

char *dtostrf(double v, signed char w, unsigned char p, char *s)
{
  sprintf(s, "%*.*f", w, p, v);
  return s;
}

// Serial port with a wire delay per byte.
struct Port
{
  long baud = 0;
  std::deque<std::pair<unsigned long, uint8_t>> in;
  std::vector<uint8_t> sent;
  std::string text;

  void begin(long b) { baud = b; }

  int available()
  {
    int n = 0;
    for (auto & q : in) {
      if (q.first > now_us) {
        break;
      }
      n++;
    }
    return n;
  }

  int read()
  {
    if (!available()) {
      return -1;
    }
    int c = in.front().second;
    in.pop_front();
    return c;
  }

  size_t write(const uint8_t *b, size_t n)
  {
    sent.insert(sent.end(), b, b + n);
    return n;
  }

  void flush() { now_us += sent.size() * 10000000ul / baud; }

  void answer(const std::vector<uint8_t> & b, unsigned long wait)
  {
    unsigned long t = now_us + wait;
    for (uint8_t c : b) {
      t += 10000000ul / baud;
      in.push_back({t, c});
    }
  }

  void print(const char *s) { text += s; }
  void print(char c) { text += c; }
  void println(const char *s)
  {
    text += s;
    text += "\r\n";
  }
} Serial, Serial1, Serial2;

#include "../jaladhi_atmega2560/jaladhi_atmega2560.ino"

// Written a second time on purpose, to check the one in the sketch.
static uint16_t crc(const std::vector<uint8_t> & b)
{
  uint16_t c = 0xFFFF;
  for (uint8_t q : b) {
    c ^= q;
    for (int k = 0; k < 8; k++) {
      bool odd = c & 1;
      c >>= 1;
      if (odd) {
        c ^= 0xA001;
      }
    }
  }
  return c;
}

int main(int argc, char **argv)
{
  srand(4);
  const double bad = argc > 1 ? atof(argv[1]) : 0;
  const bool alone = argc > 2;
  uint8_t direction_address = alone ? 1 : 2;
  auto noise = [&](std::vector<uint8_t> b) {
      for (auto & q : b) {
        if (rand() < bad * RAND_MAX) {
          q ^= 1 << rand() % 8;
        }
      }
      return b;
    };
  setup();
  if (alone) {
    for (char c : std::string("address 2\n")) {
      Serial.in.push_back({0, (uint8_t)c});
    }
  }
  for (int step = 0; step < 200000; step++) {  // 20 s
    now_us += 100;
    loop();
    if (Serial1.sent.size() >= 8) {
      std::vector<uint8_t> q(Serial1.sent.begin(), Serial1.sent.begin() + 8);
      Serial1.sent.clear();
      uint16_t c = crc({q.begin(), q.begin() + 6});
      if (q[6] != (c & 255) || q[7] != c >> 8) {
        puts("wrong CRC");
        return 1;
      }
      std::vector<uint8_t> a;
      if (q[1] == 6 && q[0] == direction_address) {
        a = q;
        direction_address = q[5];
        a.resize(6);
      } else if (q[1] == 3 && q[0] == 1 && q[3] == 0 && !alone) {
        a = {1, 3, 2, 0x00, 0x2C};  // 4.4 m/s
      } else if (q[1] == 3 && q[0] == direction_address && q[3] == 1) {
        a = {direction_address, 3, 2, 0x00, 0xE1};  // 225 degrees
      }
      if (!a.empty()) {
        c = crc(a);
        a.push_back(c & 255);
        a.push_back(c >> 8);
        Serial1.answer(noise(a), 8000);
      }
    }
    if (Serial2.sent.size() >= 12) {
      // from the documentation of the Ping protocol
      const uint8_t want[12] = {
        0x42, 0x52, 0x02, 0x00, 0x06, 0x00, 0x00, 0x00, 0xBB, 0x04, 0x5B, 0x01};
      if (memcmp(Serial2.sent.data(), want, 12)) {
        puts("wrong Ping request");
        return 1;
      }
      Serial2.sent.clear();
      uint32_t mm = 36940;
      std::vector<uint8_t> a = {
        'B', 'R', 5, 0, 0xBB, 0x04, 1, 0,
        (uint8_t)mm, (uint8_t)(mm >> 8), (uint8_t)(mm >> 16), (uint8_t)(mm >> 24), 96};
      uint16_t s = 0;
      for (uint8_t q : a) {
        s += q;
      }
      a.push_back(s & 255);
      a.push_back(s >> 8);
      Serial2.answer(noise(a), 30000);
    }
  }
  fputs(Serial.text.c_str(), stdout);
  printf("address of the direction sensor: %d\n", direction_address);
}
