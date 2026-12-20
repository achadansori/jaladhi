// Modbus RTU, Ping protocol and NMEA 0183 without any library, so that the same code can be
// tested on a computer (arduino/test).
#pragma once
#include <stdint.h>

// Modbus RTU

const uint16_t MODBUS_ADDRESS_REGISTER = 0x07D0;  // Renke sensors keep their own address here

inline uint16_t modbus_crc(const uint8_t *b, uint8_t n)
{
  uint16_t c = 0xFFFF;
  for (uint8_t i = 0; i < n; i++) {
    c ^= b[i];
    for (uint8_t k = 0; k < 8; k++) {
      c = c & 1 ? (c >> 1) ^ 0xA001 : c >> 1;
    }
  }
  return c;
}

inline uint8_t modbus_frame(
  uint8_t *b, uint8_t address, uint8_t function, uint16_t reg, uint16_t value)
{
  b[0] = address;
  b[1] = function;
  b[2] = reg >> 8;
  b[3] = reg & 255;
  b[4] = value >> 8;
  b[5] = value & 255;
  uint16_t c = modbus_crc(b, 6);
  b[6] = c & 255;  // low byte first
  b[7] = c >> 8;
  return 8;
}

inline uint8_t modbus_read(uint8_t *b, uint8_t address, uint16_t reg, uint16_t count)
{
  return modbus_frame(b, address, 0x03, reg, count);
}

inline uint8_t modbus_write(uint8_t *b, uint8_t address, uint16_t reg, uint16_t value)
{
  return modbus_frame(b, address, 0x06, reg, value);
}

// Collects the answer to one question: address, 03, number of bytes, data, CRC.
class ModbusReader
{
  uint8_t b_[16], n_ = 0, address_ = 0, count_ = 0;
  bool ready_ = false;

public:
  void expect(uint8_t address, uint8_t count)
  {
    address_ = address;
    count_ = count;
    n_ = 0;
    ready_ = false;
  }

  void add(uint8_t c)
  {
    if (ready_ || !count_) {
      return;
    }
    b_[n_++] = c;
    if ((n_ == 1 && c != address_) || (n_ == 2 && c != 0x03) || (n_ == 3 && c != 2 * count_)) {
      n_ = c == address_ ? 1 : 0;
      b_[0] = c;
      return;
    }
    if (n_ < 5 + 2 * count_) {
      return;
    }
    ready_ = modbus_crc(b_, n_ - 2) == (uint16_t)(b_[n_ - 2] | b_[n_ - 1] << 8);
    n_ = 0;
  }

  bool ready() const { return ready_; }
  uint16_t value(uint8_t i) const { return (uint16_t)b_[3 + 2 * i] << 8 | b_[4 + 2 * i]; }
};

// Ping protocol: 'B' 'R', length, message, source, destination, data, sum of all bytes. Numbers
// are little endian.

const uint16_t PING_GENERAL_REQUEST = 6, PING_DISTANCE_SIMPLE = 1211;

inline uint8_t ping_request(uint8_t *b, uint16_t message)
{
  const uint8_t q[10] = {
    'B', 'R', 2, 0, PING_GENERAL_REQUEST, 0, 0, 0,
    (uint8_t)(message & 255), (uint8_t)(message >> 8)};
  uint16_t sum = 0;
  for (uint8_t i = 0; i < 10; i++) {
    b[i] = q[i];
    sum += q[i];
  }
  b[10] = sum & 255;
  b[11] = sum >> 8;
  return 12;
}

// Collects distance_simple: distance in mm (4 bytes) and confidence in percent (1 byte).
class PingReader
{
  uint8_t b_[32], n_ = 0, confidence_ = 0;
  uint32_t distance_ = 0;

public:
  // true when a complete distance has arrived
  bool add(uint8_t c)
  {
    if (n_ == 0 && c != 'B') {
      return false;
    }
    if (n_ == 1 && c != 'R') {
      n_ = c == 'B' ? 1 : 0;
      return false;
    }
    b_[n_++] = c;
    if (n_ < 8) {
      return false;
    }
    uint16_t length = b_[2] | b_[3] << 8;
    if (length > sizeof b_ - 10) {  // some other, long message
      n_ = 0;
      return false;
    }
    if (n_ < length + 10) {
      return false;
    }
    uint16_t sum = 0;
    for (uint8_t i = 0; i < length + 8; i++) {
      sum += b_[i];
    }
    n_ = 0;
    const uint16_t sent = b_[length + 8] | b_[length + 9] << 8;
    if (sum != sent || (b_[4] | b_[5] << 8) != PING_DISTANCE_SIMPLE || length != 5) {
      return false;
    }
    distance_ = (uint32_t)b_[8] | (uint32_t)b_[9] << 8 | (uint32_t)b_[10] << 16 |
      (uint32_t)b_[11] << 24;
    confidence_ = b_[12];
    return true;
  }

  uint32_t distance_mm() const { return distance_; }
  uint8_t confidence() const { return confidence_; }
};

// NMEA 0183

template<class Out>
void nmea_line(Out & out, const char *body)
{
  uint8_t c = 0;
  for (const char *p = body; *p; p++) {
    c ^= (uint8_t)*p;
  }
  const char *hex = "0123456789ABCDEF";
  out.print('$');
  out.print(body);
  out.print('*');
  out.print(hex[c >> 4]);
  out.print(hex[c & 15]);
  out.print("\r\n");
}
