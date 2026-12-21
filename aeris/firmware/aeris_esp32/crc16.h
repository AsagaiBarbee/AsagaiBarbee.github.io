// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), used on every UART frame
// in both directions. The Pi side (aeris/pi/aeris.py) implements the same CRC.
#pragma once
#include <stddef.h>
#include <stdint.h>

inline uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  while (len--) {
    crc ^= static_cast<uint16_t>(*data++) << 8;
    for (int i = 0; i < 8; i++) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}
