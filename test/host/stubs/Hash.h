// SHA-1 (FIPS 180-4), replaces the library of the Arduino core
#pragma once
#include <stdint.h>
#include <string.h>
#include <string>

inline void sha1(const char *data, uint32_t size, uint8_t hash[20]) {
  auto rotate = [](uint32_t v, int n) { return (v << n) | (v >> (32 - n)); };
  uint32_t h[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
  std::string text(data, size);
  text += (char)0x80;
  while (text.size() % 64 != 56) text += (char)0;
  for (int i = 7; i >= 0; i--) text += (char)(((uint64_t)size * 8) >> (8 * i));
  for (size_t block = 0; block < text.size(); block += 64) {
    uint32_t w[80];
    for (int i = 0; i < 80; i++) {
      const uint8_t *p = (const uint8_t *)text.data() + block + 4 * i;
      w[i] = i < 16 ? ((uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]) : rotate(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (int i = 0; i < 80; i++) {
      uint32_t f = i < 20 ? ((b & c) | (~b & d)) + 0x5A827999 : i < 40 ? (b ^ c ^ d) + 0x6ED9EBA1 : i < 60 ? ((b & c) | (b & d) | (c & d)) + 0x8F1BBCDC : (b ^ c ^ d) + 0xCA62C1D6;
      uint32_t t = rotate(a, 5) + f + e + w[i];
      e = d; d = c; c = rotate(b, 30); b = a; a = t;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
  }
  for (int i = 0; i < 20; i++) hash[i] = h[i / 4] >> (24 - 8 * (i % 4));
}
