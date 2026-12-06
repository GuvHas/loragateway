#pragma once

#include <cstdint>

// Every LoRa setting the gateway and loratemp nodes must agree on, in one place.
// loratemp has an identical copy (include/radio_profile.h), and a test in
// each repository pins these values: change both together, and flash the
// gateway and every node in the same session. No Arduino headers, so the
// node's airtime math and both radios use the same values.

struct RadioProfile {
  long frequencyHz;
  int spreadingFactor;        // 7-12
  long bandwidthHz;
  int codingRateDenominator;  // 5 means 4/5
  int preambleSymbols;
  uint8_t syncWord;           // 0x12 is the SX127x private default
  bool crc;
};

// 868.1 MHz keeps the whole 125 kHz channel inside the 868.0-868.6 MHz
// sub-band (1 % duty cycle, 25 mW ERP); 868.0 MHz straddled its lower edge.
#ifndef LORA_FREQUENCY_HZ
#define LORA_FREQUENCY_HZ 868100000L
#endif
#ifndef LORA_SPREADING_FACTOR
#define LORA_SPREADING_FACTOR 9
#endif

constexpr RadioProfile kRadioProfile{
    LORA_FREQUENCY_HZ,      // frequencyHz
    LORA_SPREADING_FACTOR,  // spreadingFactor
    125000,                 // bandwidthHz
    5,                      // codingRateDenominator (4/5)
    8,                      // preambleSymbols
    0x12,                   // syncWord
    true,                   // crc
};
