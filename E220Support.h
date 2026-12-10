#pragma once

#include <Arduino.h>
#include "RadioConfig.h"

inline bool waitForE220Ready(uint32_t timeoutMs = 1000) {
  uint32_t startedAt = millis();
  while (digitalRead(LORA_AUX_PIN) == LOW) {
    if (millis() - startedAt >= timeoutMs) {
      return false;
    }
    delay(1);
  }
  return true;
}

inline bool readE220Registers(HardwareSerial &radio, uint8_t registers[8]) {
  digitalWrite(LORA_M0_PIN, HIGH);
  digitalWrite(LORA_M1_PIN, HIGH);
  delay(40);
  bool success = waitForE220Ready();

  if (success) {
    while (radio.available() > 0) {
      radio.read();
    }
    const uint8_t command[] = {0xC1, 0x00, 0x08};
    radio.write(command, sizeof(command));
    radio.flush();
    success = waitForE220Ready(1000);
  }

  uint8_t response[11];
  size_t received = 0;
  uint32_t startedAt = millis();
  while (success && received < sizeof(response) &&
         millis() - startedAt < 1000) {
    if (radio.available() > 0) {
      response[received++] = static_cast<uint8_t>(radio.read());
    } else {
      delay(1);
    }
  }

  success = success && received == sizeof(response) &&
            response[0] == 0xC1 && response[1] == 0x00 &&
            response[2] == 0x08;
  if (success) {
    for (size_t index = 0; index < 8; index++) {
      registers[index] = response[index + 3];
    }
  }

  digitalWrite(LORA_M0_PIN, LOW);
  digitalWrite(LORA_M1_PIN, LOW);
  delay(40);
  return success && waitForE220Ready();
}

// E220-400T22D: REG3 (0x05), bit 7 = RSSI byte.
// C2 changes only the temporary register, not the saved configuration.
inline bool enableE220RssiByte(HardwareSerial &radio, uint8_t registers[8]) {
  if (registers[5] & 0x80) {
    return true;
  }

  const uint8_t updated = registers[5] | 0x80;
  digitalWrite(LORA_M0_PIN, HIGH);
  digitalWrite(LORA_M1_PIN, HIGH);
  delay(40);
  bool success = waitForE220Ready();

  if (success) {
    while (radio.available() > 0) {
      radio.read();
    }
    const uint8_t command[] = {0xC2, 0x05, 0x01, updated};
    radio.write(command, sizeof(command));
    radio.flush();

    uint8_t response[4];
    size_t received = 0;
    uint32_t startedAt = millis();
    while (received < sizeof(response) && millis() - startedAt < 1000) {
      if (radio.available() > 0) {
        response[received++] = static_cast<uint8_t>(radio.read());
      } else {
        delay(1);
      }
    }
    success = received == sizeof(response) &&
              response[0] == 0xC1 && response[1] == 0x05 &&
              response[2] == 0x01 && response[3] == updated;
  }

  bool ready = waitForE220Ready();
  digitalWrite(LORA_M0_PIN, LOW);
  digitalWrite(LORA_M1_PIN, LOW);
  delay(40);
  if (!success || !ready || !waitForE220Ready()) {
    return false;
  }

  uint8_t verifiedRegisters[8];
  if (!readE220Registers(radio, verifiedRegisters)) {
    return false;
  }
  bool unchanged = verifiedRegisters[5] == updated;
  for (size_t index = 0; index < 8; index++) {
    if (index != 5 && verifiedRegisters[index] != registers[index]) {
      unchanged = false;
    }
    registers[index] = verifiedRegisters[index];
  }
  return unchanged;
}

inline void printE220Configuration(const uint8_t registers[8]) {
  static const uint32_t uartBaudRates[] = {
      1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200};
  static const char *airDataRates[] = {
      "2.4", "2.4", "2.4", "4.8", "9.6", "19.2", "38.4", "62.5"};
  static const uint8_t transmitPowers[] = {22, 17, 13, 10};
  static const uint16_t subPacketSizes[] = {200, 128, 64, 32};

  static const char *serialFormats[] = {"8N1", "8O1", "8E1", "8N1"};
  Serial.print("# E220-400T22D address=");
  Serial.print(registers[0], HEX);
  Serial.print(':');
  Serial.print(registers[1], HEX);
  Serial.print(" UART=");
  Serial.print(uartBaudRates[(registers[2] >> 5) & 0x07]);
  Serial.print(" format=");
  Serial.print(serialFormats[(registers[2] >> 3) & 0x03]);
  Serial.print(" air_rate_kbps=");
  Serial.print(airDataRates[registers[2] & 0x07]);
  Serial.print(" sub_packet_bytes=");
  Serial.print(subPacketSizes[(registers[3] >> 6) & 0x03]);
  Serial.print(" ambient_rssi_enable=");
  Serial.print((registers[3] & 0x20) ? "ON" : "OFF");
  Serial.print(" tx_power_dbm=");
  Serial.print(transmitPowers[registers[3] & 0x03]);
  Serial.print(" channel=");
  Serial.print(registers[4]);
  Serial.print(" frequency_mhz=");
  Serial.print(410.125f + registers[4], 3);
  Serial.print(" transmission=");
  Serial.print((registers[5] & 0x40) ? "FIXED" : "TRANSPARENT");
  Serial.print(" rssi_byte=");
  Serial.println((registers[5] & 0x80) ? "ON" : "OFF");

  Serial.print("# Registers:");
  for (size_t index = 0; index < 8; index++) {
    Serial.print(' ');
    if (registers[index] < 0x10) Serial.print('0');
    Serial.print(registers[index], HEX);
  }
  Serial.println();
}
