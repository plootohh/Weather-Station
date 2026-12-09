#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <Wire.h>
#include <Petrel.h>
#include <PetrelReadings.h>
#include <bootloader_random.h>

// ============================================================
// CONFIGURATION
// ============================================================

// ---------------------
// Development controls
// ---------------------

constexpr bool waitForSerial = true;  // Wait for a serial connection on startup
constexpr uint32_t waitForSerialTimeoutMs = 5000;
constexpr bool printTimekeeping = true;   // Print RTC and GNSS status every poll
constexpr bool printPacketHex = true;     // Print the raw bytes of each received packet in hex
constexpr uint32_t testDropAckEvery = 0;  // For testing - drops the ACK for every Nth message ID, set 0 to disable

// ---------------------
// Identity
// ---------------------

constexpr uint16_t nodeId = 1;  // Petrel node ID, unique per node

// ---------------------
// BMP581 (pressure)
// ---------------------

constexpr uint8_t bmp581Address = 0x47;

// Registers
constexpr uint8_t bmp581ChipIdReg = 0x01;
constexpr uint8_t bmp581IntSrcConfigReg = 0x15;
constexpr uint8_t bmp581PressureDataReg = 0x20;  // 0x20-0x22: XLSB, LSB, MSB
constexpr uint8_t bmp581IntStatusReg = 0x27;
constexpr uint8_t bmp581OsrConfigReg = 0x36;
constexpr uint8_t bmp581OdrConfigReg = 0x37;

// Register values
constexpr uint8_t bmp581ExpectedId = 0x50;
constexpr uint8_t bmp581IntSrcConfig = 0x01;      // Data-ready enabled, remainder disabled
constexpr uint8_t bmp581OsrConfig = 0x7B;         // Pressure measurement enabled, 128x pressure oversampling, 8x temperature oversampling
constexpr uint8_t bmp581OdrConfigStandby = 0xF0;  // Deep-standby disabled, 1 Hz ODR placeholder, standby mode
constexpr uint8_t bmp581OdrConfigMeasure = 0xF2;  // Deep-standby disabled, 1 Hz ODR placeholder (not used in forced mode), forced one-time measurement mode
constexpr uint8_t bmp581DataReadyMask = 0x01;     // INT_STATUS bit 0

// ---------------------
// RV-8803-C7 (RTC)
// ---------------------

constexpr uint8_t rv8803Address = 0x32;

// Registers
constexpr uint8_t rv8803SecondsReg = 0x00;  // 0x00-0x06: seconds, minutes, hours, weekday, date, month, year
constexpr uint8_t rv8803FlagReg = 0x0E;
constexpr uint8_t rv8803HundredthsReg = 0x10;  // 0x10-0x17: hundredths, then a copy of seconds to year

// Flag masks
constexpr uint8_t rv8803V1fMask = 0x01;  // Temperature compensation stopped
constexpr uint8_t rv8803V2fMask = 0x02;  // Time data not valid

// Weekday names, indexed from Monday = 0 to match the weekday register
constexpr const char *weekdayNames[7] = { "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday" };
constexpr const char *weekdayNamesShort[7] = { "Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun" };

constexpr uint32_t rtcSyncIntervalMs = 6 * 60 * 60 * 1000;  // Interval between GNSS -> RTC syncs, in milliseconds (6 hours)
constexpr uint16_t ppsWaitTimeoutMs = 1100;

// ---------------------
// MAX-M10S (GNSS)
// ---------------------

constexpr uint8_t maxm10sAddress = 0x42;

// Registers
constexpr uint8_t maxm10sBytesWaitingReg = 0xFD;  // 0xFD-0xFE: bytes waiting, high byte first
constexpr uint8_t maxm10sDataStreamReg = 0xFF;

// UBX protocol
constexpr uint8_t ubxSync1 = 0xB5;
constexpr uint8_t ubxSync2 = 0x62;
constexpr uint8_t ubxClassNav = 0x01;
constexpr uint8_t ubxIdNavPvt = 0x07;
constexpr uint8_t ubxClassCfg = 0x06;
constexpr uint8_t ubxIdCfgValset = 0x8A;

constexpr uint16_t ubxMaxPayloadLen = 64;  // Largest payload sendUbxMessage() will build
constexpr uint16_t navPvtPayloadLen = 92;
constexpr uint16_t navPvtMsgLen = navPvtPayloadLen + 8;  // Payload + sync, class, ID, length and checksum

constexpr uint8_t navPvtDateValidMask = 0x01;      // Payload byte 11, bit 0
constexpr uint8_t navPvtTimeValidMask = 0x02;      // Payload byte 11, bit 1
constexpr uint8_t navPvtUtcResolvedMask = 0x04;    // Payload byte 11, bit 2
constexpr uint8_t navPvtGnssFixOkMask = 0x01;      // Payload byte 21, bit 0
constexpr uint8_t navPvtDateConfirmedMask = 0x40;  // Payload byte 22, bit 6
constexpr uint8_t navPvtTimeConfirmedMask = 0x80;  // Payload byte 22, bit 7

constexpr uint32_t maxm10sMaxTimeAccNs = 500;  // Maximum tAcc accepted, in nanoseconds
constexpr uint32_t gnssPollIntervalMs = 1000;  // Interval between NAV-PVT polls sent to the GNSS, in milliseconds
constexpr uint32_t navPvtReplyTimeoutMs = 1500;
constexpr uint32_t gnssCheckIntervalMs = 10;  // How often to check for a NAV-PVT reply while one is pending

// PPS pin connected to ESP32 GPIO 5
constexpr uint8_t gnssPpsPin = 5;

// ---------------------
// ESP-NOW
// ---------------------

constexpr uint8_t espNowChannel = 6;

// ============================================================
// TYPES
// ============================================================

// Petrel status codes, do not renumber or reorder
enum class SensorError : uint8_t {
  None = 0,
  NotInitialised = 1,
  CommunicationFailed = 2,
  Timeout = 3,
  InvalidValue = 4,
  ChecksumFailed = 5
};

enum class PollResult : uint8_t {
  Waiting,
  Ready,
  Failed
};

// ESP-NOW packet, passed from the receive callback to loop()
struct ReceivedPacket {
  uint8_t senderMac[6];
  int8_t rssi;
  uint16_t length;
  uint8_t payload[maxPacketSize];
  uint32_t arrivalMs;
};

struct UtcDateTime {
  uint16_t year;
  uint8_t month;
  uint8_t date;
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
  uint16_t millisecond;
  uint8_t weekday;
};

struct NavPvtData {
  UtcDateTime utc;
  bool dateValid;
  bool timeValid;
  bool utcResolved;
  uint32_t timeAccuracyNs;
  uint8_t fixType;
  bool gnssFixOk;
  bool dateConfirmed;
  bool timeConfirmed;
  uint8_t numSV;
};

// 1 peer table entry; the peer's node ID and MAC address
struct Peer {
  uint16_t nodeId;
  uint8_t mac[6];
};

// Last reading stored from a node, for recognising duplicates
struct NodeHistory {
  uint64_t acquisitionSessionId;
  uint32_t lastSequence;
};

// ============================================================
// PEER TABLE
// ============================================================

// Defined nodes that the hub accepts packets from and sends ACKs/NACKs to
constexpr Peer peers[] = {
  { 2, { 0x68, 0xEE, 0x8F, 0xD8, 0xFA, 0x34 } },  // Sensor node #1: nodeId 2, MAC 68:EE:8F:D8:FA:34
};

constexpr uint8_t peerCount = sizeof(peers) / sizeof(peers[0]);

// Find a node's entry in the peer table, or return nullptr if it isn't listed
const Peer *findPeer(uint16_t peerNodeId) {

  for (uint8_t i = 0; i < peerCount; i++) {
    if (peers[i].nodeId == peerNodeId) {
      return &peers[i];
    }
  }
  return nullptr;
}

// ============================================================
// GLOBAL STATE
// ============================================================

// Petrel identity, new on every boot
uint64_t sessionId = 0;
uint32_t nextMessageId = 1;

// One entry per node, in the same order as the peer table
NodeHistory nodeHistory[peerCount];

bool bmp581Ready = false;

bool rtcSynced = false;
uint32_t lastRtcSyncMs = 0;
volatile uint32_t ppsCount = 0;
volatile uint32_t lastPpsUs = 0;

// RTC sync waiting for the next PPS, set up by handleNavPvt(), completed by checkRtcSync()
bool rtcSyncPending = false;
UtcDateTime rtcSyncTime{};     // UTC time to write when the next PPS arrives
uint32_t rtcSyncPpsCount = 0;  // ppsCount when the sync was set up
uint32_t rtcSyncArmedMs = 0;

// Whether the last GNSS poll succeeded, so a failure is reported once rather than every poll
bool gnssResponding = true;

uint32_t lastGnssPollMs = 0;  // Timestamp of last NAV-PVT poll sent to GNSS
bool gnssPollPending = false;
uint32_t lastGnssCheckMs = 0;

QueueHandle_t packetQueue = nullptr;

// ============================================================
// I2C
// ============================================================

// Scan the I2C bus and print the address of every device that responds
bool scanI2CBus() {

  uint8_t i2cDevicesCount = 0;

  Serial.print("Found       : ");

  for (uint8_t i = 0x8; i <= 0x77; i++) {

    Wire.beginTransmission(i);
    uint8_t response = Wire.endTransmission();

    if (response == 0) {
      Serial.print("0x");
      if (i < 16) {
        Serial.print("0");
      }
      Serial.print(i, HEX);
      Serial.print(" ");

      i2cDevicesCount++;
    }
  }

  if (i2cDevicesCount == 0) {
    Serial.print("None");
  }

  Serial.println();

  return i2cDevicesCount > 0;
}

// Read `count` consecutive registers from an I2C device into `buffer`
bool readI2CRegisters(
  uint8_t addr,
  uint8_t reg,
  uint8_t *buffer,
  uint8_t count) {

  Wire.beginTransmission(addr);
  Wire.write(reg);

  uint8_t error = Wire.endTransmission(false);

  if (error != 0) {
    return false;
  }

  uint8_t received = Wire.requestFrom(addr, (uint8_t)count);

  if (received != count) {
    return false;
  }

  // Copy each received byte into the buffer
  for (uint8_t i = 0; i < count; i++) {
    buffer[i] = (uint8_t)Wire.read();
  }

  return true;
}

// Write `count` bytes from `buffer` into consecutive registers of an I2C device, starting at `reg`
bool writeI2CRegisters(
  uint8_t addr,
  uint8_t reg,
  const uint8_t *buffer,
  uint8_t count) {

  Wire.beginTransmission(addr);
  Wire.write(reg);

  for (uint8_t i = 0; i < count; i++) {
    Wire.write(buffer[i]);
  }

  return Wire.endTransmission() == 0;
}

// Write `count` bytes from `buffer` to an I2C device, with no register address
bool writeI2CBytes(
  uint8_t addr,
  const uint8_t *buffer,
  uint8_t count) {

  Wire.beginTransmission(addr);

  for (uint8_t i = 0; i < count; i++) {
    Wire.write(buffer[i]);
  }

  return Wire.endTransmission() == 0;
}

// ============================================================
// BMP581
// ============================================================

// Read an 8-bit register from the BMP581
bool readBmp581Register8(uint8_t reg, uint8_t &value) {

  Wire.beginTransmission(bmp581Address);
  Wire.write(reg);

  uint8_t error = Wire.endTransmission(false);

  if (error != 0) {
    return false;
  }

  uint8_t received = Wire.requestFrom(bmp581Address, (uint8_t)1);

  if (received != 1) {
    return false;
  }

  value = Wire.read();

  return true;
}

// Write an 8-bit value to a BMP581 register
bool writeBmp581Register8(uint8_t reg, uint8_t value) {

  Wire.beginTransmission(bmp581Address);
  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

// Write an 8-bit value to a BMP581 register, then read it back to confirm it holds that value
bool writeVerifiedBmp581Register(uint8_t reg, uint8_t value) {

  uint8_t readBack = 0;

  bool writeOK = writeBmp581Register8(reg, value);
  bool readOK = writeOK && readBmp581Register8(reg, readBack);
  bool configOK = readOK && (readBack == value);

  return configOK;
}

// Take a forced pressure measurement and return the raw 24-bit result
bool measurePressure(uint32_t &pressureRaw, SensorError &error) {

  const uint32_t timeoutMs = 500;
  const uint32_t pollIntervalMs = 10;

  uint8_t intStatus = 0;
  error = SensorError::None;

  // Clear any leftover data-ready flag (INT_STATUS clears on read)
  if (!readBmp581Register8(bmp581IntStatusReg, intStatus)) {
    Serial.println("Failed to clear BMP581 Interrupt status register.");
    error = SensorError::CommunicationFailed;
    return false;
  }

  // Start the measurement
  if (!writeBmp581Register8(bmp581OdrConfigReg, bmp581OdrConfigMeasure)) {
    Serial.println("Failed to start measurement.");
    error = SensorError::CommunicationFailed;
    return false;
  }

  uint32_t startMs = millis();

  // Poll for data-ready until timeout
  while ((uint32_t)(millis() - startMs) < timeoutMs) {

    if (!readBmp581Register8(bmp581IntStatusReg, intStatus)) {
      Serial.println("Failed to read BMP581 Interrupt status register.");
      error = SensorError::CommunicationFailed;
      return false;
    }

    if ((intStatus & bmp581DataReadyMask) != 0) {

      // Read the 3 raw pressure bytes (XLSB, LSB, MSB)
      uint8_t pressureBytes[3];

      if (!readI2CRegisters(bmp581Address, bmp581PressureDataReg, pressureBytes, 3)) {
        Serial.println("Failed to retrieve raw pressure measurements from BMP581.");
        error = SensorError::CommunicationFailed;
        return false;
      }

      // Assemble the 3 bytes into one reading
      pressureRaw = ((uint32_t)pressureBytes[2] << 16) | ((uint32_t)pressureBytes[1] << 8) | pressureBytes[0];

      return true;
    }

    delay(pollIntervalMs);
  }

  Serial.println("Measurement timed out.");
  error = SensorError::Timeout;
  return false;
}

// ============================================================
// RV-8803-C7
// ============================================================

// Write a `UtcDateTime` to the RTC and clear its flags
bool writeRtcTime(const UtcDateTime &datetime) {

  uint8_t datetimeBytes[7];

  datetimeBytes[0] = convertToBcd(datetime.second);       // Seconds
  datetimeBytes[1] = convertToBcd(datetime.minute);       // Minutes
  datetimeBytes[2] = convertToBcd(datetime.hour);         // Hours
  datetimeBytes[3] = 1 << datetime.weekday;               // Weekday (Monday = bit 0)
  datetimeBytes[4] = convertToBcd(datetime.date);         // Date
  datetimeBytes[5] = convertToBcd(datetime.month);        // Month
  datetimeBytes[6] = convertToBcd(datetime.year - 2000);  // Year (RTC only stores last 2 digits)

  if (!writeI2CRegisters(rv8803Address, rv8803SecondsReg, datetimeBytes, 7)) {
    Serial.println("Failed to set RTC time.");
    return false;
  }

  uint8_t clearFlags = 0;

  if (!writeI2CRegisters(rv8803Address, rv8803FlagReg, &clearFlags, 1)) {
    Serial.println("Failed to clear RTC flags.");
    return false;
  }

  return true;
}

// Read the RTC's date and time, including hundredths of a second, in one read so the values can't roll over in between
bool readRtcTime(UtcDateTime &datetime) {

  uint8_t datetimeBytes[8];

  if (!readI2CRegisters(rv8803Address, rv8803HundredthsReg, datetimeBytes, 8)) {
    Serial.println("Failed to read RTC time & calendar register.");
    return false;
  }

  datetime.millisecond = convertFromBcd(datetimeBytes[0]) * 10;
  datetime.second = convertFromBcd(datetimeBytes[1]);
  datetime.minute = convertFromBcd(datetimeBytes[2]);
  datetime.hour = convertFromBcd(datetimeBytes[3]);

  datetime.weekday = 7;
  for (uint8_t i = 0; i < 7; i++) {
    if ((datetimeBytes[4] & (1 << i)) != 0) {
      datetime.weekday = i;
    }
  }
  if (datetime.weekday == 7) {
    Serial.println("RTC weekday register has no bit set.");
    return false;
  }

  datetime.date = convertFromBcd(datetimeBytes[5]);
  datetime.month = convertFromBcd(datetimeBytes[6]);
  datetime.year = convertFromBcd(datetimeBytes[7]) + 2000;

  return true;
}

// ============================================================
// MAX-M10S
// ============================================================

// Calculate the 8-bit Fletcher checksum over `count` bytes of a UBX message
void calculateUbxChecksum(
  const uint8_t *buffer,
  uint8_t count,
  uint8_t &ckA,
  uint8_t &ckB) {

  ckA = 0;
  ckB = 0;

  for (uint8_t i = 0; i < count; i++) {
    ckA += buffer[i];
    ckB += ckA;
  }
}

// Build a UBX message around `payload` and send it to the GNSS
bool sendUbxMessage(
  uint8_t msgClass,
  uint8_t msgId,
  const uint8_t *payload,
  uint16_t payloadLen) {

  if (payloadLen > ubxMaxPayloadLen) {
    return false;
  }

  uint8_t msg[ubxMaxPayloadLen + 8];

  msg[0] = ubxSync1;           // Sync
  msg[1] = ubxSync2;           // Sync
  msg[2] = msgClass;           // Class
  msg[3] = msgId;              // ID
  msg[4] = payloadLen & 0xFF;  // Payload length - low byte
  msg[5] = payloadLen >> 8;    // Payload length - high byte

  // Payload
  for (uint16_t i = 0; i < payloadLen; i++) {
    msg[i + 6] = payload[i];
  }

  // Checksum over class, ID, length and payload, written into the two bytes after the payload
  calculateUbxChecksum(&msg[2], payloadLen + 4, msg[payloadLen + 6], msg[payloadLen + 7]);

  return writeI2CBytes(maxm10sAddress, msg, payloadLen + 8);
}

// Read how many bytes the GNSS has waiting to be read
bool readGnssBytesWaiting(uint16_t &count) {

  uint8_t countBytes[2];

  if (!readI2CRegisters(maxm10sAddress, maxm10sBytesWaitingReg, countBytes, 2)) {
    return false;
  }

  count = ((uint16_t)countBytes[0] << 8) | countBytes[1];  // High byte first

  return true;
}

// Read `count` bytes from the GNSS data stream into `buffer`, in chunks of up to 32
bool readGnssStream(uint8_t *buffer, uint16_t count) {

  uint16_t bytesRead = 0;

  while (bytesRead < count) {

    uint16_t bytesRemaining = count - bytesRead;
    uint8_t bytesToRead = bytesRemaining > 32 ? 32 : bytesRemaining;

    if (!readI2CRegisters(maxm10sAddress, maxm10sDataStreamReg, &buffer[bytesRead], bytesToRead)) {
      return false;
    }

    bytesRead += bytesToRead;
  }

  return true;
}

// Clear any bytes waiting and send NAV-PVT request to GNSS
bool startNavPvtPoll(SensorError &error) {

  error = SensorError::None;
  uint16_t bytesWaiting = 0;

  // Clear any bytes already waiting, so the reply is first in the stream
  if (!readGnssBytesWaiting(bytesWaiting)) {
    error = SensorError::CommunicationFailed;
    return false;
  }

  while (bytesWaiting > 0) {

    uint8_t bytesToRead = bytesWaiting > 32 ? 32 : bytesWaiting;
    uint8_t discard[32];

    if (!readGnssStream(discard, bytesToRead)) {
      error = SensorError::CommunicationFailed;
      return false;
    }

    bytesWaiting -= bytesToRead;
  }

  // Send the poll request
  if (!sendUbxMessage(ubxClassNav, ubxIdNavPvt, nullptr, 0)) {
    error = SensorError::CommunicationFailed;
    return false;
  }

  return true;
}

// Check whether the NAV-PVT reply has arrived, read and validate it into `navPvtMsg`
PollResult checkNavPvtReply(uint32_t sentMs, uint8_t *navPvtMsg, SensorError &error) {

  error = SensorError::None;

  uint16_t bytesWaiting = 0;

  if (!readGnssBytesWaiting(bytesWaiting)) {
    error = SensorError::CommunicationFailed;
    return PollResult::Failed;
  }

  if (bytesWaiting < navPvtMsgLen) {
    if ((uint32_t)(millis() - sentMs) >= navPvtReplyTimeoutMs) {
      error = SensorError::Timeout;
      return PollResult::Failed;
    }
    return PollResult::Waiting;
  }

  // Read the reply
  if (!readGnssStream(navPvtMsg, navPvtMsgLen)) {
    error = SensorError::CommunicationFailed;
    return PollResult::Failed;
  }

  // Check it is a NAV-PVT of the expected length, and that it arrived intact
  uint16_t receivedPayloadLen = ((uint16_t)navPvtMsg[5] << 8) | navPvtMsg[4];  // Low byte first

  if (navPvtMsg[0] != ubxSync1 || navPvtMsg[1] != ubxSync2 || navPvtMsg[2] != ubxClassNav || navPvtMsg[3] != ubxIdNavPvt || receivedPayloadLen != navPvtPayloadLen) {
    error = SensorError::InvalidValue;
    return PollResult::Failed;
  }

  uint8_t ckA = 0;
  uint8_t ckB = 0;

  calculateUbxChecksum(&navPvtMsg[2], navPvtMsgLen - 4, ckA, ckB);

  if (ckA != navPvtMsg[navPvtMsgLen - 2] || ckB != navPvtMsg[navPvtMsgLen - 1]) {
    error = SensorError::ChecksumFailed;
    return PollResult::Failed;
  }

  return PollResult::Ready;
}

// Move and sort bytes from the NAV-PVT message array into data struct
void decodeNavPvt(const uint8_t *navPvtMsg, NavPvtData &navPvtStruct) {

  // Skip header bytes 0-5 and start at message payload
  const uint8_t *payload = &navPvtMsg[6];

  // Move and sort bytes from the NAV-PVT message array into data struct
  navPvtStruct.utc.year = ((uint16_t)payload[5] << 8) | payload[4];
  navPvtStruct.utc.month = payload[6];
  navPvtStruct.utc.date = payload[7];
  navPvtStruct.utc.hour = payload[8];
  navPvtStruct.utc.minute = payload[9];
  navPvtStruct.utc.second = payload[10];

  navPvtStruct.dateValid = (payload[11] & navPvtDateValidMask) != 0;
  navPvtStruct.timeValid = (payload[11] & navPvtTimeValidMask) != 0;
  navPvtStruct.utcResolved = (payload[11] & navPvtUtcResolvedMask) != 0;
  navPvtStruct.timeAccuracyNs = ((uint32_t)payload[15] << 24) | ((uint32_t)payload[14] << 16) | ((uint32_t)payload[13] << 8) | payload[12];
  navPvtStruct.fixType = payload[20];
  navPvtStruct.gnssFixOk = (payload[21] & navPvtGnssFixOkMask) != 0;
  navPvtStruct.dateConfirmed = (payload[22] & navPvtDateConfirmedMask) != 0;
  navPvtStruct.timeConfirmed = (payload[22] & navPvtTimeConfirmedMask) != 0;
  navPvtStruct.numSV = payload[23];
}

// PPS interrupt: count PPS pulses and record when the latest one arrived
void IRAM_ATTR ppsInterrupt() {
  ppsCount = ppsCount + 1;
  lastPpsUs = micros();
}

// Disable NMEA output on I2C port, RAM-layer only, sent on every ESP32 boot and after any failed poll to the GNSS
bool disableNmea() {

  uint8_t disableNmeaPayload[9] = {
    0x00,                    // Version
    0x01,                    // Layers: RAM
    0x00, 0x00,              // Reserved
    0x02, 0x00, 0x72, 0x10,  // Key ID: CFG-I2COUTPROT-NMEA (0x10720002), low byte first
    0x00                     // Value: disabled
  };

  return sendUbxMessage(ubxClassCfg, ubxIdCfgValset, disableNmeaPayload, 9);
}

// ============================================================
// TIMEKEEPING
// ============================================================

// Print the RTC's offset from the most recent PPS pulse
void printRtcOffset() {

  Serial.println();
  Serial.println("--- Timekeeping ---");

  uint8_t hundredths = 0;

  Serial.print("RTC offset  : ");

  if (!readI2CRegisters(rv8803Address, rv8803HundredthsReg, &hundredths, 1)) {
    Serial.println("UNAVAILABLE (read failed)");
  } else {
    uint16_t rtcMs = convertFromBcd(hundredths) * 10;

    uint32_t ppsMs = ((micros() - lastPpsUs) / 1000);

    if (ppsCount > 0 && ppsMs < 1000) {

      int32_t diffMs = (int32_t)ppsMs - (int32_t)rtcMs;

      if (diffMs < -500) {
        diffMs += 1000;
      }
      if (diffMs > 500) {
        diffMs -= 1000;
      }

      Serial.print(diffMs);
      Serial.print(" ms (RTC ");
      Serial.print(rtcMs);
      Serial.print(" ms, PPS ");
      Serial.print(ppsMs);
      Serial.println(" ms)");
    } else {
      Serial.print("N/A (no recent PPS, RTC ");
      Serial.print(rtcMs);
      Serial.println(" ms)");
    }
  }
}

// Resend the NMEA disable after a failed GNSS poll, reporting only the first failure in a run
void handleGnssFailure(SensorError error) {

  bool nmeaDisabled = disableNmea();

  // Report only the first failure in a run, so a missing GNSS doesn't fill the log
  if (gnssResponding) {
    Serial.print("WARNING: GNSS poll failed (");
    Serial.print(sensorErrorText(error));
    Serial.println(")");

    if (!nmeaDisabled) {
      Serial.println("WARNING: GNSS NMEA disable could not be resent");
    }

    gnssResponding = false;
  }
}

// Decode a NAV-PVT reply, set up an RTC sync when due, and print GNSS status if enabled
void handleNavPvt(const uint8_t *navPvtMsg) {

  if (!gnssResponding) {
    Serial.println("GNSS        : Responding again");
    gnssResponding = true;
  }

  NavPvtData navPvt{};
  decodeNavPvt(navPvtMsg, navPvt);

  navPvt.utc.weekday = calculateWeekday(navPvt.utc);

  bool gnssTimeDateAccurate =
    navPvt.dateValid && navPvt.timeValid && navPvt.utcResolved && (navPvt.timeAccuracyNs <= maxm10sMaxTimeAccNs) && navPvt.gnssFixOk && navPvt.dateConfirmed && navPvt.timeConfirmed;

  bool ppsRecent = ppsCount > 0 && ((micros() - lastPpsUs) / 1000) < 1000;

  if (gnssTimeDateAccurate && (!rtcSynced || (millis() - lastRtcSyncMs) >= rtcSyncIntervalMs) && ppsRecent && navPvt.utc.second <= 58 && !rtcSyncPending) {

    rtcSyncTime = navPvt.utc;
    rtcSyncTime.second++;
    rtcSyncPpsCount = ppsCount;
    rtcSyncArmedMs = millis();
    rtcSyncPending = true;
  }

  if (printTimekeeping) {
    Serial.print("GNSS time   : ");
    Serial.print(weekdayNamesShort[navPvt.utc.weekday]);
    Serial.print(" ");
    printUtcDateTime(navPvt.utc);

    Serial.print("GNSS flags  : date ");
    Serial.print(navPvt.dateValid ? "Y" : "N");
    Serial.print(" | time ");
    Serial.print(navPvt.timeValid ? "Y" : "N");
    Serial.print(" | resolved ");
    Serial.print(navPvt.utcResolved ? "Y" : "N");
    Serial.print(" | fix ");
    Serial.print(navPvt.gnssFixOk ? "Y" : "N");
    Serial.print(" | date confirmed ");
    Serial.print(navPvt.dateConfirmed ? "Y" : "N");
    Serial.print(" | time confirmed ");
    Serial.println(navPvt.timeConfirmed ? "Y" : "N");

    Serial.print("GNSS status : ");
    Serial.print(gnssTimeDateAccurate ? "accurate" : "not accurate");
    Serial.print(" | tAcc ");
    Serial.print(navPvt.timeAccuracyNs);
    Serial.print(" ns | fix type ");
    Serial.print(navPvt.fixType);
    Serial.print(" | satellites ");
    Serial.print(navPvt.numSV);
    Serial.print(" | PPS count ");
    Serial.print(ppsCount);

    if (ppsCount > 0) {
      Serial.print(" | last PPS ");
      Serial.print((micros() - lastPpsUs) / 1000);
      Serial.println(" ms ago");
    } else {
      Serial.println();
    }
  }
}

// Write a pending RTC sync once the next PPS arrives, or give up after `ppsWaitTimeoutMs`
void checkRtcSync() {

  if (!rtcSyncPending) {
    return;
  }

  if (ppsCount != rtcSyncPpsCount) {

    if (!writeRtcTime(rtcSyncTime)) {
      Serial.println("WARNING: RTC sync failed");
    } else {
      rtcSynced = true;
      lastRtcSyncMs = millis();

      Serial.print("RTC synced  : ");
      printUtcDateTime(rtcSyncTime);
    }
    rtcSyncPending = false;
  } else if ((uint32_t)(millis() - rtcSyncArmedMs) >= ppsWaitTimeoutMs) {
    rtcSyncPending = false;
    Serial.println("WARNING: RTC sync timed out waiting for PPS");
  }
}

// ============================================================
// SESSION
// ============================================================

// Generate a random session ID
uint64_t generateSessionId() {

  bootloader_random_enable();

  uint64_t id = 0;
  do {

    id = ((uint64_t)esp_random() << 32) | esp_random();
  } while (id == 0);

  bootloader_random_disable();

  return id;
}

// ============================================================
// PETREL
// ============================================================

// Convert TMP119 raw temperature reading to degrees Celsius
float convertTmp119Temperature(uint16_t raw) {

  return ((int16_t)raw / 128.0f);  // Degrees Celsius
}

// Convert SHT45 raw humidity reading to relative humidity percentage
float convertSht45Humidity(uint16_t raw) {

  return constrain((-6.0f + 125.0f * raw / 65535.0f), 0.0f, 100.0f);
}

// Convert SHT45 raw temperature reading to degrees Celsius
float convertSht45Temperature(uint16_t raw) {

  return (-45.0f + 175.0f * raw / 65535.0f);  // Degrees Celsius
}

// Find a reading in a record and return true if its value can be used, otherwise print why not
bool getUsableReading(const MeasurementRecord &record, uint8_t type, uint16_t &value) {

  uint8_t status = 0;

  FindResult result = findReading16(record, type, status, value);

  if (result == ReadingMissing) {
    Serial.println("Not fitted");
    return false;
  }

  if (result == ReadingWrongLength) {
    Serial.println("Malformed");
    return false;
  }

  if (status != 0) {
    Serial.print("N/A (");
    Serial.print(sensorErrorText((SensorError)status));
    Serial.println(")");
    return false;
  }

  return true;
}

// Name of a Petrel message type, for printing
const char *messageTypeText(uint8_t type) {
  switch (type) {
    case messageTypeMeasurement:
      return "Measurement";
    case messageTypeTimeSync:
      return "Time sync";
    case messageTypeAck:
      return "ACK";
    case messageTypeNack:
      return "NACK";
    default:
      return "Unknown";
  }
}

// Decode a measurement payload into `batch` and print each reading not already in the node's history, dated from the packet's arrival time; returns the result for the ACK or NACK; call after checkHeader
DecodeResult handleMeasurement(ByteReader &reader, NodeHistory &history, uint64_t arrivalEpochMs, bool arrivalKnown, const PacketHeader &header, MeasurementBatch &batch) {

  static MeasurementRecord records[maxRecordsPerPacket];

  DecodeResult payloadResult = decodeMeasurement(reader, batch, records, maxRecordsPerPacket);

  if (payloadResult != DecodeOk) {
    Serial.print("WARNING: Payload rejected (result ");
    Serial.print(payloadResult);
    Serial.println(")");
    return payloadResult;
  }

  Serial.print("Send time   : ");
  if (batch.sendTimestampValid) {
    Serial.print(batch.sendTimestampMs);
    Serial.println(" ms");
  } else {
    Serial.println("N/A");
  }

  Serial.print("Acq session : ");
  Serial.println(batch.acquisitionSessionId, HEX);

  Serial.print("Records     : ");
  Serial.println(batch.recordCount);

  uint8_t newReadings = 0;
  uint8_t duplicateReadings = 0;

  for (uint8_t i = 0; i < batch.recordCount; i++) {
    const MeasurementRecord &record = records[i];

    if (batch.acquisitionSessionId == history.acquisitionSessionId && record.sequence <= history.lastSequence) {

      duplicateReadings++;

      Serial.print("Record ");
      Serial.print(i + 1);
      Serial.print(": sequence ");
      Serial.print(record.sequence);
      Serial.println(", duplicate, skipped");
      continue;
    }

    Serial.println();
    Serial.print("Record ");
    Serial.println(i + 1);

    Serial.print("  Sequence  : ");
    Serial.println(record.sequence);

    Serial.print("  Timestamp : ");
    if (record.timestampValid) {
      Serial.print(record.timestampMs);
      Serial.println(" ms");
    } else {
      Serial.println("N/A");
    }

    // Reading time = arrival time - (send timestamp - reading timestamp)
    Serial.print("  Time      : ");
    if (!arrivalKnown) {
      Serial.println("N/A (arrival time unknown)");
    } else if (!batch.sendTimestampValid || !record.timestampValid) {
      Serial.println("N/A (no timestamp)");
    } else if (batch.acquisitionSessionId != header.senderSessionId) {
      Serial.println("N/A (earlier session)");
    } else if (record.timestampMs > batch.sendTimestampMs) {
      Serial.println("N/A (timestamp after send)");
    } else {
      uint64_t ageMs = batch.sendTimestampMs - record.timestampMs;
      UtcDateTime recordTime{};

      if (epochMsToUtc(arrivalEpochMs - ageMs, recordTime)) {
        printUtcDateTime(recordTime);
      } else {
        Serial.println("N/A (out of range)");
      }
    }
    newReadings++;

    uint16_t raw = 0;

    Serial.print("  TMP119 T  : ");
    if (getUsableReading(record, readingTypeTmp119Temperature, raw)) {
      Serial.print(convertTmp119Temperature(raw), 2);
      Serial.println(" °C");
    }

    Serial.print("  SHT45 RH  : ");
    if (getUsableReading(record, readingTypeSht45Humidity, raw)) {
      Serial.print(convertSht45Humidity(raw), 2);
      Serial.println(" %RH");
    }

    Serial.print("  SHT45 T   : ");
    if (getUsableReading(record, readingTypeSht45Temperature, raw)) {
      Serial.print(convertSht45Temperature(raw), 2);
      Serial.println(" °C");
    }
    history.acquisitionSessionId = batch.acquisitionSessionId;
    history.lastSequence = record.sequence;
  }
  Serial.print("Stored      : ");
  Serial.print(newReadings);
  Serial.print(" new | ");
  Serial.print(duplicateReadings);
  Serial.println(" duplicate");

  return DecodeOk;
}

// Print a received packet, check its header and pass it on by message type
void handlePacket(const ReceivedPacket &packet) {

  Serial.println();
  Serial.println("--- Packet received ---");

  Serial.print("Sender MAC  : ");
  printMac(packet.senderMac);

  Serial.print("Length      : ");
  Serial.print(packet.length);
  Serial.println(" bytes");

  Serial.print("RSSI        : ");
  Serial.print(packet.rssi);
  Serial.println(" dBm");

  uint64_t arrivalEpochMs = 0;
  UtcDateTime arrivalTime{};

  bool arrivalKnown = millisToEpochMs(packet.arrivalMs, arrivalEpochMs);

  Serial.print("Arrived     : ");
  if (arrivalKnown && epochMsToUtc(arrivalEpochMs, arrivalTime)) {
    printUtcDateTime(arrivalTime);
  } else {
    Serial.println("N/A");
  }

  if (printPacketHex) {
    Serial.print("Packet hex  : ");
    printHex(packet.payload, packet.length);
  }

  ByteReader reader = { packet.payload, packet.length, 0, false };

  PacketHeader header{};

  DecodeResult headerResult = checkHeader(reader, header);

  if (headerResult != DecodeOk) {
    Serial.print("WARNING: Header rejected (result ");
    Serial.print(headerResult);
    Serial.println(")");
  } else {

    Serial.print("Node ID     : ");
    Serial.println(header.nodeId);

    Serial.print("Session ID  : ");
    Serial.println(header.senderSessionId, HEX);

    Serial.print("Message ID  : ");
    Serial.println(header.messageId);

    Serial.print("Message type: ");
    Serial.print(header.messageType);
    Serial.print(" (");
    Serial.print(messageTypeText(header.messageType));
    Serial.println(")");

    Serial.print("Payload     : ");
    Serial.print(header.payloadLength);
    Serial.println(" bytes");

    const Peer *peer = findPeer(header.nodeId);

    if (peer == nullptr) {
      Serial.print("WARNING: Node ");
      Serial.print(header.nodeId);
      Serial.println(" not in peer table, packet ignored");
    } else if (memcmp(peer->mac, packet.senderMac, 6) != 0) {
      Serial.print("WARNING: Sender MAC doesn't match node ");
      Serial.print(peer->nodeId);
      Serial.println("'s entry, packet ignored");
    } else {
      switch (header.messageType) {
        case messageTypeMeasurement:
          {
            uint8_t peerIndex = peer - peers;
            MeasurementBatch batch{};

            DecodeResult result = handleMeasurement(reader, nodeHistory[peerIndex], arrivalEpochMs, arrivalKnown, header, batch);

            // Sent before the ACK, so it arrives while the node is still waiting for a reply
            if (result == DecodeOk && batch.timeSyncRequested) {
              if (!arrivalKnown) {
                Serial.println("Time sync   : Not sent (arrival time unknown)");
              } else if (!batch.sendTimestampValid) {
                Serial.println("Time sync   : Not sent (no send timestamp)");
              } else if (!sendTimeSync(peer->mac, header, batch.sendTimestampMs, arrivalEpochMs)) {
                Serial.println("WARNING: Time sync failed to send");
              }
            }

            if (result == DecodeOk) {
              if (testDropAckEvery != 0 && header.messageId % testDropAckEvery == 0) {
                Serial.println("ACK         : Dropped (test)");
              } else if (!sendAck(peer->mac, header)) {
                Serial.println("WARNING: ACK failed to send");
              }
            } else if (!sendNack(peer->mac, header, result)) {
              Serial.println("WARNING: NACK failed to send");
            }
            break;
          }
        case messageTypeAck:
        case messageTypeNack:
        case messageTypeTimeSync:
          // ACKs, NACKs and Time syncs are never answered, and the hub doesn't expect any
          Serial.println("WARNING: Unexpected reply, ignored");
          break;
        default:
          Serial.println("WARNING: Message type not supported");

          if (!sendNack(peer->mac, header, DecodeUnsupportedType)) {
            Serial.println("WARNING: NACK failed to send");
          }
          break;
      }
    }
  }

  Serial.println("---------------------------------");
}

// ============================================================
// ESP-NOW
// ============================================================

// Receive callback: copy each valid packet into the queue for loop() to handle
void onDataReceived(const esp_now_recv_info_t *info, const uint8_t *data, int len) {

  if (packetQueue == nullptr || info == nullptr || info->src_addr == nullptr || data == nullptr || len <= 0 || len > (int)maxPacketSize) {
    return;
  }
  ReceivedPacket packet{};
  packet.arrivalMs = millis();

  memcpy(packet.senderMac, info->src_addr, 6);
  memcpy(packet.payload, data, len);

  packet.length = (uint16_t)len;

  if (info->rx_ctrl != nullptr) {
    packet.rssi = info->rx_ctrl->rssi;
  }

  xQueueSend(packetQueue, &packet, 0);
}

// Start Wi-Fi and ESP-NOW and begin queueing received packets, returning a status for the startup report
const char *startEspNow() {

  if (!WiFi.mode(WIFI_STA) || !WiFi.STA.begin()) {
    return "FAILED (Wi-Fi start)";
  }

  if (WiFi.setChannel(espNowChannel) != ESP_OK) {
    return "FAILED (channel selection)";
  }

  if (esp_now_init() != ESP_OK) {
    return "FAILED (ESP-NOW initialisation)";
  }

  for (uint8_t i = 0; i < peerCount; i++) {
    esp_now_peer_info_t peerInfo{};

    peerInfo.channel = espNowChannel;
    peerInfo.ifidx = WIFI_IF_STA;
    peerInfo.encrypt = false;
    memcpy(peerInfo.peer_addr, peers[i].mac, sizeof(peers[i].mac));

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      return "FAILED (peer registration)";
    }
  }

  packetQueue = xQueueCreate(5, sizeof(ReceivedPacket));

  if (packetQueue == nullptr) {
    return "FAILED (packet queue creation)";
  }

  if (esp_now_register_recv_cb(onDataReceived) != ESP_OK) {
    return "FAILED (receive callback registration)";
  }

  return "Listening";
}

// Build an ACK for the packet described by header and send it to destinationMac
bool sendAck(const uint8_t *destinationMac, const PacketHeader &header) {

  uint8_t buffer[headerSize + ackNackPayloadSize];

  ByteWriter writer = { buffer, sizeof(buffer), 0, false };

  if (!writeAck(writer, nodeId, sessionId, nextMessageId, header.senderSessionId, header.messageId)) {
    return false;
  }

  if (esp_now_send(destinationMac, buffer, writer.position) != ESP_OK) {
    return false;
  }

  Serial.print("ACK         : Sent (message ");
  Serial.print(nextMessageId);
  Serial.println(")");

  if (printPacketHex) {
    Serial.print("ACK hex     : ");
    printHex(buffer, writer.position);
  }

  nextMessageId++;

  return true;
}

// Build a Time sync telling the sender of the packet described by header when it arrived, and send it to destinationMac
bool sendTimeSync(const uint8_t *destinationMac, const PacketHeader &header, uint64_t requestSendTimestampMs, uint64_t arrivalEpochMs) {

  uint8_t buffer[headerSize + timeSyncPayloadSize];

  ByteWriter writer = { buffer, sizeof(buffer), 0, false };

  if (!writeTimeSync(writer, nodeId, sessionId, nextMessageId, header.senderSessionId, header.messageId, requestSendTimestampMs, arrivalEpochMs)) {
    return false;
  }

  if (esp_now_send(destinationMac, buffer, writer.position) != ESP_OK) {
    return false;
  }

  Serial.print("Time sync   : Sent (message ");
  Serial.print(nextMessageId);
  Serial.println(")");

  if (printPacketHex) {
    Serial.print("Sync hex    : ");
    printHex(buffer, writer.position);
  }

  nextMessageId++;

  return true;
}

// Build a NACK with the given reason for the packet described by header and send it to destinationMac
bool sendNack(const uint8_t *destinationMac, const PacketHeader &header, uint8_t reason) {

  uint8_t buffer[headerSize + ackNackPayloadSize];

  ByteWriter writer = { buffer, sizeof(buffer), 0, false };

  if (!writeNack(writer, nodeId, sessionId, nextMessageId, header.senderSessionId, header.messageId, reason)) {
    return false;
  }

  if (esp_now_send(destinationMac, buffer, writer.position) != ESP_OK) {
    return false;
  }

  Serial.print("NACK        : Sent (message ");
  Serial.print(nextMessageId);
  Serial.print(", reason ");
  Serial.print(reason);
  Serial.println(")");

  if (printPacketHex) {
    Serial.print("NACK hex    : ");
    printHex(buffer, writer.position);
  }

  nextMessageId++;

  return true;
}

// ============================================================
// HELPER FUNCTIONS / OTHER STUFF
// ============================================================

const char *sensorErrorText(SensorError error) {
  switch (error) {
    case SensorError::None:
      return "None";
    case SensorError::NotInitialised:
      return "Not initialised";
    case SensorError::CommunicationFailed:
      return "Communication failed";
    case SensorError::Timeout:
      return "Timeout";
    case SensorError::InvalidValue:
      return "Invalid value";
    case SensorError::ChecksumFailed:
      return "Checksum failed";
    default:
      return "Unknown error";
  }
}

// Convert a decimal value to binary-coded decimal
uint8_t convertToBcd(uint8_t value) {

  uint8_t tens = value / 10;
  uint8_t ones = value % 10;

  uint8_t valueBcd = (tens << 4) | ones;

  return valueBcd;
}

// Convert a binary-coded decimal value to decimal
uint8_t convertFromBcd(uint8_t value) {

  uint8_t tens = value >> 4;
  uint8_t ones = value & 0x0F;

  uint8_t valueDecimal = ((tens * 10) + ones);

  return valueDecimal;
}

// Print a 0 before single-digit decimals
void printTwoDigits(uint8_t num) {

  if (num < 10) {
    Serial.print("0");
  }
  Serial.print(num);
}

// Print date/time in YYYY-MM-DD hh:mm:ss.sss format
void printUtcDateTime(const UtcDateTime &datetime) {

  Serial.print(datetime.year);
  Serial.print("-");

  printTwoDigits(datetime.month);
  Serial.print("-");

  printTwoDigits(datetime.date);
  Serial.print(" ");

  printTwoDigits(datetime.hour);
  Serial.print(":");

  printTwoDigits(datetime.minute);
  Serial.print(":");

  printTwoDigits(datetime.second);
  Serial.print(".");

  if (datetime.millisecond < 100) {
    Serial.print("0");
  }
  if (datetime.millisecond < 10) {
    Serial.print("0");
  }
  Serial.print(datetime.millisecond);
  Serial.println(" UTC");
}

// Print a MAC address as six colon-separated hex bytes
void printMac(const uint8_t *mac) {

  for (uint8_t i = 0; i < 6; i++) {
    if (mac[i] < 0x10) {
      Serial.print("0");
    }
    Serial.print(mac[i], HEX);
    if (i < 5) {
      Serial.print(":");
    }
  }
  Serial.println();
}

// Days in each month of a non-leap year
constexpr uint8_t daysInMonth[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

// Days from the Unix epoch (1970-01-01) to 2000-01-01
constexpr uint32_t daysFrom1970To2000 = 10957;

// Days from 2000-01-01 to 2100-01-01, the range of years the RTC can hold
constexpr uint32_t daysFrom2000To2100 = 36525;

// Return true if given year is a leap year
bool isLeapYear(uint16_t year) {

  if (year % 400 == 0) { return true; }

  if (year % 100 == 0) { return false; }

  if (year % 4 == 0) { return true; }

  return false;
}

// Count the whole days from 2000-01-01 to the given date
uint32_t daysSince2000(const UtcDateTime &datetime) {

  uint32_t days = 0;

  for (uint16_t y = 2000; y < datetime.year; y++) {
    days += isLeapYear(y) ? 366 : 365;
  }

  for (uint8_t m = 1; m < datetime.month; m++) {
    days += daysInMonth[m - 1];
  }

  if (isLeapYear(datetime.year) && datetime.month > 2) {
    days++;
  }

  days += (datetime.date - 1);

  return days;
}

// Weekday of the given date, Monday = 0; 2000-01-01 was a Saturday
uint8_t calculateWeekday(const UtcDateTime &datetime) {

  return (daysSince2000(datetime) + 5) % 7;
}

// Convert a UTC date and time to milliseconds since the Unix epoch (1970-01-01)
uint64_t utcToEpochMs(const UtcDateTime &datetime) {

  uint64_t total = daysSince2000(datetime) + daysFrom1970To2000;

  total = total * 24 + datetime.hour;
  total = total * 60 + datetime.minute;
  total = total * 60 + datetime.second;
  total = total * 1000 + datetime.millisecond;

  return total;
}

// Convert milliseconds since the Unix epoch back to a UTC date and time; returns false outside 2000 to 2099, the years the RTC can hold
bool epochMsToUtc(uint64_t epochMs, UtcDateTime &datetime) {

  datetime.millisecond = epochMs % 1000;
  uint64_t total = epochMs / 1000;

  datetime.second = total % 60;
  total /= 60;

  datetime.minute = total % 60;
  total /= 60;

  datetime.hour = total % 24;

  uint64_t daysSince1970 = total / 24;

  if (daysSince1970 < daysFrom1970To2000 || daysSince1970 >= daysFrom1970To2000 + daysFrom2000To2100) {
    return false;
  }
  uint32_t days = daysSince1970 - daysFrom1970To2000;

  datetime.year = 2000;
  while (true) {
    uint16_t yearLength = isLeapYear(datetime.year) ? 366 : 365;
    if (days < yearLength) {
      break;
    }
    days -= yearLength;
    datetime.year++;
  }

  datetime.month = 1;
  while (true) {
    uint8_t monthLength = daysInMonth[datetime.month - 1];
    if (datetime.month == 2 && isLeapYear(datetime.year)) {
      monthLength++;
    }
    if (days < monthLength) {
      break;
    }
    days -= monthLength;
    datetime.month++;
  }

  datetime.date = days + 1;
  datetime.weekday = calculateWeekday(datetime);

  return true;
}

// Convert an earlier millis() value to milliseconds since the Unix epoch using the RTC;
// returns false if the RTC can't be read or its time isn't valid (V2F flag set)
bool millisToEpochMs(uint32_t ms, uint64_t &epochMs) {

  uint32_t nowMs = millis();

  UtcDateTime rtcDateTime{};

  bool rtcTimeOk = readRtcTime(rtcDateTime);

  if (!rtcTimeOk) {
    return false;
  }

  uint8_t rtcFlags = 0;

  if (!readI2CRegisters(rv8803Address, rv8803FlagReg, &rtcFlags, 1)) {
    return false;
  }
  if ((rtcFlags & rv8803V2fMask) != 0) {
    return false;
  }

  uint32_t elapsedMs = nowMs - ms;

  epochMs = utcToEpochMs(rtcDateTime) - elapsedMs;

  return true;
}

// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  uint32_t wakeMs = millis();

  if (waitForSerial) {
    while (!Serial && ((millis() - wakeMs) < waitForSerialTimeoutMs)) {
      delay(10);
    }
  }

  // Generated before Wi-Fi starts, while the bootloader entropy source is free to use
  sessionId = generateSessionId();

  Serial.println();
  Serial.println("=========== HUB NODE ============");

  Serial.print("Node ID     : ");
  Serial.println(nodeId);

  Serial.print("Session ID  : ");
  Serial.println(sessionId, HEX);

  Wire.begin();

  // ----------------------------------------------------------
  // I2C DEVICES
  // ----------------------------------------------------------

  Serial.println();
  Serial.println("--- I2C devices ---");

  scanI2CBus();

  // ----------------------------------------------------------
  // TIMEKEEPING
  // ----------------------------------------------------------

  Serial.println();
  Serial.println("--- Timekeeping ---");

  // Read current date/time held by RTC
  UtcDateTime rtcDateTime{};
  bool rtcTimeOK = readRtcTime(rtcDateTime);

  Serial.print("RTC time    : ");

  if (rtcTimeOK) {
    Serial.print(weekdayNamesShort[rtcDateTime.weekday]);
    Serial.print(" ");
    printUtcDateTime(rtcDateTime);
  } else {
    Serial.println("UNAVAILABLE (read failed)");
  }

  // Check V1F and V2F voltage flags
  uint8_t rtcFlags = 0;

  if (!readI2CRegisters(rv8803Address, rv8803FlagReg, &rtcFlags, 1)) {
    Serial.println("RTC flags   : UNAVAILABLE (read failed)");
  } else {
    Serial.print("RTC V1F     : ");
    Serial.println((rtcFlags & rv8803V1fMask) != 0 ? "SET (temperature compensation stopped)" : "Not set");

    Serial.print("RTC V2F     : ");
    Serial.println((rtcFlags & rv8803V2fMask) != 0 ? "SET (time data not valid)" : "Not set");
  }

  // Disable NMEA output on the GNSS I2C port, on every startup/reset
  Serial.print("GNSS        : ");
  Serial.println(disableNmea() ? "READY" : "UNAVAILABLE (configuration failed)");

  pinMode(gnssPpsPin, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(gnssPpsPin), ppsInterrupt, RISING);

  Serial.print("PPS         : GPIO ");
  Serial.println(gnssPpsPin);

  // ----------------------------------------------------------
  // BMP581
  // ----------------------------------------------------------

  Serial.println();
  Serial.println("--- Pressure ---");

  uint8_t chipId = 0;

  bmp581Ready = readBmp581Register8(bmp581ChipIdReg, chipId) && chipId == bmp581ExpectedId;

  const char *bmp581Status = "UNAVAILABLE (identification failed)";

  if (bmp581Ready) {

    bool configOdrOK = writeVerifiedBmp581Register(bmp581OdrConfigReg, bmp581OdrConfigStandby);
    delay(3);  // 2.5 ms for chip to enter standby mode

    bool configOsrOK = writeVerifiedBmp581Register(bmp581OsrConfigReg, bmp581OsrConfig);
    bool configIntSrcOK = writeVerifiedBmp581Register(bmp581IntSrcConfigReg, bmp581IntSrcConfig);

    bmp581Ready = configOdrOK && configOsrOK && configIntSrcOK;

    if (!configOdrOK) {
      bmp581Status = "UNAVAILABLE (ODR configuration failed)";
    } else if (!configOsrOK) {
      bmp581Status = "UNAVAILABLE (OSR configuration failed)";
    } else if (!configIntSrcOK) {
      bmp581Status = "UNAVAILABLE (interrupt configuration failed)";
    } else {
      bmp581Status = "READY";
    }
  }

  Serial.print("BMP581      : ");
  Serial.println(bmp581Status);

  // Test measurement
  if (bmp581Ready) {

    uint32_t pressureRaw = 0;
    SensorError pressureError = SensorError::None;

    bool pressureOK = measurePressure(pressureRaw, pressureError);

    Serial.print("Pressure    : ");

    if (pressureOK) {
      Serial.print(pressureRaw / 6400.0f, 2);  // 1/64 Pa per LSB, then Pa to hPa
      Serial.println(" hPa");
    } else {
      Serial.print("N/A (");
      Serial.print(sensorErrorText(pressureError));
      Serial.println(")");
    }
  }

  // ----------------------------------------------------------
  // ESP-NOW
  // ----------------------------------------------------------

  Serial.println();
  Serial.println("--- ESP-NOW ---");

  const char *espNowStatus = startEspNow();

  Serial.print("MAC address : ");
  Serial.println(WiFi.STA.macAddress());

  Serial.print("Channel     : ");
  Serial.println(WiFi.channel());

  Serial.print("Status      : ");
  Serial.println(espNowStatus);

  Serial.print("Peers       : ");
  Serial.println(peerCount);

  Serial.println("=================================");
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  // ----------------------------------------------------------
  // RTC SYNC
  // ----------------------------------------------------------

  // Sync RTC as soon as possible after a PPS
  checkRtcSync();

  // ----------------------------------------------------------
  // ESP-NOW PACKETS
  // ----------------------------------------------------------

  if (packetQueue != nullptr) {
    ReceivedPacket packet{};

    if (xQueueReceive(packetQueue, &packet, 0) == pdTRUE) {
      handlePacket(packet);
    }
  }

  // ----------------------------------------------------------
  // GNSS AND TIMEKEEPING
  // ----------------------------------------------------------

  // Only start a new poll once the last one has finished
  if (!gnssPollPending) {
    if ((uint32_t)(millis() - lastGnssPollMs) >= gnssPollIntervalMs) {
      lastGnssPollMs = millis();

      if (printTimekeeping) {
        printRtcOffset();
      }

      SensorError gnssError = SensorError::None;

      if (startNavPvtPoll(gnssError)) {
        gnssPollPending = true;
        lastGnssCheckMs = millis();
      } else {
        handleGnssFailure(gnssError);
      }
    }
  } else if ((uint32_t)(millis() - lastGnssCheckMs) >= gnssCheckIntervalMs) {

    // A poll is waiting for its reply, so check for it every `gnssCheckIntervalMs`

    lastGnssCheckMs = millis();

    uint8_t navPvtMsg[navPvtMsgLen];
    SensorError gnssError = SensorError::None;

    PollResult result = checkNavPvtReply(lastGnssPollMs, navPvtMsg, gnssError);

    switch (result) {

      case PollResult::Waiting:
        break;

      case PollResult::Ready:
        gnssPollPending = false;
        handleNavPvt(navPvtMsg);
        break;

      case PollResult::Failed:
        gnssPollPending = false;
        handleGnssFailure(gnssError);
        break;
    }
  }
}
