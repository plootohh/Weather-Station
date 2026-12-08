#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <Wire.h>
#include <Petrel.h>
#include <PetrelReadings.h>

// ============================================================
// CONFIGURATION
// ============================================================

// ---------------------
// Development controls
// ---------------------

constexpr bool waitForSerial = true;  // Wait for a serial connection on startup
constexpr uint32_t waitForSerialTimeoutMs = 5000;
constexpr bool printTimekeeping = false;  // Print RTC and GNSS status every loop
constexpr bool printPacketHex = true;    // Print the Hexadecimal contents of each received packet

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
constexpr uint8_t rv8803HundredthsReg = 0x10;

// Flag masks
constexpr uint8_t rv8803V1fMask = 0x01;  // Temperature compensation stopped
constexpr uint8_t rv8803V2fMask = 0x02;  // Time data not valid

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

// ESP-NOW packet, passed from the receive callback to loop()
struct ReceivedPacket {
  uint8_t senderMac[6];
  int8_t rssi;
  uint16_t length;
  uint8_t payload[maxPacketSize];
};

struct UtcDateTime {
  uint16_t year;
  uint8_t month;
  uint8_t date;
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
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

// ============================================================
// GLOBAL STATE
// ============================================================

bool bmp581Ready = false;

bool rtcSynced = false;
uint32_t lastRtcSyncMs = 0;
volatile uint32_t ppsCount = 0;
volatile uint32_t lastPpsUs = 0;

QueueHandle_t packetQueue = nullptr;

// ============================================================
// I2C
// ============================================================

// Scan the I2C bus and print the address of every device that responds
bool scanI2CBus() {

  uint8_t i2cDevicesCount = 0;

  for (uint8_t i = 0x8; i <= 0x77; i++) {

    Wire.beginTransmission(i);
    uint8_t response = Wire.endTransmission();

    if (response == 0) {
      Serial.print("Device found at 0x");
      if (i < 16) {
        Serial.print("0");
      }
      Serial.println(i, HEX);

      i2cDevicesCount++;
    }
  }

  Serial.print("Devices found: ");
  Serial.println(i2cDevicesCount);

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

      uint32_t endMs = millis();
      Serial.print("Measurement elapsed time: ");
      Serial.print(endMs - startMs);
      Serial.println(" ms");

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

// Read date/time registers on the RTC
bool readRtcTime(UtcDateTime &datetime) {

  uint8_t datetimeBytes[7];

  if (!readI2CRegisters(rv8803Address, rv8803SecondsReg, datetimeBytes, 7)) {
    Serial.println("Failed to read RTC time & calendar register.");
    return false;
  }

  datetime.second = convertFromBcd(datetimeBytes[0]);
  datetime.minute = convertFromBcd(datetimeBytes[1]);
  datetime.hour = convertFromBcd(datetimeBytes[2]);

  datetime.weekday = 7;
  for (uint8_t i = 0; i < 7; i++) {
    if ((datetimeBytes[3] & (1 << i)) != 0) {
      datetime.weekday = i;
    }
  }
  if (datetime.weekday == 7) {
    Serial.println("RTC weekday register has no bit set.");
    return false;
  }

  datetime.date = convertFromBcd(datetimeBytes[4]);
  datetime.month = convertFromBcd(datetimeBytes[5]);
  datetime.year = convertFromBcd(datetimeBytes[6]) + 2000;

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

// Poll the GNSS for a NAV-PVT message, wait for the reply, and check it into `navPvtMsg`
bool pollNavPvt(uint8_t *navPvtMsg, SensorError &error) {

  const uint32_t timeoutMs = 1500;
  const uint32_t pollIntervalMs = 10;

  uint16_t bytesWaiting = 0;
  error = SensorError::None;

  // 1. Clear any bytes already waiting, so the reply is first in the stream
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

  // 2. Send the poll request
  if (!sendUbxMessage(ubxClassNav, ubxIdNavPvt, nullptr, 0)) {
    error = SensorError::CommunicationFailed;
    return false;
  }

  uint32_t sentMs = millis();

  // 3. Wait until the whole reply is waiting, or time out
  while (bytesWaiting < navPvtMsgLen) {

    if ((uint32_t)(millis() - sentMs) >= timeoutMs) {
      error = SensorError::Timeout;
      return false;
    }

    delay(pollIntervalMs);

    if (!readGnssBytesWaiting(bytesWaiting)) {
      error = SensorError::CommunicationFailed;
      return false;
    }
  }

  // 4. Read the reply
  if (!readGnssStream(navPvtMsg, navPvtMsgLen)) {
    error = SensorError::CommunicationFailed;
    return false;
  }

  // 5. Check it is a NAV-PVT of the expected length, and that it arrived intact
  uint16_t receivedPayloadLen = ((uint16_t)navPvtMsg[5] << 8) | navPvtMsg[4];  // Low byte first

  if (navPvtMsg[0] != ubxSync1 || navPvtMsg[1] != ubxSync2 || navPvtMsg[2] != ubxClassNav || navPvtMsg[3] != ubxIdNavPvt || receivedPayloadLen != navPvtPayloadLen) {
    error = SensorError::InvalidValue;
    return false;
  }

  uint8_t ckA = 0;
  uint8_t ckB = 0;

  calculateUbxChecksum(&navPvtMsg[2], navPvtMsgLen - 4, ckA, ckB);

  if (ckA != navPvtMsg[navPvtMsgLen - 2] || ckB != navPvtMsg[navPvtMsgLen - 1]) {
    error = SensorError::ChecksumFailed;
    return false;
  }

  return true;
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

// Decode a measurement payload and print its contents, call after checkHeader
void handleMeasurement(ByteReader &reader) {

  static MeasurementRecord records[maxRecordsPerPacket];
  MeasurementBatch batch{};

  DecodeResult payloadResult = decodeMeasurement(reader, batch, records, maxRecordsPerPacket);

  if (payloadResult != DecodeOk) {
    Serial.print("WARNING: Payload rejected, result ");
    Serial.print(payloadResult);
    Serial.println();
  } else {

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

    for (uint8_t i = 0; i < batch.recordCount; i++) {
      const MeasurementRecord &record = records[i];

      Serial.print("Record: ");
      Serial.print(i + 1);
      Serial.print(" | Sequence: ");
      Serial.print(record.sequence);
      Serial.print(" | Timestamp: ");

      if (record.timestampValid) {
        Serial.print(record.timestampMs);
        Serial.println(" ms");
      } else {
        Serial.println("N/A");
      }

      uint16_t raw = 0;

      Serial.print("  TMP119 T  : ");
      if (getUsableReading(record, readingTypeTmp119Temperature, raw)) {
        Serial.print(convertTmp119Temperature(raw), 2);
        Serial.println(" °C");
      }

      Serial.print("  SHT45  RH : ");
      if (getUsableReading(record, readingTypeSht45Humidity, raw)) {
        Serial.print(convertSht45Humidity(raw), 2);
        Serial.println(" %RH");
      }

      Serial.print("  SHT45 T   : ");
      if (getUsableReading(record, readingTypeSht45Temperature, raw)) {
        Serial.print(convertSht45Temperature(raw), 2);
        Serial.println(" °C");
      }
    }
  }
}

// ============================================================
// ESP-NOW
// ============================================================

// Receive callback: copy each valid packet into the queue for loop() to handle
void onDataReceived(
  const esp_now_recv_info_t *info,
  const uint8_t *data,
  int len) {

  if (packetQueue == nullptr || info == nullptr || info->src_addr == nullptr || data == nullptr || len <= 0 || len > (int)maxPacketSize) {
    return;
  }

  ReceivedPacket packet{};

  memcpy(packet.senderMac, info->src_addr, 6);
  memcpy(packet.payload, data, len);

  packet.length = (uint16_t)len;

  if (info->rx_ctrl != nullptr) {
    packet.rssi = info->rx_ctrl->rssi;
  }

  xQueueSend(packetQueue, &packet, 0);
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

// Print date/time in YYYY-MM-DD format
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
  Serial.println(" UTC");
}

// Return true if given year is a leap year
bool isLeapYear(uint16_t year) {

  if (year % 400 == 0) { return true; }

  if (year % 100 == 0) { return false; }

  if (year % 4 == 0) { return true; }

  return false;
}

uint8_t calculateWeekday(const UtcDateTime &datetime) {

  uint32_t daysSince2000 = 0;

  for (uint16_t y = 2000; y < datetime.year; y++) {
    daysSince2000 += isLeapYear(y) ? 366 : 365;
  }

  const uint8_t daysInMonth[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

  for (uint8_t m = 1; m < datetime.month; m++) {
    daysSince2000 += daysInMonth[m - 1];
  }

  if (isLeapYear(datetime.year) && datetime.month > 2) {
    daysSince2000++;
  }

  daysSince2000 += (datetime.date - 1);

  return (daysSince2000 + 5) % 7;
}

const char *weekdayNames[7] = { "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday" };
const char *weekdayNamesShort[7] = { "Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun" };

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

  Wire.begin();

  if (!scanI2CBus()) {
    Serial.println("I2C scan failed.");
  }

  // ----------------------------------------------------------
  // GNSS CONFIGURATION
  // ----------------------------------------------------------

  // Disable NMEA output on I2C port, on every startup/reset
  if (!disableNmea()) {
    Serial.println("Failed to send UBX message (disable NMEA) to GNSS device.");
  }

  // ----------------------------------------------------------
  // PPS
  // ----------------------------------------------------------

  pinMode(gnssPpsPin, INPUT_PULLDOWN);

  attachInterrupt(digitalPinToInterrupt(gnssPpsPin), ppsInterrupt, RISING);

  // ----------------------------------------------------------
  // RTC TIME
  // ----------------------------------------------------------

  // Read current date/time held by RTC
  UtcDateTime rtcDateTime{};

  if (!readRtcTime(rtcDateTime)) {
    Serial.println("Failed to read RTC date/time.");
  } else {
    Serial.print(weekdayNamesShort[rtcDateTime.weekday]);
    Serial.print(" ");

    printUtcDateTime(rtcDateTime);
  }

  // Check V1F and V2F voltage flags
  uint8_t rtcFlags = 0;

  if (!readI2CRegisters(rv8803Address, rv8803FlagReg, &rtcFlags, 1)) {
    Serial.println("Failed to read RTC flags register.");
  } else {
    if ((rtcFlags & rv8803V1fMask) != 0) {
      Serial.println("V1F: SET (Temperature compensation stopped)");
    } else {
      Serial.println("V1F: NOT SET");
    }

    if ((rtcFlags & rv8803V2fMask) != 0) {
      Serial.println("V2F: SET (Time data not valid)");
    } else {
      Serial.println("V2F: NOT SET");
    }
  }

  // ----------------------------------------------------------
  // BMP581 IDENTIFICATION
  // ----------------------------------------------------------

  uint8_t chipId = 0;

  bmp581Ready = readBmp581Register8(bmp581ChipIdReg, chipId) && chipId == bmp581ExpectedId;

  const char *bmp581Status = "UNAVAILABLE (identification failed)";

  // ----------------------------------------------------------
  // BMP581 CONFIGURATION
  // ----------------------------------------------------------

  if (bmp581Ready) {

    bool configOdrOK = writeVerifiedBmp581Register(bmp581OdrConfigReg, bmp581OdrConfigStandby);
    delay(3);  // 2.5 ms for chip to enter standby mode
    if (!configOdrOK) {
      Serial.println("BMP581 ODR configuration failed.");
    }

    bool configOsrOK = writeVerifiedBmp581Register(bmp581OsrConfigReg, bmp581OsrConfig);
    if (!configOsrOK) {
      Serial.println("BMP581 OSR configuration failed.");
    }

    bool configIntSrcOK = writeVerifiedBmp581Register(bmp581IntSrcConfigReg, bmp581IntSrcConfig);
    if (!configIntSrcOK) {
      Serial.println("BMP581 Interrupt Source configuration failed.");
    }

    bmp581Ready = configOdrOK && configOsrOK && configIntSrcOK;

    bmp581Status = bmp581Ready ? "READY" : "UNAVAILABLE (configuration failed)";
  }

  Serial.print("BMP581: ");
  Serial.println(bmp581Status);

  // ----------------------------------------------------------
  // BMP581 TEST MEASUREMENT
  // ----------------------------------------------------------

  if (bmp581Ready) {

    uint32_t pressureRaw = 0;
    SensorError pressureError = SensorError::None;

    if (!measurePressure(pressureRaw, pressureError)) {
      Serial.print("BMP581 measurement failed: ");
      Serial.println(sensorErrorText(pressureError));
    } else {
      Serial.print("BMP581 raw pressure: ");
      Serial.println(pressureRaw);

      Serial.print("BMP581 converted pressure: ");
      Serial.print(pressureRaw / 64.0 / 100.0);
      Serial.println(" hPa");
    }
  }

  // ----------------------------------------------------------
  // ESP-NOW SETUP & INITIALISATION
  // ----------------------------------------------------------

  // Enable the Wi-Fi radio in station mode
  WiFi.mode(WIFI_STA);
  WiFi.STA.begin();

  WiFi.setChannel(espNowChannel);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialisation failed.");
    return;
  }

  Serial.println("ESP-NOW initialised successfully.");

  Serial.print("Hub MAC (this node): ");
  Serial.println(WiFi.STA.macAddress());

  Serial.print("Channel: ");
  Serial.println(WiFi.channel());

  packetQueue = xQueueCreate(5, sizeof(ReceivedPacket));

  if (packetQueue == nullptr) {
    Serial.println("Failed to create packet queue.");
    return;
  }

  if (esp_now_register_recv_cb(onDataReceived) != ESP_OK) {
    Serial.println("Failed to register receive callback.");
    return;
  }

  Serial.println("ESP-NOW listening.");
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  // ----------------------------------------------------------
  // ESP-NOW PACKETS
  // ----------------------------------------------------------

  if (packetQueue != nullptr) {
    ReceivedPacket packet{};

    if (xQueueReceive(packetQueue, &packet, 0) == pdTRUE) {
      Serial.print("Packet length: ");
      Serial.print(packet.length);
      Serial.println(" bytes");

      Serial.print("RSSI: ");
      Serial.print(packet.rssi);
      Serial.println(" dBm");

      if (printPacketHex) {
        Serial.print("Packet content: ");
        printHex(packet.payload, packet.length);
      }

      ByteReader reader = { packet.payload, packet.length, 0, false };

      PacketHeader header{};

      DecodeResult headerResult = checkHeader(reader, header);

      if (headerResult != DecodeOk) {

        Serial.print("WARNING: Header rejected, result ");
        Serial.print(headerResult);
        Serial.println();
      } else {

        Serial.print("Node ID     : ");
        Serial.println(header.nodeId);
        Serial.print("Session ID  : ");
        Serial.println(header.senderSessionId, HEX);
        Serial.print("Message ID  : ");
        Serial.println(header.messageId);
        Serial.print("Message type: ");
        Serial.println(header.messageType);
        Serial.print("Payload     : ");
        Serial.print(header.payloadLength);
        Serial.println(" bytes");

        switch (header.messageType) {
          case messageTypeMeasurement:
            handleMeasurement(reader);
            break;
          default:
            Serial.print("WARNING: Message type not supported: ");
            Serial.println(header.messageType);
            break;
        }
      }
    }
  }

  // ----------------------------------------------------------
  // RTC TIME
  // ----------------------------------------------------------

  if (printTimekeeping) {

    uint8_t hundredths = 0;

    if (!readI2CRegisters(rv8803Address, rv8803HundredthsReg, &hundredths, 1)) {
      Serial.println("Failed to read RTC hundredths register.");
    } else {
      uint16_t rtcMs = convertFromBcd(hundredths) * 10;

      uint32_t ppsMs = ((micros() - lastPpsUs) / 1000);

      Serial.print("RTC ms: ");
      Serial.print(rtcMs);
      Serial.print(" | PPS ms: ");
      Serial.print(ppsMs);
      Serial.print(" | Difference ms: ");

      if (ppsCount > 0 && ppsMs < 1000) {

        int32_t diffMs = (int32_t)ppsMs - (int32_t)rtcMs;

        if (diffMs < -500) {
          diffMs += 1000;
        }
        if (diffMs > 500) {
          diffMs -= 1000;
        }

        Serial.println(diffMs);
      } else {
        Serial.println("No recent PPS");
      }
    }
  }

  // ----------------------------------------------------------
  // GNSS NAV-PVT
  // ----------------------------------------------------------

  uint8_t navPvtMsg[navPvtMsgLen];
  SensorError gnssError = SensorError::None;

  // Send NAV-PVT poll to GNSS and print results
  if (!pollNavPvt(navPvtMsg, gnssError)) {
    Serial.print("GNSS NAV-PVT poll failed: ");
    Serial.println(sensorErrorText(gnssError));

    if (!disableNmea()) {
      Serial.println("Failed to send UBX message (disable NMEA) to GNSS device.");
    }
  } else {

    NavPvtData navPvt{};
    decodeNavPvt(navPvtMsg, navPvt);

    navPvt.utc.weekday = calculateWeekday(navPvt.utc);

    bool gnssTimeDateAccurate =
      navPvt.dateValid && navPvt.timeValid && navPvt.utcResolved && (navPvt.timeAccuracyNs <= maxm10sMaxTimeAccNs) && navPvt.gnssFixOk && navPvt.dateConfirmed && navPvt.timeConfirmed;

    bool ppsRecent = ppsCount > 0 && ((micros() - lastPpsUs) / 1000) < 1000;

    if (gnssTimeDateAccurate && (!rtcSynced || (millis() - lastRtcSyncMs) >= rtcSyncIntervalMs) && ppsRecent && navPvt.utc.second <= 58) {

      UtcDateTime rtcSyncTime = navPvt.utc;
      rtcSyncTime.second++;

      uint32_t ppsCountBefore = ppsCount;
      uint32_t waitStartMs = millis();

      while (ppsCount == ppsCountBefore && (uint32_t)(millis() - waitStartMs) < ppsWaitTimeoutMs) {
      }

      if (ppsCount != ppsCountBefore) {
        if (!writeRtcTime(rtcSyncTime)) {
          Serial.println("Failed to set RTC.");
        } else {
          rtcSynced = true;
          lastRtcSyncMs = millis();
          Serial.println("RTC set.");
        }
      } else {
        Serial.println("Timed out waiting for PPS.");
      }
    }

    if (printTimekeeping) {
      Serial.print(weekdayNamesShort[navPvt.utc.weekday]);
      Serial.print(" ");

      printUtcDateTime(navPvt.utc);

      Serial.print("Data valid: ");
      Serial.print("date ");
      Serial.print(navPvt.dateValid ? "Y" : "N");
      Serial.print(" | time ");
      Serial.print(navPvt.timeValid ? "Y" : "N");
      Serial.print(" | resolved ");
      Serial.print(navPvt.utcResolved ? "Y" : "N");
      Serial.print(" | GNSS fix ");
      Serial.print(navPvt.gnssFixOk ? "Y" : "N");
      Serial.print(" | date confirmed ");
      Serial.print(navPvt.dateConfirmed ? "Y" : "N");
      Serial.print(" | time confirmed ");
      Serial.print(navPvt.timeConfirmed ? "Y" : "N");
      Serial.print(" | GNSS time/date accurate ");
      Serial.println(gnssTimeDateAccurate ? "Y" : "N");

      Serial.print("tAcc: ");
      Serial.print(navPvt.timeAccuracyNs);
      Serial.print(" ns | Fix type: ");
      Serial.print(navPvt.fixType);
      Serial.print(" | Satellite count: ");
      Serial.print(navPvt.numSV);
      Serial.print(" | PPS count: ");
      Serial.print(ppsCount);
      Serial.print(" | Last PPS ago: ");
      Serial.print((micros() - lastPpsUs) / 1000);
      Serial.println(" ms");
    }
  }
  delay(1000);
}