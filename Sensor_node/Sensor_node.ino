#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <sys/time.h>
#include <Petrel.h>
#include <PetrelReadings.h>
#include <bootloader_random.h>

// ============================================================
// CONFIGURATION
// ============================================================

// ---------------------
// Development controls
// ---------------------

constexpr bool enableDeepSleep = true;  // Deep sleep between measurements
constexpr bool waitForSerial = true;    // Wait for a serial connection on startup
constexpr uint32_t waitForSerialTimeoutMs = 2000;

// ---------------------
// Identity
// ---------------------

constexpr uint16_t nodeId = 2;  // Petrel node ID, unique per node

// ---------------------
// Timing
// ---------------------

constexpr uint32_t measurementIntervalMs = 20000;
constexpr uint8_t sendThreshold = 3;  // Readings stored before a send is attempted

constexpr uint32_t bootAllowanceMs = 100;
constexpr uint32_t wakeMarginMs = waitForSerial ? (waitForSerialTimeoutMs + bootAllowanceMs) : bootAllowanceMs;  // Time reserved before each deadline for waking and booting
constexpr uint32_t maxDeadlineAheadMs = measurementIntervalMs + measurementIntervalMs / 2;                       // Furthest ahead a valid deadline can be: one interval, plus up to half when moved onto a UTC tick

// ---------------------
// TMP119 (temperature)
// ---------------------

constexpr uint8_t tmp119Address = 0x48;

// Registers
constexpr uint8_t tmp119TemperatureReg = 0x00;
constexpr uint8_t tmp119ConfigReg = 0x01;
constexpr uint8_t tmp119DeviceIdReg = 0x0F;

// Register values
constexpr uint16_t tmp119ExpectedId = 0x2117;
constexpr uint16_t tmp119Shutdown8xConfig = 0x0620;    // Shutdown mode, 8x averaging
constexpr uint16_t tmp119OneShot8xConfig = 0x0E20;     // One-shot conversion, 8x averaging
constexpr uint16_t tmp119DataReadyMask = 0x2000;       // Configuration register bit 13
constexpr uint16_t tmp119ModeAvgMask = 0x0C60;         // MOD (bits 11-10) and AVG (bits 6-5)
constexpr uint16_t tmp119Shutdown8xExpected = 0x0420;  // MOD = shutdown, AVG = 8x

// ---------------------
// SHT45 (humidity)
// ---------------------

constexpr uint8_t sht45Address = 0x44;

// Commands
constexpr uint8_t sht45MeasureCommand = 0xFD;  // High-precision measurement
constexpr uint8_t sht45SerialCommand = 0x89;   // Read serial number

constexpr uint32_t sht45ConversionMs = 10;

// ---------------------
// ESP-NOW
// ---------------------

constexpr uint8_t espNowChannel = 6;

// The hub's Petrel node ID and MAC address; an ACK or NACK is accepted only if it matches both
constexpr uint16_t hubNodeId = 1;

constexpr uint8_t hubMac[6] = {
  0x68, 0xEE, 0x8F, 0xD8, 0xEF, 0x94
};

// ---------------------
// Delivery
// ---------------------

constexpr uint8_t maxSendAttempts = 3;       // Send attempts per message before the batch is kept for the next transmission
constexpr uint32_t responseTimeoutMs = 100;  // Time to wait for an ACK or NACK after each attempt
constexpr uint32_t retryJitterMs = 30;       // Up to this much random time added before a retry, so nodes retrying at once drift apart
constexpr uint8_t bufferCapacity = 56;       // Readings kept in RTC memory until ACKed, oldest overwritten when full
constexpr uint8_t recordSize = 14 + 3 * 5;   // Record fields, then type, length, status and a 2-byte value for each of the 3 readings
constexpr uint8_t recordsPerPacket = (maxPacketSize - headerSize - batchInfoSize) / recordSize;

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

// One measurement cycle's readings
struct SensorNodeReading {
  uint32_t sequence;
  int16_t tmp119Raw;
  uint16_t sht45HumidityRaw;
  uint16_t sht45TemperatureRaw;

  bool tmp119Valid;
  bool sht45Valid;

  SensorError tmp119Error;
  SensorError sht45Error;

  uint64_t timestampMs;
  bool timestampValid;
};

// Diagnostic statistics
struct NodeDiagnostics {
  uint32_t totalCycles;
  uint32_t temperatureSuccesses;
  uint32_t temperatureFailures;
  uint32_t humiditySuccesses;
  uint32_t humidityFailures;
  uint32_t tmp119InitFailures;
  uint32_t sht45InitFailures;
  uint32_t missedDeadlines;
  uint32_t overwrittenReadings;
};

// ESP-NOW packet, passed from the receive callback to waitForResponse()
struct ReceivedPacket {
  uint8_t senderMac[6];
  uint16_t length;
  uint8_t payload[maxPacketSize];
};

// The hub's reply to one send attempt
enum class ResponseResult : uint8_t {
  Ack,
  Nack,
  Timeout
};

// Outcome of sending a batch, after every attempt
enum class DeliveryResult : uint8_t {
  Acked,
  Nacked,
  NoResponse,
  BuildFailed
};

// Name of a sensor error, for printing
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

// ============================================================
// GLOBAL STATE
// ============================================================

// Sensor availability
bool tmp119Ready = false;
bool sht45Ready = false;

// Last TMP119 measurement error message
const char *tmp119MeasurementError = nullptr;

// Radio state
bool espNowActive = false;
QueueHandle_t deliveryStatusQueue = nullptr;
QueueHandle_t responseQueue = nullptr;

// Time sync received during this wake, for the delivery report
bool timeSyncReceived = false;
bool timeSyncFirst = false;        // First since startup, so there was no earlier offset to compare with
int64_t timeSyncAdjustmentMs = 0;  // Change to the UTC offset made by the latest Time sync

uint32_t wakeTimeMs = 0;

// Retained across deep sleep
RTC_DATA_ATTR uint64_t nextMeasurementMs = 0;
RTC_DATA_ATTR NodeDiagnostics diagnostics{};
RTC_DATA_ATTR SensorNodeReading readingBuffer[bufferCapacity];
RTC_DATA_ATTR uint8_t bufferStart = 0;
RTC_DATA_ATTR uint8_t bufferCount = 0;
RTC_DATA_ATTR uint64_t sessionId = 0;
RTC_DATA_ATTR uint32_t nextMessageId = 1;
RTC_DATA_ATTR uint32_t nextSequence = 1;
RTC_DATA_ATTR bool timeSynced = false;
RTC_DATA_ATTR int64_t utcOffsetMs = 0;  // UTC ms since 1970 minus sensor clock ms, from the hub's latest Time sync
RTC_DATA_ATTR uint64_t sensorClockSleepMs = 0;
RTC_DATA_ATTR uint32_t sleepTimeMs = 0;
RTC_DATA_ATTR bool sensorClockSleepMsValid = false;

// ============================================================
// TMP119
// ============================================================

// Read a 16-bit register from the TMP119
bool readTmp119Register16(uint8_t reg, uint16_t &value) {

  Wire.beginTransmission(tmp119Address);
  Wire.write(reg);

  uint8_t error = Wire.endTransmission(false);

  if (error != 0) {
    return false;
  }

  uint8_t received = Wire.requestFrom(tmp119Address, (uint8_t)2);

  if (received != 2) {
    return false;
  }

  uint8_t highByte = Wire.read();
  uint8_t lowByte = Wire.read();

  value = ((uint16_t)highByte << 8) | lowByte;

  return true;
}

// Write a 16-bit value to a TMP119 register
bool writeTmp119Register16(uint8_t reg, uint16_t value) {

  Wire.beginTransmission(tmp119Address);
  Wire.write(reg);

  Wire.write((uint8_t)(value >> 8));
  Wire.write((uint8_t)(value & 0xFF));

  return Wire.endTransmission() == 0;
}

// Take a one-shot temperature measurement and return the raw signed result
bool measureTemperature(int16_t &temperatureRaw, SensorError &error) {

  const uint32_t timeoutMs = 500;
  const uint32_t pollIntervalMs = 10;

  tmp119MeasurementError = nullptr;
  error = SensorError::None;

  // Start a one-shot conversion with 8x averaging
  if (!writeTmp119Register16(tmp119ConfigReg, tmp119OneShot8xConfig)) {
    tmp119MeasurementError = "Failed to start conversion";
    error = SensorError::CommunicationFailed;
    return false;
  }

  uint32_t startMs = millis();

  // Allow initial conversion time
  delay(125);

  // Poll for data-ready until timeout
  while ((uint32_t)(millis() - startMs) < timeoutMs) {

    uint16_t configuration = 0;

    if (!readTmp119Register16(tmp119ConfigReg, configuration)) {
      tmp119MeasurementError = "Configuration read failed";
      error = SensorError::CommunicationFailed;
      return false;
    }

    if ((configuration & tmp119DataReadyMask) != 0) {

      uint16_t registerValue = 0;

      if (!readTmp119Register16(tmp119TemperatureReg, registerValue)) {
        tmp119MeasurementError = "Temperature register read failed";
        error = SensorError::CommunicationFailed;
        return false;
      }

      // Preserve the native signed 16-bit temperature value
      temperatureRaw = (int16_t)registerValue;

      return true;
    }

    delay(pollIntervalMs);
  }

  tmp119MeasurementError = "Conversion timed out";
  error = SensorError::Timeout;
  return false;
}

// ============================================================
// SHT45
// ============================================================

// Calculate the SHT45 CRC-8 checksum for its 2 data bytes
uint8_t calculateSht45CRC(const uint8_t *data) {

  uint8_t crc = 0xFF;  // Initial value from datasheet

  for (uint8_t i = 0; i < 2; i++) {

    crc ^= data[i];

    // Process each bit using the polynomial from the datasheet (0x31)
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (crc & 0x80) {
        crc = (uint8_t)((crc << 1) ^ 0x31);
      } else {
        crc = (uint8_t)(crc << 1);
      }
    }
  }

  return crc;
}

// Send a command and return its checksum-verified response words (the first word is optional: pass nullptr to skip it)
bool readSht45Words(
  uint8_t command,
  uint16_t *firstWord,
  uint16_t &secondWord,
  SensorError &error) {

  error = SensorError::None;

  // Send the command
  Wire.beginTransmission(sht45Address);
  Wire.write(command);

  if (Wire.endTransmission() != 0) {
    error = SensorError::CommunicationFailed;
    return false;
  }

  // Allow the sensor time to complete the command
  delay(sht45ConversionMs);

  // Request the complete 6-byte response: word, CRC, word, CRC
  uint8_t received = Wire.requestFrom(sht45Address, (uint8_t)6);

  if (received != 6) {
    error = SensorError::CommunicationFailed;
    return false;
  }

  uint8_t data[6];

  for (uint8_t i = 0; i < 6; i++) {
    data[i] = (uint8_t)Wire.read();
  }

  // Verify the second word's checksum, and the first word's if it was requested
  if (calculateSht45CRC(&data[3]) != data[5] || (firstWord != nullptr && calculateSht45CRC(&data[0]) != data[2])) {
    error = SensorError::ChecksumFailed;
    return false;
  }

  // Assemble the first word only when requested
  if (firstWord != nullptr) {
    *firstWord = ((uint16_t)data[0] << 8) | data[1];
  }

  secondWord = ((uint16_t)data[3] << 8) | data[4];

  return true;
}

// Take a high-precision measurement and return the raw temperature and humidity words
bool measureSht45(uint16_t &temperatureRaw, uint16_t &humidityRaw, SensorError &error) {

  return readSht45Words(sht45MeasureCommand, &temperatureRaw, humidityRaw, error);
}

// ============================================================
// TIMEKEEPING
// ============================================================

// Read the sensor clock in milliseconds
bool readSensorClockMs(uint64_t &timestampMs) {

  struct timeval now {};

  if (gettimeofday(&now, nullptr) != 0) {
    return false;
  }

  if (now.tv_sec < 0) {
    return false;
  }

  timestampMs = (uint64_t)now.tv_sec * 1000ULL + (uint64_t)now.tv_usec / 1000ULL;

  return true;
}

// Wait until the next measurement deadline, setting the first deadline if none exists
bool waitForMeasurementDeadline() {

  uint64_t nowMs = 0;

  if (!readSensorClockMs(nowMs)) {
    return false;
  }

  // Establish initial measurement deadline
  if (nextMeasurementMs == 0) {
    nextMeasurementMs = nowMs;
  }

  while (nowMs < nextMeasurementMs) {

    uint64_t waitMs = nextMeasurementMs - nowMs;

    // Protect against an invalid waiting duration
    if (waitMs > maxDeadlineAheadMs) {
      return false;
    }

    delay((uint32_t)waitMs);

    // Check the clock again after waiting
    if (!readSensorClockMs(nowMs)) {
      return false;
    }
  }

  return true;
}

// Sensor clock time of the UTC tick (a whole multiple of the measurement interval in UTC) nearest to the given sensor clock time
uint64_t nearestUtcTickMs(uint64_t clockMs) {

  int64_t utcMs = (int64_t)clockMs + utcOffsetMs;
  int64_t tickUtcMs = ((utcMs + measurementIntervalMs / 2) / measurementIntervalMs) * measurementIntervalMs;

  return (uint64_t)(tickUtcMs - utcOffsetMs);
}

// Move the deadline forward one interval, onto the nearest UTC tick once synced, then by whole intervals until it is in the future, counting any missed
bool advanceMeasurementDeadline() {

  uint64_t nowMs = 0;

  if (!readSensorClockMs(nowMs) || nextMeasurementMs == 0) {
    return false;
  }

  uint64_t deadlineMs = nextMeasurementMs + measurementIntervalMs;

  // Keeps readings on the same UTC ticks as every other synced node, and absorbs any correction from the latest Time sync
  if (timeSynced) {
    deadlineMs = nearestUtcTickMs(deadlineMs);
  }

  while (deadlineMs <= nowMs) {
    deadlineMs += measurementIntervalMs;
    diagnostics.missedDeadlines++;
  }

  nextMeasurementMs = deadlineMs;

  return true;
}

// Work out how long to deep sleep, leaving wakeMarginMs before the next deadline
bool calculateSleepDurationMs(uint32_t &sleepMs) {

  uint64_t nowMs = 0;

  if (!readSensorClockMs(nowMs) || nextMeasurementMs == 0) {
    return false;
  }

  // Deadline already reached or passed
  if (nowMs >= nextMeasurementMs) {
    sleepMs = 0;
    return true;
  }

  uint64_t remainingMs = nextMeasurementMs - nowMs;

  // Protect against an invalid deadline
  if (remainingMs > maxDeadlineAheadMs) {
    return false;
  }

  // Too little time left to justify deep sleep
  if (remainingMs <= wakeMarginMs) {
    sleepMs = 0;
    return true;
  }

  // Reserve time for waking and initialisation
  sleepMs = (uint32_t)(remainingMs - wakeMarginMs);

  return true;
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
// READING BUFFER
// ============================================================

// Write readings to buffer, return 'false' means oldest reading was overwritten
bool writeToBuffer(const SensorNodeReading &reading) {

  uint8_t slot = (bufferStart + bufferCount) % bufferCapacity;

  readingBuffer[slot] = reading;

  if (bufferCount < bufferCapacity) {
    bufferCount++;
    return true;
  } else {
    bufferStart = (bufferStart + 1) % bufferCapacity;
    diagnostics.overwrittenReadings++;
    return false;
  }
}

// Release `count` oldest readings stored in buffer
void releaseOldestFromBuffer(uint8_t count) {

  bufferStart = ((bufferStart + count) % bufferCapacity);

  bufferCount -= count;
}

// ============================================================
// PETREL
// ============================================================

// Build a measurement packet from the oldest `recordCount` number of readings in the buffer
bool buildMeasurementPacket(ByteWriter &writer, uint8_t recordCount) {

  if (recordCount == 0 || recordCount > recordsPerPacket || recordCount > bufferCount) {
    return false;
  }

  static MeasurementRecord records[recordsPerPacket];

  for (uint8_t i = 0; i < recordCount; i++) {

    MeasurementRecord &record = records[i];
    const SensorNodeReading &reading = readingBuffer[(bufferStart + i) % bufferCapacity];

    record = {};

    record.sequence = reading.sequence;
    record.timestampMs = reading.timestampMs;
    record.timestampValid = reading.timestampValid;

    bool readingsAdded =
      addReading16(record, readingTypeTmp119Temperature, (uint8_t)reading.tmp119Error, (uint16_t)reading.tmp119Raw) && addReading16(record, readingTypeSht45Humidity, (uint8_t)reading.sht45Error, reading.sht45HumidityRaw) && addReading16(record, readingTypeSht45Temperature, (uint8_t)reading.sht45Error, reading.sht45TemperatureRaw);

    if (!readingsAdded) {
      return false;
    }
  }

  uint64_t sendTimestampMs = 0;
  bool sendTimestampValid = readSensorClockMs(sendTimestampMs);

  // Asked for on every send: without rate correction the sensor clock drifts by tens of ms between sends
  bool timeSyncRequested = sendTimestampValid;

  return writeMeasurementPacket(
    writer,
    nodeId,
    sessionId,
    nextMessageId,
    sendTimestampMs,
    sendTimestampValid,
    sessionId,  // Acquisition session: same as sender until records outlive a reboot
    records,
    recordCount,
    timeSyncRequested);
}

// Apply a Time sync from the hub, unless it answers a message from an earlier session, which used a different sensor clock
bool applyTimeSync(const TimeSync &timeSync) {

  if (timeSync.requestSessionId != sessionId) {
    return false;
  }

  int64_t offsetMs = (int64_t)timeSync.arrivalUtcMs - (int64_t)timeSync.requestSendTimestampMs;

  if (!timeSynced) {
    timeSyncFirst = true;
  }

  timeSyncAdjustmentMs = timeSynced ? offsetMs - utcOffsetMs : 0;
  utcOffsetMs = offsetMs;
  timeSynced = true;
  timeSyncReceived = true;

  return true;
}

// Name of a NACK reason, for printing
const char *nackReasonText(uint8_t reason) {
  switch (reason) {
    case DecodeUnsupportedVersion:
      return "Unsupported protocol version";
    case DecodeUnsupportedType:
      return "Unsupported message type";
    case DecodeInvalidLength:
      return "Invalid payload length";
    case DecodeMalformedPayload:
      return "Malformed payload";
    case nackReasonReceiverBusy:
      return "Receiver busy";
    case nackReasonStorageUnavailable:
      return "Storage unavailable";
    default:
      return "Unknown";
  }
}

// ============================================================
// ESP-NOW
// ============================================================

// Send callback: pass the delivery status to sendPacket()
void onDataSent(
  [[maybe_unused]] const esp_now_send_info_t *info,
  esp_now_send_status_t status) {

  if (deliveryStatusQueue != nullptr) {
    xQueueSend(deliveryStatusQueue, &status, 0);
  }
}

// Receive callback: copy each packet into the queue for waitForResponse()
void onDataReceived(
  const esp_now_recv_info_t *info,
  const uint8_t *data,
  int len) {

  if (responseQueue == nullptr || info == nullptr || info->src_addr == nullptr || data == nullptr || len <= 0 || len > (int)maxPacketSize) {
    return;
  }

  ReceivedPacket packet{};

  memcpy(packet.senderMac, info->src_addr, 6);
  memcpy(packet.payload, data, len);

  packet.length = (uint16_t)len;

  xQueueSend(responseQueue, &packet, 0);
}

// Start Wi-Fi and ESP-NOW, and register the hub as a peer
bool initialiseRadio() {

  // Create the delivery status queue if it doesn't exist already
  if (deliveryStatusQueue == nullptr) {
    deliveryStatusQueue = xQueueCreate(1, sizeof(esp_now_send_status_t));
  }

  if (deliveryStatusQueue == nullptr) {
    Serial.println("Send result queue creation failed.");
    return false;
  }

  // Create the response queue if it doesn't exist already
  if (responseQueue == nullptr) {
    responseQueue = xQueueCreate(4, sizeof(ReceivedPacket));
  }

  if (responseQueue == nullptr) {
    Serial.println("Response queue creation failed.");
    return false;
  }

  // Enable the Wi-Fi radio in station mode
  if (!WiFi.mode(WIFI_STA)) {
    Serial.println("Wi-Fi station mode failed.");
    return false;
  }

  if (!WiFi.STA.begin()) {
    Serial.println("Wi-Fi station initialisation failed.");
    return false;
  }

  // Set Wi-Fi power to 15 dBm to mitigate RF oscillation at higher strengths
  if (!WiFi.setTxPower(WIFI_POWER_15dBm)) {
    Serial.println("Wi-Fi station power selection failed.");
    return false;
  }

  if (WiFi.setChannel(espNowChannel) != ESP_OK) {
    Serial.println("ESP-NOW channel selection failed.");
    return false;
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialisation failed.");
    return false;
  }

  espNowActive = true;

  if (esp_now_register_send_cb(onDataSent) != ESP_OK) {
    Serial.println("Send callback registration failed.");
    return false;
  }

  if (esp_now_register_recv_cb(onDataReceived) != ESP_OK) {
    Serial.println("Receive callback registration failed.");
    return false;
  }

  // Register the hub as a peer
  esp_now_peer_info_t peer{};

  peer.channel = espNowChannel;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  memcpy(peer.peer_addr, hubMac, sizeof(hubMac));

  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Hub peer submission failed.");
    return false;
  }

  Serial.println("Hub peer registered successfully.");

  Serial.print("Hub MAC: ");
  for (uint8_t i = 0; i < sizeof(peer.peer_addr); i++) {
    if (peer.peer_addr[i] < 16) {
      Serial.print("0");
    }
    Serial.print(peer.peer_addr[i], HEX);
    if (i < (sizeof(peer.peer_addr) - 1)) {
      Serial.print(":");
    } else {
      Serial.println();
    }
  }

  Serial.print("Sender MAC (this node): ");
  Serial.println(WiFi.STA.macAddress());

  Serial.print("Channel: ");
  Serial.println(WiFi.channel());

  Serial.println("ESP-NOW initialised successfully.");

  return true;
}

// Stop ESP-NOW and turn off Wi-Fi
bool shutdownRadio() {

  bool success = true;

  if (espNowActive) {
    if (esp_now_deinit() != ESP_OK) {
      Serial.println("ESP-NOW deinitialisation failed.");
      success = false;
    } else {
      espNowActive = false;
    }
  }

  if (!WiFi.mode(WIFI_OFF)) {
    Serial.println("Wi-Fi shutdown failed.");
    success = false;
  }

  return success;
}

// Send a packet to the hub and wait for its delivery status
bool sendPacket(const uint8_t *data, size_t length) {

  if (!espNowActive || deliveryStatusQueue == nullptr) {
    Serial.println("Radio unavailable.");
    return false;
  }

  if (data == nullptr || length == 0) {
    Serial.println("Invalid packet.");
    return false;
  }

  xQueueReset(deliveryStatusQueue);

  if (esp_now_send(hubMac, data, length) != ESP_OK) {
    Serial.println("Packet submission failed.");
    return false;
  }

  esp_now_send_status_t status;

  // Wait for the send callback, with timeout
  if (xQueueReceive(deliveryStatusQueue, &status, pdMS_TO_TICKS(1500)) != pdTRUE) {
    Serial.println("Delivery status timed out.");
    return false;
  }

  if (status != ESP_NOW_SEND_SUCCESS) {
    Serial.println("Packet transmission failed.");
    return false;
  }

  return true;
}

// ============================================================
// DELIVERY
// ============================================================

// Wait up to waitMs for the hub's ACK or NACK to messageId, applying any Time sync that arrives first and ignoring anything else
ResponseResult waitForResponse(uint32_t messageId, uint32_t waitMs, uint8_t &nackReason) {

  uint32_t startMs = millis();

  while (true) {

    uint32_t elapsedMs = (uint32_t)(millis() - startMs);

    if (elapsedMs >= waitMs) {
      return ResponseResult::Timeout;
    }

    ReceivedPacket packet{};

    if (xQueueReceive(responseQueue, &packet, pdMS_TO_TICKS(waitMs - elapsedMs)) != pdTRUE) {
      return ResponseResult::Timeout;
    }

    // Accept only the hub: matching MAC address, valid header and the hub's node ID
    if (memcmp(packet.senderMac, hubMac, sizeof(hubMac)) != 0) {
      continue;
    }

    ByteReader reader = { packet.payload, packet.length, 0, false };
    PacketHeader header{};

    if (checkHeader(reader, header) != DecodeOk || header.nodeId != hubNodeId) {
      continue;
    }

    // The hub sends its Time sync just before the ACK, so keep waiting afterwards
    if (header.messageType == messageTypeTimeSync) {
      TimeSync timeSync{};

      if (decodeTimeSync(reader, timeSync) == DecodeOk) {
        applyTimeSync(timeSync);
      }
      continue;
    }

    if (header.messageType != messageTypeAck && header.messageType != messageTypeNack) {
      continue;
    }

    AckNack response{};

    if (decodeAckNack(reader, response) != DecodeOk) {
      continue;
    }

    // A reply to a different message, such as one from before a reboot
    if (response.ackedSessionId != sessionId || response.ackedMessageId != messageId) {
      continue;
    }

    if (header.messageType == messageTypeAck) {
      return ResponseResult::Ack;
    }

    nackReason = response.flagsOrReason;
    return ResponseResult::Nack;
  }
}

// Send the batch to the hub as one message, resending it until it is ACKed or the attempts run out
DeliveryResult deliverBatch(uint8_t recordCount) {

  uint8_t packet[maxPacketSize];
  DeliveryResult result = DeliveryResult::NoResponse;

  Serial.print("Message ID  : ");
  Serial.println(nextMessageId);

  for (uint8_t attempt = 1; attempt <= maxSendAttempts; attempt++) {

    // Rebuilt on every attempt so the send timestamp is current; the message ID and records stay the same
    ByteWriter writer = { packet, sizeof(packet), 0, false };

    if (!buildMeasurementPacket(writer, recordCount)) {
      Serial.println("WARNING: Measurement packet build failed.");
      return DeliveryResult::BuildFailed;
    }

    if (attempt == 1) {
      Serial.print("Packet size : ");
      Serial.print(writer.position);
      Serial.println(" bytes");

      printHex(packet, writer.position);
    }

    // Random gap before a retry
    uint32_t jitterMs = (attempt < maxSendAttempts) ? esp_random() % (retryJitterMs + 1) : 0;

    uint32_t attemptStartMs = millis();

    bool delivered = sendPacket(packet, writer.position);

    uint8_t nackReason = 0;
    ResponseResult response = ResponseResult::Timeout;

    // The hub can't reply to a frame its radio never received, so after a failed send skip listening and just leave the gap
    if (delivered) {
      response = waitForResponse(nextMessageId, responseTimeoutMs + jitterMs, nackReason);
    } else {
      delay(jitterMs);
    }

    Serial.print("Attempt ");
    Serial.print(attempt);
    Serial.print("   : ");

    if (response == ResponseResult::Ack) {
      Serial.print("ACK in ");
      Serial.print((uint32_t)(millis() - attemptStartMs));
      Serial.println(" ms");
      return DeliveryResult::Acked;
    }

    if (response == ResponseResult::Nack) {
      Serial.print("NACK, reason ");
      Serial.print(nackReason);
      Serial.print(" (");
      Serial.print(nackReasonText(nackReason));
      Serial.println(")");

      // Only a busy hub is worth retrying straight away; for any other reason the same packet would be rejected again
      if (nackReason != nackReasonReceiverBusy) {
        return DeliveryResult::Nacked;
      }

      result = DeliveryResult::Nacked;
      continue;
    }

    Serial.println(delivered ? "Reached hub radio, no response" : "Not delivered");
    result = DeliveryResult::NoResponse;
  }

  return result;
}

// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  wakeTimeMs = millis();
  uint64_t sensorClockWakeupMs = 0;
  bool sensorClockWakeupMsValid = readSensorClockMs(sensorClockWakeupMs);

  if (waitForSerial) {
    while (!Serial && ((millis() - wakeTimeMs) < waitForSerialTimeoutMs)) {
      delay(10);
    }
  }

  Wire.begin();
  Wire.setTimeOut(50);

  // ----------------------------------------------------------
  // TMP119 IDENTIFICATION
  // ----------------------------------------------------------

  uint16_t deviceId = 0;

  tmp119Ready = readTmp119Register16(tmp119DeviceIdReg, deviceId) && deviceId == tmp119ExpectedId;

  const char *tmp119Status = "UNAVAILABLE (identification failed)";

  // ----------------------------------------------------------
  // WAKE-UP AND RETAINED STATE
  // ----------------------------------------------------------

  uint32_t wakeupCauses = esp_sleep_get_wakeup_causes();

  bool timerWakeup = (wakeupCauses & BIT(ESP_SLEEP_WAKEUP_TIMER)) != 0;

  // On a fresh startup or reset, clear the buffer, diagnostics, measurement deadline, session ID, message ID, sequence count and time sync
  if (!timerWakeup || sessionId == 0) {
    bufferStart = 0;
    bufferCount = 0;
    diagnostics = NodeDiagnostics{};
    nextMeasurementMs = 0;
    sessionId = generateSessionId();
    nextMessageId = 1;
    nextSequence = 1;
    timeSynced = false;
    utcOffsetMs = 0;
  }

  bool bootTimeKnown = timerWakeup && sensorClockWakeupMsValid && sensorClockSleepMsValid;
  int64_t sensorClockBootTimeMs = 0;
  if (bootTimeKnown) {
    sensorClockBootTimeMs = ((int64_t)sensorClockWakeupMs - (int64_t)sensorClockSleepMs) - (int64_t)sleepTimeMs - (int64_t)wakeTimeMs;
  }

  // Protect against an invalid retained buffer count or start position
  if (bufferCount > bufferCapacity || bufferStart >= bufferCapacity) {
    bufferCount = 0;
    bufferStart = 0;
  }

  // ----------------------------------------------------------
  // SHT45 IDENTIFICATION
  // ----------------------------------------------------------

  uint16_t sht45SerialHigh = 0;
  uint16_t sht45SerialLow = 0;
  SensorError sht45InitError = SensorError::None;

  sht45Ready = readSht45Words(sht45SerialCommand, &sht45SerialHigh, sht45SerialLow, sht45InitError);

  // ----------------------------------------------------------
  // TMP119 CONFIGURATION
  // ----------------------------------------------------------

  if (tmp119Ready) {

    uint16_t configuration = 0;

    // Set shutdown mode with 8x averaging, then read it back to confirm
    bool writeOK = writeTmp119Register16(tmp119ConfigReg, tmp119Shutdown8xConfig);
    bool readOK = writeOK && readTmp119Register16(tmp119ConfigReg, configuration);
    bool configOK = readOK && ((configuration & tmp119ModeAvgMask) == tmp119Shutdown8xExpected);

    tmp119Ready = configOK;

    tmp119Status = tmp119Ready ? "READY" : "UNAVAILABLE (configuration failed)";
  }

  if (!tmp119Ready) {
    diagnostics.tmp119InitFailures++;
  }

  if (!sht45Ready) {
    diagnostics.sht45InitFailures++;
  }

  // ----------------------------------------------------------
  // STARTUP REPORT
  // ----------------------------------------------------------

  Serial.println();
  Serial.println("========== SENSOR NODE ==========");

  Serial.print("Node ID     : ");
  Serial.println(nodeId, HEX);

  Serial.print("Session ID  : ");
  Serial.println(sessionId, HEX);

  Serial.print("Wake reason : ");
  Serial.println(timerWakeup ? "Deep sleep timer" : "Fresh startup / reset");

  Serial.print("Boot time   : ");
  if (bootTimeKnown) {
    Serial.print(sensorClockBootTimeMs);
    Serial.println(" ms");
  } else {
    Serial.println("N/A");
  }

  Serial.print("Buffer      : ");
  Serial.print(bufferCount);
  Serial.print("/");
  Serial.print(bufferCapacity);
  Serial.println(" stored");

  Serial.print("Time sync   : ");
  Serial.println(timeSynced ? "Synced to hub" : "Not synced");

  Serial.println();
  Serial.println("--- Sensor status ---");

  Serial.print("TMP119      : ");
  Serial.println(tmp119Status);

  Serial.print("SHT45       : ");

  if (sht45Ready) {
    Serial.println("READY");
  } else {
    Serial.print("UNAVAILABLE (");
    Serial.print(sensorErrorText(sht45InitError));
    Serial.println(")");
  }
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  // ----------------------------------------------------------
  // MEASUREMENT SCHEDULING
  // ----------------------------------------------------------

  if (!waitForMeasurementDeadline()) {
    Serial.println("WARNING: Measurement scheduling failed.");
    nextMeasurementMs = 0;
  }

  uint32_t cycleStartMs = millis();

  SensorNodeReading reading{};

  reading.timestampValid = readSensorClockMs(reading.timestampMs);

  reading.sequence = nextSequence;
  nextSequence++;

  // Re-establish the schedule following a scheduling failure
  if (nextMeasurementMs == 0 && reading.timestampValid) {
    nextMeasurementMs = reading.timestampMs;
  }

  // ----------------------------------------------------------
  // TAKE MEASUREMENTS
  // ----------------------------------------------------------

  // Temperature
  if (tmp119Ready) {
    reading.tmp119Valid = measureTemperature(reading.tmp119Raw, reading.tmp119Error);
  } else {
    reading.tmp119Valid = false;
    reading.tmp119Error = SensorError::NotInitialised;
  }

  // SHT45 temperature and relative humidity
  if (sht45Ready) {
    reading.sht45Valid = measureSht45(reading.sht45TemperatureRaw, reading.sht45HumidityRaw, reading.sht45Error);
  } else {
    reading.sht45Valid = false;
    reading.sht45Error = SensorError::NotInitialised;
  }

  // Diagnostics
  diagnostics.totalCycles++;

  if (reading.tmp119Valid) {
    diagnostics.temperatureSuccesses++;
  } else {
    diagnostics.temperatureFailures++;
  }

  if (reading.sht45Valid) {
    diagnostics.humiditySuccesses++;
  } else {
    diagnostics.humidityFailures++;
  }

  // ----------------------------------------------------------
  // STORE MEASUREMENT
  // ----------------------------------------------------------

  if (!writeToBuffer(reading)) {
    Serial.println("WARNING: Buffer full, oldest reading overwritten");
  }

  // ----------------------------------------------------------
  // CURRENT MEASUREMENT REPORT
  // ----------------------------------------------------------

  Serial.println();
  Serial.print("--- Measurement ");
  Serial.print(bufferCount);
  Serial.print("/");
  Serial.print(bufferCapacity);
  Serial.println(" ---");

  Serial.print("Sequence    : ");
  Serial.println(reading.sequence);

  Serial.print("TMP119 raw  : ");

  if (reading.tmp119Valid) {
    Serial.println(reading.tmp119Raw);
  } else {
    Serial.println("N/A");

    if (tmp119Ready && tmp119MeasurementError != nullptr) {
      Serial.print("  Error     : ");
      Serial.println(tmp119MeasurementError);
    }
  }

  Serial.print("SHT45 RH raw: ");

  if (reading.sht45Valid) {
    Serial.println(reading.sht45HumidityRaw);
  } else {
    Serial.println("N/A");
  }

  Serial.print("SHT45 T raw : ");

  if (reading.sht45Valid) {
    Serial.println(reading.sht45TemperatureRaw);
  } else {
    Serial.println("N/A");
  }

  Serial.print("Timestamp   : ");

  if (reading.timestampValid) {
    Serial.print(reading.timestampMs);
    Serial.println(" ms");
  } else {
    Serial.println("N/A");
  }

  // ----------------------------------------------------------
  // MEASUREMENT TIMING REPORT
  // ----------------------------------------------------------

  uint32_t measurementElapsedMs = millis() - cycleStartMs;

  Serial.println();
  Serial.print("Processing  : ");
  Serial.print(measurementElapsedMs);
  Serial.println(" ms");

  Serial.println("---------------------------------");

  // ----------------------------------------------------------
  // COMPLETED BATCH
  // ----------------------------------------------------------

  if (bufferCount >= sendThreshold) {

    uint8_t invalidTemperatures = 0;
    uint8_t invalidHumidities = 0;

    uint8_t sendCount = min(bufferCount, recordsPerPacket);

    Serial.println();
    Serial.println("========== BATCH READY ==========");

    for (uint8_t i = 0; i < sendCount; i++) {

      const SensorNodeReading &buffered = readingBuffer[(bufferStart + i) % bufferCapacity];

      Serial.print("Reading ");
      Serial.print(i + 1);

      Serial.print(" | Seq: ");
      Serial.print(buffered.sequence);

      Serial.print(" | TMP119 raw: ");

      if (buffered.tmp119Valid) {
        Serial.print(buffered.tmp119Raw);
      } else {
        Serial.print("N/A (");
        Serial.print(sensorErrorText(buffered.tmp119Error));
        Serial.print(")");
        invalidTemperatures++;
      }

      Serial.print(" | SHT45 RH raw: ");

      if (buffered.sht45Valid) {
        Serial.print(buffered.sht45HumidityRaw);
      } else {
        Serial.print("N/A (");
        Serial.print(sensorErrorText(buffered.sht45Error));
        Serial.print(")");
        invalidHumidities++;
      }

      Serial.print(" | SHT45 T raw: ");

      if (buffered.sht45Valid) {
        Serial.print(buffered.sht45TemperatureRaw);
      } else {
        Serial.print("N/A");
      }

      Serial.print(" | Timestamp: ");

      if (buffered.timestampValid) {
        Serial.print(buffered.timestampMs);
        Serial.println(" ms");
      } else {
        Serial.println("N/A");
      }
    }

    Serial.println();
    Serial.print("Invalid readings: Temp ");
    Serial.print(invalidTemperatures);
    Serial.print(" | Humidity ");
    Serial.println(invalidHumidities);

    Serial.println();
    Serial.println("--- Node diagnostics ---");

    Serial.print("Total cycles        : ");
    Serial.println(diagnostics.totalCycles);

    Serial.print("TMP119 successes    : ");
    Serial.println(diagnostics.temperatureSuccesses);

    Serial.print("TMP119 failures     : ");
    Serial.println(diagnostics.temperatureFailures);

    Serial.print("SHT45 successes     : ");
    Serial.println(diagnostics.humiditySuccesses);

    Serial.print("SHT45 failures      : ");
    Serial.println(diagnostics.humidityFailures);

    Serial.print("TMP119 init failures: ");
    Serial.println(diagnostics.tmp119InitFailures);

    Serial.print("SHT45 init failures : ");
    Serial.println(diagnostics.sht45InitFailures);

    Serial.print("Missed deadlines    : ");
    Serial.println(diagnostics.missedDeadlines);

    Serial.print("Readings overwritten: ");
    Serial.println(diagnostics.overwrittenReadings);

    Serial.println("=================================");

    uint32_t radioStartMs = millis();
    // Send the batch to the hub; it is released only once the hub ACKs it
    if (initialiseRadio()) {

      DeliveryResult delivery = deliverBatch(sendCount);

      Serial.print("Delivery    : ");

      switch (delivery) {
        case DeliveryResult::Acked:
          Serial.println("ACKed, readings released");
          releaseOldestFromBuffer(sendCount);
          break;
        case DeliveryResult::Nacked:
          Serial.println("NACKed, readings kept");
          break;
        case DeliveryResult::NoResponse:
          Serial.println("No ACK, readings kept");
          break;
        case DeliveryResult::BuildFailed:
          Serial.println("Packet could not be built, readings discarded");
          releaseOldestFromBuffer(sendCount);
          break;
      }

      Serial.print("Time sync   : ");

      if (!timeSyncReceived) {
        Serial.println("None received");
      } else if (timeSyncFirst) {
        Serial.println("Applied, first since startup");
      } else {
        Serial.print("Applied, offset changed by ");
        Serial.print(timeSyncAdjustmentMs);
        Serial.println(" ms");
      }

      // Every attempt above was the same message; the next transmission is a new one
      nextMessageId++;
    } else {
      Serial.println("Delivery    : Radio unavailable, readings kept");
    }

    if (shutdownRadio()) {
      uint32_t radioStopMs = millis();
      Serial.println("Radio shutdown successful.");
      Serial.print("Radio awake time: ");
      Serial.print(radioStopMs - radioStartMs);
      Serial.println(" ms");
    }
  }

  // ----------------------------------------------------------
  // SLEEP SCHEDULING
  // ----------------------------------------------------------

  uint32_t sleepMs = measurementIntervalMs;

  bool scheduleValid = advanceMeasurementDeadline();

  if (scheduleValid && enableDeepSleep) {
    scheduleValid = calculateSleepDurationMs(sleepMs);
  }

  // Fall back to interval-based timing if scheduling fails
  if (!scheduleValid) {
    Serial.println("WARNING: Sleep scheduling failed.");
    nextMeasurementMs = 0;
    sleepMs = measurementIntervalMs;
  }

  // ----------------------------------------------------------
  // SLEEP / DEVELOPMENT MODE
  // ----------------------------------------------------------

  if (enableDeepSleep) {

    if (sleepMs > 0) {

      if (esp_sleep_enable_timer_wakeup(sleepMs * 1000ULL) != ESP_OK) {
        Serial.println("Sleep timer configuration failed.");
        delay(sleepMs);
        return;
      }

      uint32_t sleepStartMs = millis();
      Serial.print("Awake time: ");
      Serial.print(sleepStartMs - wakeTimeMs);
      Serial.println(" ms");

      Serial.flush();

      sensorClockSleepMsValid = readSensorClockMs(sensorClockSleepMs);

      sleepTimeMs = sleepMs;

      esp_deep_sleep_start();
    }

  } else {

    if (!scheduleValid) {
      delay(measurementIntervalMs);
    }
  }
}