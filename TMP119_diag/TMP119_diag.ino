#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_TMP119.h>

Adafruit_TMP119 tmp119;

// ====================================
// Configuration
// ====================================

const uint32_t testDurationMs = 60000;
const uint32_t testCooldownMs = 30000;

const uint8_t tmp119AlertPin = 14;

const uint8_t tmp119I2CAddress = 0x48;
const uint8_t tmp119TemperatureRegister = 0x00;
const uint8_t tmp119ConfigRegister = 0x01;

const uint8_t maxTemperatureReadAttempts = 3;
const uint16_t temperatureRetryDelayMs = 2;


// ====================================
// Data-ready interrupt variables
// ====================================

volatile bool dataReadyPending = false;
volatile uint32_t dataReadyTimestampUs = 0;


// ====================================
// Interrupt handler
// ====================================

void IRAM_ATTR tmp119DataReadyISR() {

  // Record when the sensor signals that data is ready
  dataReadyTimestampUs = micros();

  // Notify the main program
  dataReadyPending = true;
}


// ====================================
// Read a 16-bit sensor register
// ====================================

bool readRegister16(uint8_t registerAddress,
                    uint16_t &value) {

  // Select the register
  Wire.beginTransmission(tmp119I2CAddress);
  Wire.write(registerAddress);

  // Issue a repeated start
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  // Request two bytes
  uint8_t bytesReceived =
    Wire.requestFrom(tmp119I2CAddress, (uint8_t)2);

  if (bytesReceived != 2) {

    // Discard any remaining bytes
    while (Wire.available()) {
      Wire.read();
    }

    return false;
  }

  int msb = Wire.read();
  int lsb = Wire.read();

  if (msb < 0 || lsb < 0) {
    return false;
  }

  value = ((uint16_t)msb << 8) | (uint16_t)lsb;

  return true;
}


// ====================================
// Write a 16-bit sensor register
// ====================================

bool writeRegister16(uint8_t registerAddress,
                     uint16_t value) {

  Wire.beginTransmission(tmp119I2CAddress);

  Wire.write(registerAddress);
  Wire.write((uint8_t)(value >> 8));
  Wire.write((uint8_t)(value & 0xFF));

  return Wire.endTransmission() == 0;
}


// ====================================
// Read temperature with retries
// ====================================

bool readTemperature(
  float &temperatureC,
  uint8_t *attemptsUsed = nullptr,
  bool *flagClearSucceeded = nullptr
) {

  uint16_t rawValue = 0;

  // Initialise optional output parameters
  if (attemptsUsed != nullptr) {
    *attemptsUsed = 0;
  }

  if (flagClearSucceeded != nullptr) {
    *flagClearSucceeded = false;
  }

  // Attempt to read the temperature
  for (
    uint8_t attempt = 1;
    attempt <= maxTemperatureReadAttempts;
    attempt++
  ) {

    if (attemptsUsed != nullptr) {
      *attemptsUsed = attempt;
    }

    if (readRegister16(
          tmp119TemperatureRegister,
          rawValue
        )) {

      // Convert signed register value to Celsius
      int16_t signedValue = (int16_t)rawValue;

      temperatureC = signedValue * 0.0078125f;

      return true;
    }

    // Wait briefly before retrying
    if (attempt < maxTemperatureReadAttempts) {
      delay(temperatureRetryDelayMs);
    }
  }

  // All attempts failed.
  // Try reading the configuration register to clear
  // the data-ready flag and release the INT output.

  uint16_t configValue;

  bool flagCleared =
    readRegister16(tmp119ConfigRegister, configValue);

  if (flagClearSucceeded != nullptr) {
    *flagClearSucceeded = flagCleared;
  }

  return false;
}


// ====================================
// Configure INT for data-ready signalling
// ====================================

bool enableDataReadyOutput() {

  uint16_t config;

  if (!readRegister16(tmp119ConfigRegister, config)) {
    return false;
  }

  // Bit 2: INT reflects the data-ready flag
  config |= (1U << 2);

  // Bit 3: active-low output
  config &= ~(1U << 3);

  return writeRegister16(tmp119ConfigRegister, config);
}


// ====================================
// Prepare measurement window
// ====================================

bool prepareMeasurementWindow(uint32_t &testStartUs) {

  // Clear any outstanding data-ready flag
  float discardedTemperature;

  bool initialReadSucceeded =
    readTemperature(discardedTemperature);

  // Reset pending event and establish the timer
  noInterrupts();

  dataReadyPending = false;
  testStartUs = micros();

  interrupts();

  // Catch a data-ready signal that occurred during setup
  if (digitalRead(tmp119AlertPin) == LOW) {

    noInterrupts();

    if (!dataReadyPending) {
      dataReadyTimestampUs = micros();
      dataReadyPending = true;
    }

    interrupts();
  }

  return initialReadSucceeded;
}


// ====================================
// Setup
// ====================================

void setup() {

  Serial.begin(115200);

  // Wait for serial connection
  while (!Serial) {
    delay(10);
  }

  Serial.println("Checking for connected devices...");

  if (!tmp119.begin()) {

    Serial.println("TMP119 not found.");

    while (1) {
      delay(1);
    }
  }

  Serial.println("TMP119 found.");

  // Configure sensor settings
  bool modeSet =
    tmp119.setMeasurementMode(TMP117_MODE_CONTINUOUS);

  bool averagingSet =
    tmp119.setAveragedSampleCount(TMP117_AVERAGE_1X);

  bool readDelaySet =
    tmp119.setReadDelay(TMP117_DELAY_125_MS);

  // Stop if configuration fails
  if (!modeSet || !averagingSet || !readDelaySet) {

    Serial.println("Failed to configure TMP119.");

    while (1) {
      delay(10);
    }
  }


  // ------------------------------------
  // Print sensor configuration
  // ------------------------------------

  Serial.println("====================================");
  Serial.println("       SENSOR CONFIGURATION");
  Serial.println("====================================");

  Serial.print("Measurement mode: ");

  tmp117_mode_t mode = tmp119.getMeasurementMode();

  if (mode == TMP117_MODE_SHUTDOWN) {
    Serial.println("Shut down");
  }
  else if (mode == TMP117_MODE_ONE_SHOT) {
    Serial.println("One shot");
  }
  else if (mode == TMP117_MODE_CONTINUOUS) {
    Serial.println("Continuous");
  }

  Serial.print("Averaged sample count: ");

  tmp117_average_count_t count =
    tmp119.getAveragedSampleCount();

  if (count == TMP117_AVERAGE_1X) {
    Serial.println("1");
  }
  else if (count == TMP117_AVERAGE_8X) {
    Serial.println("8");
  }
  else if (count == TMP117_AVERAGE_32X) {
    Serial.println("32");
  }
  else if (count == TMP117_AVERAGE_64X) {
    Serial.println("64");
  }

  Serial.print("Read delay (ms): ");

  tmp117_delay_t interval = tmp119.getReadDelay();

  if (interval == TMP117_DELAY_0_MS) {
    Serial.println("0");
  }
  else if (interval == TMP117_DELAY_125_MS) {
    Serial.println("125");
  }
  else if (interval == TMP117_DELAY_250_MS) {
    Serial.println("250");
  }
  else if (interval == TMP117_DELAY_500_MS) {
    Serial.println("500");
  }
  else if (interval == TMP117_DELAY_1000_MS) {
    Serial.println("1000");
  }
  else if (interval == TMP117_DELAY_4000_MS) {
    Serial.println("4000");
  }
  else if (interval == TMP117_DELAY_8000_MS) {
    Serial.println("8000");
  }
  else if (interval == TMP117_DELAY_16000_MS) {
    Serial.println("16000");
  }

  Serial.println("====================================");


  // ------------------------------------
  // Configure INT pin
  // ------------------------------------

  pinMode(tmp119AlertPin, INPUT_PULLUP);

  if (!enableDataReadyOutput()) {

    Serial.println("Failed to configure data-ready output.");

    while (1) {
      delay(10);
    }
  }

  // Detect the active-low data-ready signal
  attachInterrupt(
    digitalPinToInterrupt(tmp119AlertPin),
    tmp119DataReadyISR,
    FALLING
  );

  Serial.println("Data-ready interrupt enabled.");

  Serial.print("INT connected to GPIO ");
  Serial.println(tmp119AlertPin);

  Serial.println("====================================");
}


// ====================================
// Main measurement loop
// ====================================

void loop() {

  // Start measurement window
  uint32_t testStartUs = 0;

  // Temperature statistics
  uint32_t measurementCount = 0;
  uint32_t temperatureReadErrors = 0;

  double temperatureSum = 0.0;

  float minTemp = 0.0;
  float maxTemp = 0.0;

  // Retry statistics
  uint32_t temperatureReadRetryAttempts = 0;
  uint32_t temperatureReadsRecovered = 0;

  // Count failed attempts to clear the data-ready flag
  uint32_t dataReadyRecoveryFailures = 0;

  // Timing statistics
  uint32_t dataReadyEventCount = 0;

  uint32_t intervalCount = 0;
  uint64_t intervalSumUs = 0;

  uint32_t minIntervalUs = 0;
  uint32_t maxIntervalUs = 0;

  uint32_t lastReadingUs = 0;
  bool havePreviousReading = false;


  Serial.println();
  Serial.println("Starting measurement window...");
  Serial.println("====================================");

  if (!prepareMeasurementWindow(testStartUs)) {
    Serial.println("Warning: initial temperature read failed.");
  }


  // ------------------------------------
  // Collect measurements
  // ------------------------------------

  while (
    (uint32_t)(micros() - testStartUs) <
    testDurationMs * 1000UL
  ) {

    bool eventAvailable = false;
    uint32_t eventTimestampUs = 0;

    // Safely retrieve the pending interrupt timestamp
    noInterrupts();

    if (dataReadyPending) {

      eventTimestampUs = dataReadyTimestampUs;
      dataReadyPending = false;

      eventAvailable = true;
    }

    interrupts();


    // Wait briefly if no new event is available
    if (!eventAvailable) {
      delay(1);
      continue;
    }

    // Calculate event time relative to test start
    uint32_t elapsedUs = eventTimestampUs - testStartUs;

    // Ignore events outside the measurement window
    if (
      elapsedUs >= testDurationMs * 1000UL
    ) {
      break;
    }

    dataReadyEventCount++;


    // ------------------------------------
    // Calculate interval since last event
    // ------------------------------------

    if (havePreviousReading) {

      uint32_t intervalUs =
        eventTimestampUs - lastReadingUs;

      if (intervalCount == 0) {

        minIntervalUs = intervalUs;
        maxIntervalUs = intervalUs;
      }
      else {

        if (intervalUs < minIntervalUs) {
          minIntervalUs = intervalUs;
        }

        if (intervalUs > maxIntervalUs) {
          maxIntervalUs = intervalUs;
        }
      }

      intervalSumUs += intervalUs;
      intervalCount++;
    }

    lastReadingUs = eventTimestampUs;
    havePreviousReading = true;


    // ------------------------------------
    // Read temperature with retries
    // ------------------------------------

    float reading;
    uint8_t attemptsUsed = 0;
    bool flagClearSucceeded = false;

    bool readingSucceeded = readTemperature(
      reading,
      &attemptsUsed,
      &flagClearSucceeded
    );

    // Count additional attempts made after the first
    if (attemptsUsed > 1) {
      temperatureReadRetryAttempts += attemptsUsed - 1;
    }

    // Handle an unrecovered temperature-read failure
    if (!readingSucceeded) {

      temperatureReadErrors++;

      if (!flagClearSucceeded) {
        dataReadyRecoveryFailures++;
      }

      Serial.println(
        "Temperature read failed after all attempts."
      );

      continue;
    }

    // Record readings recovered by retry
    if (attemptsUsed > 1) {
      temperatureReadsRecovered++;
    }


    // ------------------------------------
    // Update temperature statistics
    // ------------------------------------

    if (measurementCount == 0) {

      minTemp = reading;
      maxTemp = reading;
    }
    else {

      if (reading < minTemp) {
        minTemp = reading;
      }

      if (reading > maxTemp) {
        maxTemp = reading;
      }
    }

    temperatureSum += reading;
    measurementCount++;


    // ------------------------------------
    // Display measurement
    // ------------------------------------

    Serial.print("Elapsed: ");
    Serial.print(elapsedUs / 1000000.0, 3);
    Serial.print("s | Temperature: ");

    Serial.print(reading, 4);
    Serial.println("°C");
  }


  // ====================================
  // Measurement summary
  // ====================================

  Serial.println();
  Serial.println("####################################");
  Serial.println("       MEASUREMENT SUMMARY");
  Serial.println("####################################");

  Serial.print("Measurement window: ");
  Serial.print(testDurationMs / 1000);
  Serial.println("s");

  Serial.print("Data-ready events: ");
  Serial.println(dataReadyEventCount);

  Serial.print("Successful measurements: ");
  Serial.println(measurementCount);

  Serial.print("Temperature read errors: ");
  Serial.println(temperatureReadErrors);

  Serial.print("Additional read attempts: ");
  Serial.println(temperatureReadRetryAttempts);

  Serial.print("Readings recovered by retry: ");
  Serial.println(temperatureReadsRecovered);

  Serial.print("Data-ready recovery failures: ");
  Serial.println(dataReadyRecoveryFailures);


  // ------------------------------------
  // Temperature statistics
  // ------------------------------------

  if (measurementCount > 0) {

    double averageTemp =
      temperatureSum / measurementCount;

    float tempRange = maxTemp - minTemp;

    Serial.print("Average temperature: ");
    Serial.print(averageTemp, 4);
    Serial.println("°C");

    Serial.print("Minimum temperature: ");
    Serial.print(minTemp, 4);
    Serial.println("°C");

    Serial.print("Maximum temperature: ");
    Serial.print(maxTemp, 4);
    Serial.println("°C");

    Serial.print("Temperature range: ");
    Serial.print(tempRange, 4);
    Serial.println("°C");
  }
  else {
    Serial.println("No successful measurements collected.");
  }


  // ------------------------------------
  // Timing statistics
  // ------------------------------------

  if (intervalCount > 0) {

    double averageIntervalMs =
      (double)intervalSumUs / intervalCount / 1000.0;

    Serial.println();

    Serial.print("Measured intervals: ");
    Serial.println(intervalCount);

    Serial.print("Average interval: ");
    Serial.print(averageIntervalMs, 3);
    Serial.println("ms");

    Serial.print("Minimum interval: ");
    Serial.print(minIntervalUs / 1000.0, 3);
    Serial.println("ms");

    Serial.print("Maximum interval: ");
    Serial.print(maxIntervalUs / 1000.0, 3);
    Serial.println("ms");
  }
  else {
    Serial.println("Insufficient readings for interval statistics.");
  }


  // ====================================
  // Cooldown
  // ====================================

  Serial.println("####################################");
  Serial.println();

  Serial.println("====================================");
  Serial.println("Measurement window complete.");

  Serial.print("Starting new measurement window in ");
  Serial.print(testCooldownMs / 1000);
  Serial.println("s.");

  Serial.println("====================================");

  delay(testCooldownMs);
}