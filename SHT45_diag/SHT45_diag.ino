#include "Adafruit_SHT4x.h"

Adafruit_SHT4x sht45 = Adafruit_SHT4x();

void setup() {
  Serial.begin(115200);

  // Wait for serial connection
  while (!Serial)
    delay(10);

  // Enumerate connected devices
  Serial.println("Checking for connected devices...");
  if (!sht45.begin()) {
    Serial.println("SHT45 not found.");
    while (1) delay(1);
  }
  Serial.print("SHT45 found. ");
  Serial.print("Serial number: ");
  Serial.println(sht45.readSerial(), HEX);

  // Set precision level
  Serial.print("Precision level: ");
  sht45.setPrecision(SHT4X_HIGH_PRECISION);
  sht4x_precision_t precision = sht45.getPrecision();
  
  if (precision == SHT4X_HIGH_PRECISION) {
    Serial.println("High");
  }
  else if (precision == SHT4X_MED_PRECISION) {
    Serial.println("Medium");
  }
  else if (precision == SHT4X_LOW_PRECISION) {
    Serial.println("Low");
  }
  Serial.println("====================================");
}



void loop() {
  sensors_event_t humidity, temp;

  // 1. Take 10 pre-heater measurements for baseline with 1 sec delay between them
  sht45.setHeater(SHT4X_NO_HEATER);

  // Define amount of baseline measurements and interval between each
  const int baselineCount = 10;
  const int baselineIntervalMs = 1000;

  // Define arrays to store baseline measurements
  float baselineTemp[baselineCount];
  float baselineHum[baselineCount];

  Serial.println("Gathering baseline measurements...");

  // Collect the baseline measurements
  for (int i = 0; i < baselineCount; i++) {

    // Take measurement
    if (!sht45.getEvent(&humidity, &temp)) {
      Serial.print("Initial Measurement ");
      Serial.print(i + 1);
      Serial.println(" failed.");
      delay(5000);
      return;
    }

    // Store measurement readings in the arrays
    baselineTemp[i] = temp.temperature;
    baselineHum[i] = humidity.relative_humidity;

    // Display the baseline readings
    Serial.print("Baseline ");
    Serial.print(i + 1);
    Serial.print(" - Temperature: ");
    Serial.print(baselineTemp[i], 2);
    Serial.print("°C | Humidity: ");
    Serial.print(baselineHum[i], 2);
    Serial.println("% RH");
  
    // Wait 1 second between measurements
    if (i < baselineCount - 1) {
      delay(baselineIntervalMs);
    }
  }

  // Initialise totals and baseline min/max values
  float sumTemp = 0.0;
  float sumHum = 0.0;

  float minTemp = baselineTemp[0];
  float maxTemp = baselineTemp[0];
  float minHum = baselineHum[0];
  float maxHum = baselineHum[0];

  // Calculate totals, minimums and maximums
  for (int i = 0; i < baselineCount; i++) {
    sumTemp += baselineTemp[i];
    sumHum += baselineHum[i];

    minTemp = min(minTemp, baselineTemp[i]);
    maxTemp = max(maxTemp, baselineTemp[i]);

    minHum = min(minHum, baselineHum[i]);
    maxHum = max(maxHum, baselineHum[i]);
  }

  // Calculate averages and ranges
  float baselinetemp = sumTemp / baselineCount;
  float baselinehum = sumHum / baselineCount;

  float tempRange = maxTemp - minTemp;
  float humRange = maxHum - minHum;

  // Display baseline statistics
  Serial.println("------------------------------------");
  Serial.println("Initial pre-heater statistics:");

  Serial.print("Average temperature: ");
  Serial.print(baselinetemp, 2);
  Serial.println("°C");

  Serial.print("Average humidity: ");
  Serial.print(baselinehum, 2);
  Serial.println("% RH");

  Serial.print("Minimum temperature: ");
  Serial.print(minTemp, 2);
  Serial.println("°C");

  Serial.print("Maximum temperature: ");
  Serial.print(maxTemp, 2);
  Serial.println("°C");

  Serial.print("Minimum humidity: ");
  Serial.print(minHum, 2);
  Serial.println("% RH");

  Serial.print("Maximum humidity: ");
  Serial.print(maxHum, 2);
  Serial.println("% RH");

  Serial.print("Temperature range: ");
  Serial.print(tempRange, 2);
  Serial.println("°C");

  Serial.print("Humidity range: ");
  Serial.print(humRange, 2);
  Serial.println(" percentage points RH");

  Serial.println("====================================");


  // 2. Activate heater and measure
  Serial.println("Activating heater...");
  sht45.setHeater(SHT4X_HIGH_HEATER_1S);

  if (!sht45.getEvent(&humidity, &temp)) {
    Serial.println("Heater measurement failed.");
    sht45.setHeater(SHT4X_NO_HEATER);
    delay(5000);
    return;
  }

  // Start timer after heater measurement run
  const uint32_t recoveryStartMs = millis();

  Serial.println("Heated reading: ");
  Serial.print("Temperature: "); Serial.print(temp.temperature); Serial.println("°C");
  Serial.print("Humidity: "); Serial.print(humidity.relative_humidity); Serial.println("% RH");
  Serial.println("====================================");

  // 3. Deactivate heater
  sht45.setHeater(SHT4X_NO_HEATER);

  // Define sample intervals and experiment timeframe
  const uint32_t sampleIntervalMs = 5000;
  const uint32_t recoveryDurationMs = 180000;

  // Define tolerance limits
  const float tempTolerance = 0.05;
  const float humidityTolerance = 0.3;
  const int requiredConsecutiveReadings = 3;

  int consecutiveWithinTolerance = 0;
  bool recoveryFound = false;
  uint32_t recoveryTimeMs = 0;

  // 4. Take new measurements at 5 sec intervals 0 -> ...
  for (uint32_t targetMs = 0;
    targetMs <= recoveryDurationMs;
    targetMs += sampleIntervalMs) {

      // Wait until scheduled start time
      while ((uint32_t)(millis() - recoveryStartMs) < targetMs) {
        delay(1);
      }

      // Capture time immediately before measurement starts
      uint32_t readingStartMs = millis();

      // Take measurement
      bool readingSucceeded = sht45.getEvent(&humidity, &temp);

      // Record when the measurement ended
      uint32_t readingEndMs = millis();

      // Calculate when measurement operation started in relation to the heater measurement
      uint32_t actualStartMs = readingStartMs - recoveryStartMs;
      // Calculate when measurement operation finished in relation to the heater measurement
      uint32_t actualElapsedMs = readingEndMs - recoveryStartMs;
      // Calculate measurement elapsed time
      uint32_t readingDurationMs = readingEndMs - readingStartMs;

      // Print scheduled and actual times
      Serial.print("Scheduled measurement start (s): ");
      Serial.println(targetMs / 1000.0, 1);

      Serial.print("Actual measurement start (s): ");
      Serial.println(actualStartMs / 1000.0, 3);

      Serial.print("Actual completion time (s): ");
      Serial.println(actualElapsedMs / 1000.0, 3);

      Serial.print("Measurement duration (ms): ");
      Serial.println(readingDurationMs);

      if (readingSucceeded) {

        float tempDeviation = temp.temperature - baselinetemp;
        float humidityDeviation = humidity.relative_humidity - baselinehum;

        bool tempWithinTolerance = 
          tempDeviation >= -tempTolerance &&
          tempDeviation <= tempTolerance;
        bool humidityWithinTolerance =
          humidityDeviation >= -humidityTolerance &&
          humidityDeviation <= humidityTolerance;
        
        if (tempWithinTolerance && humidityWithinTolerance) {
          consecutiveWithinTolerance++;
        }
        else {
          consecutiveWithinTolerance = 0;
        }

        // Log the time the recovery crtieria is met
        if (!recoveryFound && consecutiveWithinTolerance >= requiredConsecutiveReadings) {
          recoveryFound = true;
          recoveryTimeMs = actualElapsedMs;
        }

        Serial.print("Temperature: ");
        Serial.print(temp.temperature);
        Serial.println("°C");

        Serial.print("Humidity: ");
        Serial.print(humidity.relative_humidity);
        Serial.println("% RH");

        Serial.print("Temperature deviation: ");
        if (tempDeviation > 0) Serial.print("+");
        Serial.print(tempDeviation, 3);
        Serial.println("°C");

        Serial.print("Humidity deviation: ");
        if (humidityDeviation > 0) Serial.print("+");
        Serial.print(humidityDeviation, 3);
        Serial.println("% RH");

      }
      else {
        Serial.println("Measurement failed.");
        consecutiveWithinTolerance = 0;
      }
      Serial.println("====================================");
    }

  Serial.println();
  Serial.println("####################################");
  Serial.println("       RECOVERY TEST SUMMARY");
  Serial.println("####################################");

  if (recoveryFound) {
    Serial.println("RESULT: RECOVERY CRITERIA MET");

    Serial.print("Recovery detected at: ");
    Serial.print(recoveryTimeMs / 1000.0, 3);
    Serial.println(" seconds.");
  }
  else {
    Serial.println("RESULT: RECOVERY NOT DETECTED");
    Serial.print("Criteria were not met within  ");
    Serial.print(recoveryDurationMs / 1000.0, 1);
    Serial.println(" seconds.");
  }
  Serial.println();
  Serial.println("Recovery criteria used:");

  Serial.print("Temperature deviation: +/- ");
  Serial.print(tempTolerance, 2);
  Serial.println(" °C");

  Serial.print("Humidity deviation: +/- ");
  Serial.print(humidityTolerance, 2);
  Serial.println(" percentage points RH");

  Serial.print("Required consecutive qualifying readings: ");
  Serial.println(requiredConsecutiveReadings);

  Serial.println();
  Serial.println("Starting new measurement round in 5 mins");
  Serial.println("####################################");
  delay(300000);  
}