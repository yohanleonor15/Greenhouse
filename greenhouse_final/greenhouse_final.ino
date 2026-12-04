#include <Wire.h>
#include <LiquidCrystal_I2C.h>   // install "LiquidCrystal I2C" (Frank de Brabander)

LiquidCrystal_I2C lcd(0x27, 16, 2);   // try 0x3F if the screen stays blank

// =====================================
// SETTINGS TO CHECK / CALIBRATE ON THE REAL HARDWARE
// =====================================

// Measure the Arduino's 5V pin with a multimeter and put the real value here
// (USB power is often 4.7-4.9 V; using 5.0 can make the TMP36 read 2-3 C off).
const float VREF = 5.0;

// TEMPERATURE CALIBRATION OFFSET (degrees C)
// 1. Put a phone/kitchen thermometer next to the TMP36 for 5 minutes.
// 2. Compare it with "Temperature" on the Serial Monitor.
// 3. TEMP_OFFSET = (real temperature) - (Arduino reading).
//    Example: thermometer says 28.0, Arduino says 31.5  ->  TEMP_OFFSET = -3.5
// Only use this for small errors (a few degrees). A big error like 60 C at
// room temperature is a WIRING/SENSOR problem, not something to hide here.
const float TEMP_OFFSET = 0.0;   // use only for a small leftover error after testing

// How long (ms) the fan pauses while the temperature is read.
// If the reading still jumps when the fan turns on, try 50.
const int FAN_PAUSE_MS = 30;

// Most 5V relay modules turn ON with LOW. Upload, watch/listen to the relay:
// if the pump runs when it should be off (or vice versa), flip this.
const bool RELAY_ACTIVE_LOW = true;    // our relay module turns ON with LOW (confirmed by testing)

// Capacitive soil sensor v1.2 (tested): the value DROPS when the soil gets wet.
//   HIGH value = DRY soil, LOW value = WET soil.
// Read "Soil Value" on the Serial Monitor in dry soil and in freshly watered soil,
// then set this roughly halfway between the two numbers.
// At or above this value = DRY (pump waters). Below it = WET.
const int dryThreshold = 600;   // below 600 = WET, 600 and above = DRY

// Re-start the LCD every this many ms so it recovers if pump/relay noise
// freezes it. Set to 0 to turn off.
const unsigned long LCD_REFRESH_MS = 10000;

// Pump timing
const unsigned long PUMP_ON_MS = 3000;   // water for 3 s per burst
const unsigned long SOAK_MS    = 15000;  // wait 15 s for water to soak in before re-checking
const int MAX_WATER_CYCLES     = 5;
// After power-up or a reset, keep the pump OFF for this long.
// If the pump is resetting the Arduino, this stops it from running nonstop
// (the LCD will show "P:---" right after every reset, which reveals the problem).
const unsigned long STARTUP_DELAY_MS = 10000;      // bursts in a row without soil getting wet -> stop (safety)

// Temperature thresholds (unchanged from previous version)
const float HEATER_ON_TEMP  = 26.0;
const float HEATER_OFF_TEMP = 27.0;
const float FAN_ON_TEMP     = 30.0;
const float FAN_OFF_TEMP    = 29.0;   // if the fan flickers on/off, try 28.5
const float FAN_75_TEMP     = 32.0;
const float FAN_100_TEMP    = 34.0;

// =====================================
// PINS
// =====================================

// TEMPERATURE CONTROL PINS
const int tempPin = A0;
const int heaterLED = 13;
const int fanLED = 11;
const int fanMotor = 9;

// SOIL MOISTURE CONTROL PINS
const int soilPin = A1;
const int relayPin = 2;

// SENSOR SETTINGS
const bool useLM35 = false;   // false = TMP36, true = LM35

// =====================================
// SYSTEM VARIABLES
// =====================================

float temperature = 0;
float tempVoltage = 0;   // sensor voltage, for checking the TMP36
float tempRawADC = 0;    // averaged ADC value (0-1023)
int soilValue = 0;
int fanSpeed = 0;

bool heaterOn = false;
bool fanOn = false;
bool soilDry = false;
bool pumpOn = false;

// Pump state machine
enum PumpState { PUMP_IDLE, PUMP_WATERING, PUMP_SOAKING };
PumpState pumpState = PUMP_IDLE;
unsigned long pumpTimer = 0;
int waterCycles = 0;
bool pumpLockout = false;   // true = pumped too many times without soil getting wet

// TIMING
unsigned long lastTemp = 0;
unsigned long lastSoil = 0;
unsigned long lastLcdReset = 0;

// CUSTOM DEGREE SYMBOL
byte degreeSymbol[8] = {
  B00110,
  B01001,
  B01001,
  B00110,
  B00000,
  B00000,
  B00000,
  B00000
};

// =====================================
// RELAY HELPER
// =====================================

void setRelay(bool on) {
  if (RELAY_ACTIVE_LOW) {
    digitalWrite(relayPin, on ? LOW : HIGH);
  } else {
    digitalWrite(relayPin, on ? HIGH : LOW);
  }
}

// Re-start the LCD (clears any garbage caused by electrical noise)
void restartLCD() {
  lcd.init();
  lcd.backlight();
  lcd.createChar(0, degreeSymbol);
}

void setup() {


  // Set the relay to OFF before making the pin an output,
  // so the pump never pulses on at power-up.
  setRelay(false);
  pinMode(relayPin, OUTPUT);
  setRelay(false);

  pinMode(tempPin, INPUT);
  pinMode(soilPin, INPUT);

  pinMode(heaterLED, OUTPUT);
  pinMode(fanLED, OUTPUT);
  pinMode(fanMotor, OUTPUT);

  digitalWrite(heaterLED, LOW);
  digitalWrite(fanLED, LOW);
  analogWrite(fanMotor, 0);

  restartLCD();

  Serial.begin(9600);

  // If this line appears more than once while running, the Arduino is
  // resetting (usually the pump/relay pulling the power down).
  Serial.println();
  Serial.println(F("=== GREENHOUSE STARTED ==="));

  controlTemperature();
  readSoilMoisture();
  updateLCD();
}

void loop() {


  unsigned long currentTime = millis();
  bool updated = false;

  // Temperature control every 500 ms
  if (currentTime - lastTemp >= 500) {
    lastTemp = currentTime;
    controlTemperature();
    updated = true;
  }

  // Soil moisture reading every 1000 ms
  if (currentTime - lastSoil >= 1000) {
    lastSoil = currentTime;
    readSoilMoisture();
    printSerialData();
    updated = true;
  }

  // Pump is checked every loop so the burst stops on time
  if (controlPump(currentTime)) {
    updated = true;
  }

  // IMPORTANT: no LCD communication while the pump is running.
  // The pump's electrical noise can freeze the LCD's I2C wires, and if the
  // Arduino gets stuck inside an LCD command, it can never turn the pump off.
  if (pumpState != PUMP_WATERING) {

    // Periodically re-start the LCD in case electrical noise garbled it
    if (LCD_REFRESH_MS > 0 && currentTime - lastLcdReset >= LCD_REFRESH_MS) {
      lastLcdReset = currentTime;
      restartLCD();
      updated = true;
    }

    if (updated) {
      updateLCD();
    }
  }
}

// =====================================
// TEMPERATURE CONTROL (driven only by the sensor)
// =====================================

void controlTemperature() {

  // The fan's current flows through the shared GND wire and pushes the TMP36
  // reading UP by many degrees while the fan runs. So: pause the fan for a
  // moment, take the reading while the circuit is quiet, then the fan is
  // switched back on at the end of this function. (Too short to hear/feel.)
  if (fanSpeed > 0) {
    analogWrite(fanMotor, 0);
    delay(FAN_PAUSE_MS);
  }

  analogRead(tempPin);  // throwaway read to let the ADC settle

  long total = 0;

  // Average 20 temperature readings
  for (int i = 0; i < 20; i++) {
    total += analogRead(tempPin);
  }

  float sensorValue = total / 20.0;
  float voltage = sensorValue * (VREF / 1024.0);
  tempRawADC = sensorValue;
  tempVoltage = voltage;

  // Temperature conversion (the only place "temperature" is set)
  if (useLM35) {
    temperature = voltage * 100.0 + TEMP_OFFSET;
  } else {
    temperature = (voltage - 0.5) * 100.0 + TEMP_OFFSET;
  }

  // HEATER HYSTERESIS
  if (temperature <= HEATER_ON_TEMP) {
    heaterOn = true;
  }
  else if (temperature >= HEATER_OFF_TEMP) {
    heaterOn = false;
  }

  digitalWrite(heaterLED, heaterOn ? HIGH : LOW);

  // FAN HYSTERESIS
  if (temperature >= FAN_ON_TEMP) {
    fanOn = true;
  }
  else if (temperature <= FAN_OFF_TEMP) {
    fanOn = false;
  }

  // AUTOMATIC FAN PWM CONTROL
  if (fanOn) {

    if (temperature >= FAN_100_TEMP) {
      fanSpeed = 255;
    }
    else if (temperature >= FAN_75_TEMP) {
      fanSpeed = 191;
    }
    else {
      fanSpeed = 128;
    }

  } else {

    fanSpeed = 0;
  }

  analogWrite(fanMotor, fanSpeed);

  // Blue LED stays steadily ON whenever the cooling fan is active
  digitalWrite(fanLED, fanOn ? HIGH : LOW);
}

// =====================================
// SOIL MOISTURE READING
// =====================================

void readSoilMoisture() {

  analogRead(soilPin);  // throwaway read to let the ADC settle

  long total = 0;

  // Average 100 soil moisture readings
  for (int i = 0; i < 100; i++) {
    total += analogRead(soilPin);
  }

  soilValue = total / 100;

  // Capacitive sensor: water LOWERS the value.
  // HIGH value = DRY soil, LOW value = WET soil (confirmed by testing).
  soilDry = (soilValue >= dryThreshold);
}

// =====================================
// PUMP CONTROL: water in short bursts, then soak
// Returns true if the pump state changed (so the LCD refreshes).
// =====================================

bool controlPump(unsigned long now) {

  PumpState oldState = pumpState;
  bool oldLockout = pumpLockout;

  switch (pumpState) {

    case PUMP_IDLE:
      if (now < STARTUP_DELAY_MS) {
        // Just powered up / reset: wait before allowing the pump to run
      }
      else if (!soilDry) {
        // Soil is wet: reset the safety counter
        waterCycles = 0;
        pumpLockout = false;
      }
      else if (waterCycles >= MAX_WATER_CYCLES) {
        // Watered many times and soil still reads dry:
        // probe may be out of the soil or reservoir empty. Stop pumping.
        pumpLockout = true;
      }
      else {
        // Soil is dry: start one watering burst
        pumpState = PUMP_WATERING;
        pumpTimer = now;
        waterCycles++;
      }
      break;

    case PUMP_WATERING:
      if (now - pumpTimer >= PUMP_ON_MS) {
        pumpState = PUMP_SOAKING;
        pumpTimer = now;
      }
      break;

    case PUMP_SOAKING:
      if (now - pumpTimer >= SOAK_MS) {
        pumpState = PUMP_IDLE;   // re-check the soil
      }
      break;
  }

  pumpOn = (pumpState == PUMP_WATERING);

  if (pumpState == PUMP_WATERING && oldState != PUMP_WATERING) {
    // About to start the pump: show "P:ON" on the LCD FIRST,
    // then switch the relay (no LCD traffic while the pump runs).
    updateLCD();
    setRelay(true);
  }
  else if (pumpState != PUMP_WATERING && oldState == PUMP_WATERING) {
    // Pump just stopped: switch it off, let the noise die down,
    // then restart the LCD in case the noise garbled it.
    setRelay(false);
    delay(100);
    restartLCD();
    lastLcdReset = now;
  }
  else {
    setRelay(pumpOn);
  }

  // Print a line every time the pump changes state
  if (pumpState != oldState) {
    Serial.print(F(">>> "));
    Serial.print(now / 1000.0, 1);
    Serial.print(F(" s: "));
    if (pumpState == PUMP_WATERING)     Serial.println(F("PUMP ON"));
    else if (pumpState == PUMP_SOAKING) Serial.println(F("PUMP OFF (soaking)"));
    else                                Serial.println(F("soak done, checking soil"));
  }

  return (pumpState != oldState) || (pumpLockout != oldLockout);
}

// =====================================
// LCD DISPLAY
// =====================================

const char* pumpLabel() {
  if (pumpLockout) return "ERR";
  if (pumpState == PUMP_IDLE && millis() < STARTUP_DELAY_MS) return "---";
  if (pumpOn)      return "ON";
  return "OFF";
}

void updateLCD() {

  // FIRST ROW: Temperature and fan
  lcd.setCursor(0, 0);

  lcd.print("T:");

  if (temperature >= 0 && temperature < 10) {
    lcd.print(" ");
  }

  lcd.print(temperature, 1);
  lcd.write(byte(0));
  lcd.print("C F:");

  if (fanSpeed == 255) {
    lcd.print("100% ");
  }
  else if (fanSpeed == 191) {
    lcd.print("75%  ");
  }
  else if (fanSpeed == 128) {
    lcd.print("50%  ");
  }
  else {
    lcd.print("OFF  ");
  }

  // SECOND ROW: Soil value, soil status and pump (exactly 16 characters)
  lcd.setCursor(0, 1);

  char line[17];
  snprintf(line, sizeof(line), "S:%-4d %s P:%-3s",
           soilValue,
           soilDry ? "DRY" : "WET",
           pumpLabel());
  lcd.print(line);
}

// =====================================
// SERIAL MONITOR
// =====================================

void printSerialData() {

  // TMP36 check: at room temperature (25 C) the voltage should be about 0.75 V.
  Serial.print("Temp ADC: ");
  Serial.print(tempRawADC, 0);
  Serial.print(" | Temp V: ");
  Serial.print(tempVoltage, 3);
  Serial.print(" | ");

  Serial.print("Temperature: ");
  Serial.print(temperature, 1);
  Serial.print(" C");

  Serial.print(" | Heater: ");
  Serial.print(heaterOn ? "ON" : "OFF");

  Serial.print(" | Fan PWM: ");
  Serial.print(fanSpeed);

  Serial.print(" | Soil Value: ");
  Serial.print(soilValue);

  Serial.print(" | Soil: ");
  Serial.print(soilDry ? "DRY" : "WET");

  Serial.print(" | Pump: ");
  if (pumpLockout) {
    Serial.print("LOCKOUT (check probe/reservoir)");
  } else if (pumpState == PUMP_WATERING) {
    Serial.print("WATERING");
  } else if (pumpState == PUMP_SOAKING) {
    Serial.print("SOAKING");
  } else {
    Serial.print("IDLE");
  }

  Serial.print(" | Cycles: ");
  Serial.println(waterCycles);
}