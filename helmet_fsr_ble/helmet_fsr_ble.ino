/*
  Helmet FSR Monitor
  ESP32 reads up to 10 FSR 402 force sensors using 10k pull-down resistors
  and sends raw 16-bit ADC readings over BLE (little-endian, 20 bytes).

  The Windows page looks for a device named HelmetFSR.
  The page can change which GPIO pin each sensor uses, or set a sensor to None.

  Wiring for each sensor:
    3.3V --- FSR 402 --- ADC pin --- 10k ohm --- GND

  Default pin map (matches 38-pin ESP32 DevKit):
     1 GPIO 36 (VP)   - front crown      [ADC1]
     2 GPIO 39 (VN)   - left crown       [ADC1]
     3 GPIO 34        - right crown      [ADC1]
     4 GPIO 35        - left side        [ADC1]
     5 GPIO 32        - crown center     [ADC1]
     6 GPIO 33        - right side       [ADC1]
     7 GPIO 25        - midline          [ADC2]
     8 GPIO 26        - lower midline    [ADC2]
     9 GPIO 27        - rear left        [ADC2]
    10 GPIO 14        - rear right       [ADC2]

  Onboard LED (GPIO 2):
    three quick flashes at boot
    slow blink while waiting
    solid on when the page is connected
*/

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

static const char *DEVICE_NAME   = "HelmetFSR";
static const char *SERVICE_UUID  = "8f1a0001-7c2e-4b9a-9d3f-1e6a0c4b8d21";
static const char *READINGS_UUID = "8f1a0002-7c2e-4b9a-9d3f-1e6a0c4b8d21";
static const char *CONFIG_UUID   = "8f1a0003-7c2e-4b9a-9d3f-1e6a0c4b8d21";

static const int LED_PIN = 2;
static const int SENSOR_COUNT = 10;
static const uint8_t NONE_PIN = 255;
static const int DEFAULT_PINS[SENSOR_COUNT] = {
  36, 39, 34, 35, 32, 33, 25, 26, 27, 14
};
static const int ALLOWED_PINS[] = {
  4, 13, 14, 15, 25, 26, 27, 32, 33, 34, 35, 36, 39
};
static const int ALLOWED_COUNT = sizeof(ALLOWED_PINS) / sizeof(ALLOWED_PINS[0]);

static const float PULLDOWN_OHMS = 10000.0f;
static const float SUPPLY_MV     = 3300.0f;
static const uint16_t ADC_DEADZONE = 45;
static const int SAMPLES_PER_READ = 12;
static const unsigned long NOTIFY_INTERVAL_MS = 50;

int sensorPins[SENSOR_COUNT];
uint16_t baselineRaw[SENSOR_COUNT] = {0};
bool pinMapDirty = false;

BLEServer *bleServer = nullptr;
BLECharacteristic *readingsCharacteristic = nullptr;
BLECharacteristic *configCharacteristic = nullptr;
volatile bool deviceConnected = false;
bool wasConnected = false;
unsigned long lastNotifyMs = 0;
unsigned long lastBlinkMs = 0;
bool blinkOn = false;

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *server) {
    deviceConnected = true;
  }

  void onDisconnect(BLEServer *server) {
    deviceConnected = false;
  }
};

bool isAllowedPin(int pin) {
  for (int i = 0; i < ALLOWED_COUNT; i++) {
    if (ALLOWED_PINS[i] == pin) {
      return true;
    }
  }
  return false;
}

void applyPinMap(const uint8_t *data, size_t length) {
  if (data == nullptr || length < SENSOR_COUNT) {
    return;
  }

  bool changed = false;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    int nextPin = sensorPins[i];
    uint8_t pin = data[i];
    if (pin == NONE_PIN) {
      nextPin = -1;
    } else if (isAllowedPin(pin)) {
      nextPin = pin;
    }
    if (nextPin != sensorPins[i]) {
      sensorPins[i] = nextPin;
      changed = true;
    }
  }

  if (changed) {
    pinMapDirty = true;
  }
}

class ConfigCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) {
    auto value = characteristic->getValue();
    if (value.length() < SENSOR_COUNT) {
      return;
    }
    uint8_t data[SENSOR_COUNT];
    for (int i = 0; i < SENSOR_COUNT; i++) {
      data[i] = (uint8_t)value[i];
    }
    applyPinMap(data, SENSOR_COUNT);
  }
};

void flashBootLed() {
  pinMode(LED_PIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(120);
    digitalWrite(LED_PIN, LOW);
    delay(120);
  }
}

void updateLed() {
  if (deviceConnected) {
    digitalWrite(LED_PIN, HIGH);
    return;
  }

  unsigned long now = millis();
  if (now - lastBlinkMs >= 500) {
    lastBlinkMs = now;
    blinkOn = !blinkOn;
    digitalWrite(LED_PIN, blinkOn ? HIGH : LOW);
  }
}

uint16_t readRawAveraged(int pin, int samples) {
  if (pin < 0) {
    return 0;
  }

  uint32_t sum = 0;
  for (int i = 0; i < samples; i++) {
    int v = analogRead(pin);
    if (v < 0) v = 0;
    if (v > 4095) v = 4095;
    sum += (uint32_t)v;
  }
  return (uint16_t)(sum / (uint32_t)samples);
}

void calibrateBaselines() {
  Serial.println("Calibrating resting baselines (keep sensors unloaded)...");
  const int rounds = 16;
  uint32_t totals[SENSOR_COUNT] = {0};

  for (int r = 0; r < rounds; r++) {
    for (int i = 0; i < SENSOR_COUNT; i++) {
      totals[i] += readRawAveraged(sensorPins[i], 4);
    }
    delay(15);
  }

  for (int i = 0; i < SENSOR_COUNT; i++) {
    baselineRaw[i] = (sensorPins[i] < 0) ? 0 : (uint16_t)(totals[i] / rounds);
  }
}

uint16_t readFilteredSensor(int index) {
  int pin = sensorPins[index];
  if (pin < 0) {
    return 0;
  }

  uint16_t raw = readRawAveraged(pin, SAMPLES_PER_READ);
  uint16_t threshold = baselineRaw[index] + ADC_DEADZONE;
  if (raw <= threshold) {
    return 0;
  }
  return (uint16_t)(raw - baselineRaw[index]);
}

float estimateFsrOhms(int pin) {
  if (pin < 0) {
    return -1.0f;
  }
  uint32_t mv = analogReadMilliVolts(pin);
  if (mv <= 20 || mv >= (uint32_t)(SUPPLY_MV - 20)) {
    return -1.0f;
  }
  float vOut = (float)mv;
  return PULLDOWN_OHMS * ((SUPPLY_MV - vOut) / vOut);
}

void setupSensors() {
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  for (int i = 0; i < SENSOR_COUNT; i++) {
    sensorPins[i] = DEFAULT_PINS[i];
  }
  for (int i = 0; i < ALLOWED_COUNT; i++) {
    pinMode(ALLOWED_PINS[i], INPUT);
    analogSetPinAttenuation(ALLOWED_PINS[i], ADC_11db);
  }
  calibrateBaselines();
}

void setupBle() {
  BLEDevice::init(DEVICE_NAME);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());

  BLEService *service = bleServer->createService(SERVICE_UUID);
  readingsCharacteristic = service->createCharacteristic(
    READINGS_UUID,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  readingsCharacteristic->addDescriptor(new BLE2902());

  configCharacteristic = service->createCharacteristic(
    CONFIG_UUID,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  configCharacteristic->setCallbacks(new ConfigCallbacks());

  uint8_t zeros[SENSOR_COUNT * 2] = {0};
  readingsCharacteristic->setValue(zeros, sizeof(zeros));

  uint8_t defaultMap[SENSOR_COUNT];
  for (int i = 0; i < SENSOR_COUNT; i++) {
    defaultMap[i] = (uint8_t)DEFAULT_PINS[i];
  }
  configCharacteristic->setValue(defaultMap, sizeof(defaultMap));

  service->start();

  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->setScanResponse(true);
  advertising->setMinPreferred(0x06);
  BLEDevice::startAdvertising();
}

void sendReadings() {
  uint16_t readings[SENSOR_COUNT];
  uint8_t packet[SENSOR_COUNT * 2];

  for (int i = 0; i < SENSOR_COUNT; i++) {
    readings[i] = readFilteredSensor(i);
    packet[i * 2]     = (uint8_t)(readings[i] & 0xFF);
    packet[i * 2 + 1] = (uint8_t)((readings[i] >> 8) & 0xFF);
  }

  readingsCharacteristic->setValue(packet, sizeof(packet));
  if (deviceConnected) {
    readingsCharacteristic->notify();
  }
}

void setup() {
  Serial.begin(115200);
  flashBootLed();
  setupSensors();
  setupBle();
  Serial.println("HelmetFSR advertising");
}

void loop() {
  updateLed();

  if (pinMapDirty) {
    pinMapDirty = false;
    calibrateBaselines();
  }

  if (!deviceConnected && wasConnected) {
    delay(300);
    BLEDevice::startAdvertising();
    Serial.println("Waiting for Helmet FSR Monitor page");
  }
  wasConnected = deviceConnected;

  unsigned long now = millis();
  unsigned long interval = deviceConnected ? NOTIFY_INTERVAL_MS : 200;
  if (now - lastNotifyMs >= interval) {
    lastNotifyMs = now;
    sendReadings();
  }

  yield();
}
