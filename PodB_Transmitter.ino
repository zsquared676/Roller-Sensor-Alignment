#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <Adafruit_ADS1X15.h>
#include <Preferences.h>

// POD B: Read Sensor B and transmit its position wirelessly to Pod A.

Adafruit_ADS1115 ads;
Preferences prefs;

const int SDA_PIN = D4;
const int SCL_PIN = D5;
const float STROKE_MM = 50.0;
const int AVERAGE_SAMPLES = 20;
const uint8_t WIFI_CHANNEL = 1;
const uint32_t PACKET_MAGIC = 0x4B544350; // "KTCP"
const unsigned long SEND_INTERVAL_MS = 150;

// Replace these six values with Pod A's MAC address from its Serial Monitor.
uint8_t podAMacAddress[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

struct SensorPacket {
  uint32_t magic;
  uint32_t sequence;
  float voltage;
  float positionMM;
  uint8_t calibrated;
};

float bRetracted;
float bExtended;
uint32_t sequenceNumber = 0;
unsigned long lastSendMs = 0;

float readAverageVoltage() {
  long rawTotal = 0;
  for (int i = 0; i < AVERAGE_SAMPLES; i++) {
    rawTotal += ads.readADC_SingleEnded(0);
    delay(2);
  }
  return (rawTotal / (float)AVERAGE_SAMPLES) * 0.000125;
}

bool calibrationValid(float lowPoint, float highPoint) {
  return !isnan(lowPoint) && !isnan(highPoint) && abs(highPoint - lowPoint) > 0.10;
}

float positionFromVoltage(float voltage) {
  if (!calibrationValid(bRetracted, bExtended)) return NAN;
  float position = STROKE_MM * (voltage - bRetracted) / (bExtended - bRetracted);
  return constrain(position, 0.0, STROKE_MM);
}

bool podAMacIsSet() {
  for (int i = 0; i < 6; i++) {
    if (podAMacAddress[i] != 0x00) return true;
  }
  return false;
}

void printCommands() {
  Serial.println("Commands for Pod B:");
  Serial.println("  b = save Sensor B retracted endpoint");
  Serial.println("  B = save Sensor B extended endpoint");
  Serial.println("  c = clear Pod B calibration");
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);
  if (!ads.begin(0x48, &Wire)) {
    Serial.println("ADS1115 not found on Pod B.");
    while (true) delay(100);
  }
  ads.setGain(GAIN_ONE);

  prefs.begin("podBCal", false);
  bRetracted = prefs.getFloat("retract", NAN);
  bExtended = prefs.getFloat("extend", NAN);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  Serial.println();
  Serial.print("Pod B MAC address: ");
  Serial.println(WiFi.macAddress());

  if (!podAMacIsSet()) {
    Serial.println("Set podAMacAddress to Pod A's displayed MAC address, then upload again.");
    while (true) delay(100);
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed.");
    while (true) delay(100);
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, podAMacAddress, 6);
  peerInfo.channel = WIFI_CHANNEL;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Could not add Pod A as an ESP-NOW peer.");
    while (true) delay(100);
  }

  printCommands();
}

void loop() {
  float voltageB = readAverageVoltage();
  float positionB = positionFromVoltage(voltageB);

  if (Serial.available()) {
    char command = Serial.read();
    if (command == 'b') {
      bRetracted = voltageB;
      prefs.putFloat("retract", bRetracted);
      Serial.println("Sensor B retracted endpoint saved.");
    } else if (command == 'B') {
      bExtended = voltageB;
      prefs.putFloat("extend", bExtended);
      Serial.println("Sensor B extended endpoint saved.");
    } else if (command == 'c' || command == 'C') {
      prefs.clear();
      bRetracted = NAN;
      bExtended = NAN;
      Serial.println("Pod B calibration cleared.");
    }
  }

  if (millis() - lastSendMs >= SEND_INTERVAL_MS) {
    SensorPacket packet;
    packet.magic = PACKET_MAGIC;
    packet.sequence = sequenceNumber++;
    packet.voltage = voltageB;
    packet.positionMM = positionB;
    packet.calibrated = calibrationValid(bRetracted, bExtended) ? 1 : 0;

    esp_now_send(podAMacAddress, (uint8_t*)&packet, sizeof(packet));
    lastSendMs = millis();
  }
}
