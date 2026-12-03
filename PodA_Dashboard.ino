#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_arduino_version.h>
#include <Adafruit_ADS1X15.h>
#include <Preferences.h>

// POD A: Read Sensor A, receive Sensor B through ESP-NOW, and host dashboard.

Adafruit_ADS1115 ads;
WebServer server(80);
Preferences prefs;

const int SDA_PIN = D4;
const int SCL_PIN = D5;
const float STROKE_MM = 50.0;
const int AVERAGE_SAMPLES = 20;

const char* AP_SSID = "RollerAlignmentPOC";
const char* AP_PASSWORD = "rollerdemo";  // At least 8 characters
const uint8_t WIFI_CHANNEL = 1;

const uint32_t PACKET_MAGIC = 0x4B544350; // "KTCP"
const unsigned long POD_B_TIMEOUT_MS = 1500;

struct SensorPacket {
  uint32_t magic;
  uint32_t sequence;
  float voltage;
  float positionMM;
  uint8_t calibrated;
};

SensorPacket podBPacket = {};
unsigned long lastPodBPacketMs = 0;

float aRetracted;
float aExtended;
float zeroOffset = 0.0;

float voltageA = NAN;
float positionA = NAN;

const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Roller Alignment POC</title>
<style>
body{font-family:Arial,sans-serif;background:#f3f4f6;text-align:center;margin:0;padding:24px}
h1{color:#8b1e2d;font-size:25px}.card{background:#fff;max-width:430px;margin:14px auto;padding:19px;border-radius:12px;box-shadow:0 2px 9px #bbb}
.label{color:#555;font-size:17px}.value{font-size:34px;font-weight:bold;margin-top:8px}.difference{color:#8b1e2d;font-size:42px}.status{font-size:14px;color:#555}
</style></head><body>
<h1>Roller Alignment Proof-of-Concept</h1>
<div class="card"><div class="label">Sensor A Position</div><div class="value" id="a">--</div></div>
<div class="card"><div class="label">Sensor B Position</div><div class="value" id="b">--</div><div class="status" id="status">Waiting for Sensor B...</div></div>
<div class="card"><div class="label">Relative Difference / Mismatch</div><div class="value difference" id="d">--</div><div class="status">Zero at the desired aligned reference with the Serial Monitor command <b>z</b>.</div></div>
<script>
function mm(v){return v===null?'--':Number(v).toFixed(2)+' mm';}
setInterval(()=>fetch('/data').then(r=>r.json()).then(x=>{
document.getElementById('a').innerHTML=mm(x.a);document.getElementById('b').innerHTML=mm(x.b);document.getElementById('d').innerHTML=mm(x.d);
document.getElementById('status').innerHTML=x.online?'Sensor B connected':'Waiting for Sensor B...';
}),250);
</script></body></html>
)rawliteral";

float readAverageVoltage() {
  long rawTotal = 0;
  for (int i = 0; i < AVERAGE_SAMPLES; i++) {
    rawTotal += ads.readADC_SingleEnded(0);
    delay(2);
  }
  // GAIN_ONE on ADS1115: 0.125 mV/count.
  return (rawTotal / (float)AVERAGE_SAMPLES) * 0.000125;
}

bool calibrationValid(float lowPoint, float highPoint) {
  return !isnan(lowPoint) && !isnan(highPoint) && abs(highPoint - lowPoint) > 0.10;
}

float positionFromVoltage(float voltage, float lowPoint, float highPoint) {
  if (!calibrationValid(lowPoint, highPoint)) return NAN;
  float position = STROKE_MM * (voltage - lowPoint) / (highPoint - lowPoint);
  return constrain(position, 0.0, STROKE_MM);
}

bool podBOnline() {
  return (millis() - lastPodBPacketMs) < POD_B_TIMEOUT_MS &&
         podBPacket.magic == PACKET_MAGIC;
}

String numberOrNull(float value) {
  return isnan(value) ? "null" : String(value, 3);
}

void handleData() {
  float bPosition = (podBOnline() && podBPacket.calibrated) ? podBPacket.positionMM : NAN;
  float difference = (!isnan(positionA) && !isnan(bPosition)) ?
                     (bPosition - positionA - zeroOffset) : NAN;

  String json = "{\"a\":" + numberOrNull(positionA) +
                ",\"b\":" + numberOrNull(bPosition) +
                ",\"d\":" + numberOrNull(difference) +
                ",\"online\":" + String(podBOnline() ? "true" : "false") + "}";
  server.send(200, "application/json", json);
}

void handlePodBPacket(const uint8_t* incomingData, int len) {
  if (len != sizeof(SensorPacket)) return;
  SensorPacket received;
  memcpy(&received, incomingData, sizeof(received));
  if (received.magic != PACKET_MAGIC) return;
  podBPacket = received;
  lastPodBPacketMs = millis();
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onDataRecv(const esp_now_recv_info_t* info, const uint8_t* incomingData, int len) {
  handlePodBPacket(incomingData, len);
}
#else
void onDataRecv(const uint8_t* mac, const uint8_t* incomingData, int len) {
  handlePodBPacket(incomingData, len);
}
#endif

void printCommands() {
  Serial.println("Commands for Pod A:");
  Serial.println("  a = save Sensor A retracted endpoint");
  Serial.println("  A = save Sensor A extended endpoint");
  Serial.println("  z = zero mismatch at current positions");
  Serial.println("  c = clear Pod A calibration and zero");
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);
  if (!ads.begin(0x48, &Wire)) {
    Serial.println("ADS1115 not found on Pod A.");
    while (true) delay(100);
  }
  ads.setGain(GAIN_ONE);

  prefs.begin("podACal", false);
  aRetracted = prefs.getFloat("retract", NAN);
  aExtended = prefs.getFloat("extend", NAN);
  zeroOffset = prefs.getFloat("zero", 0.0);

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASSWORD, WIFI_CHANNEL);
  Serial.println();
  Serial.print("Pod A MAC address: ");
  Serial.println(WiFi.macAddress());
  Serial.print("Dashboard network: ");
  Serial.println(AP_SSID);
  Serial.print("Dashboard URL: http://");
  Serial.println(WiFi.softAPIP());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed.");
    while (true) delay(100);
  }
  esp_now_register_recv_cb(onDataRecv);

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", PAGE); });
  server.on("/data", HTTP_GET, handleData);
  server.begin();

  printCommands();
}

void loop() {
  server.handleClient();

  voltageA = readAverageVoltage();
  positionA = positionFromVoltage(voltageA, aRetracted, aExtended);

  if (Serial.available()) {
    char command = Serial.read();
    if (command == 'a') {
      aRetracted = voltageA;
      prefs.putFloat("retract", aRetracted);
      Serial.println("Sensor A retracted endpoint saved.");
    } else if (command == 'A') {
      aExtended = voltageA;
      prefs.putFloat("extend", aExtended);
      Serial.println("Sensor A extended endpoint saved.");
    } else if (command == 'z' || command == 'Z') {
      if (!isnan(positionA) && podBOnline() && podBPacket.calibrated) {
        zeroOffset = podBPacket.positionMM - positionA;
        prefs.putFloat("zero", zeroOffset);
        Serial.println("Mismatch zeroed.");
      } else {
        Serial.println("Cannot zero: both sensors must be connected and calibrated.");
      }
    } else if (command == 'c' || command == 'C') {
      prefs.clear();
      aRetracted = NAN;
      aExtended = NAN;
      zeroOffset = 0.0;
      Serial.println("Pod A calibration cleared.");
    }
  }

  delay(100);
}
