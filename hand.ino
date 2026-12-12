#include <Wire.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <math.h>

// ================= WIFI & TCP SETTINGS =================
const char* WIFI_SSID = "YOUR_HOTSPOT_NAME";
const char* WIFI_PASS = "YOUR_HOTSPOT_PASSWORD";

const char* CENTRAL_MDNS_NAME = "robotarm"; 
const uint16_t TCP_PORT = 8080;

WiFiClient tcpClient;
unsigned long lastReconnectAttempt = 0;

// ================= PIN CONFIGURATION =================
#define MPU_ADDR 0x68
#define SDA_PIN 21
#define SCL_PIN 22

// ================= MPU6050 VARIABLES =================
int16_t AcX, AcY, AcZ;

float pitch = 0;
float roll = 0;

float pitchOffset = 0;
float rollOffset = 0;

float filteredPitch = 0;
float filteredRoll = 0;

// ================= FILTER SETTINGS =================
const float alpha = 0.90;

uint32_t packetCounter = 0;

// ================= READ MPU6050 =================
bool readMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14)
    return false;

  AcX = (Wire.read() << 8) | Wire.read();
  AcY = (Wire.read() << 8) | Wire.read();
  AcZ = (Wire.read() << 8) | Wire.read();

  // Skip temperature
  Wire.read();
  Wire.read();

  // Skip gyroscope
  for (int i = 0; i < 6; i++) {
    Wire.read();
  }

  float ax = AcX / 16384.0;
  float ay = AcY / 16384.0;
  float az = AcZ / 16384.0;

  // MPU6050 mounted with components facing DOWN
  pitch = atan2(
    -ax,
    sqrt(ay * ay + az * az)
  ) * 180.0 / PI;

  roll = atan2(
    -ay,
    -az
  ) * 180.0 / PI;

  return true;
}

// ================= CONNECT TO CENTRAL VIA TCP =================
bool connectToCentral() {
  Serial.println("Searching for robotarm.local...");

  IPAddress serverIP = MDNS.queryHost(CENTRAL_MDNS_NAME, 2000);

  if (serverIP == IPAddress(0, 0, 0, 0)) {
    Serial.println("Central not found yet!");
    return false;
  }

  Serial.print("Central found at IP: ");
  Serial.println(serverIP);

  if (tcpClient.connect(serverIP, TCP_PORT)) {
    tcpClient.setNoDelay(true);
    Serial.println("TCP CONNECTED TO CENTRAL!");
    return true;
  }

  Serial.println("TCP CONNECTION FAILED!");
  return false;
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);

  Wire.begin(SDA_PIN, SCL_PIN);
  delay(1000);

  // Wake up MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);

  if (Wire.endTransmission() != 0) {
    Serial.println("ERROR: MPU6050 NOT FOUND!");
    while (1) {
      delay(1000);
    }
  }

  Serial.println("MPU6050 CONNECTED!");

  // ================= CALIBRATION =================
  Serial.println("Keep controller STILL...");
  delay(2000);

  float sumPitch = 0;
  float sumRoll = 0;
  int validSamples = 0;

  for (int i = 0; i < 300; i++) {
    if (readMPU()) {
      sumPitch += pitch;
      sumRoll += roll;
      validSamples++;
    }
    delay(10);
  }

  if (validSamples < 250) {
    Serial.println("CALIBRATION FAILED!");
    while (1) {
      delay(1000);
    }
  }

  pitchOffset = sumPitch / validSamples;
  rollOffset = sumRoll / validSamples;

  filteredPitch = 0;
  filteredRoll = 0;

  Serial.println("CALIBRATION DONE!");

  // ================= WIFI & mDNS INITIALIZATION =================
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nWiFi CONNECTED!");
  Serial.print("HAND ESP32 IP: ");
  Serial.println(WiFi.localIP());

  if (!MDNS.begin("handcontroller")) {
    Serial.println("mDNS INIT FAILED!");
  } else {
    Serial.println("mDNS INITIALIZED!");
  }

  connectToCentral();

  Serial.println("HAND CONTROLLER READY!");
  Serial.println("--------------------------------");
}

// ================= MAIN LOOP =================
void loop() {
  // Check WiFi connection
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi LOST! Reconnecting...");
    tcpClient.stop();
    WiFi.reconnect();
    delay(1000);
    return;
  }

  // Check TCP connection & reconnect if needed
  if (!tcpClient.connected()) {
    unsigned long now = millis();
    if (now - lastReconnectAttempt >= 1500) {
      lastReconnectAttempt = now;
      tcpClient.stop();
      connectToCentral();
    }
    delay(50);
    return;
  }

  if (!readMPU()) {
    Serial.println("MPU6050 READ ERROR!");
    delay(50);
    return;
  }

  // Remove calibration offsets
  float newPitch = pitch - pitchOffset;
  float newRoll = roll - rollOffset;

  // Low-pass filtering
  filteredPitch = alpha * filteredPitch + (1.0 - alpha) * newPitch;
  filteredRoll  = alpha * filteredRoll  + (1.0 - alpha) * newRoll;

  // Format and send via TCP: "pitch,roll\n"
  char packet[32];
  snprintf(packet, sizeof(packet), "%.2f,%.2f\n", filteredPitch, filteredRoll);

  size_t sent = tcpClient.print(packet);
  packetCounter++;

  // Print transmitted data
  Serial.print("Pitch: ");
  Serial.print(filteredPitch, 2);
  Serial.print(" | Roll: ");
  Serial.print(filteredRoll, 2);
  Serial.print(" | Packet: ");
  Serial.print(packetCounter);
  Serial.print(" | TCP: ");

  if (sent > 0) {
    Serial.println("SENT");
  } else {
    Serial.println("FAILED");
    tcpClient.stop();
  }

  delay(50);
}