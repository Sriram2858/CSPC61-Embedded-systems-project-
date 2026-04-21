#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <TinyGPS++.h>
#include <HardwareSerial.h>
#include <SPIFFS.h>

Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(12345);
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);

float alpha = 0.7;
float prevFiltered = 0;
float prev2Filtered = 0;
float filtered = 0;

unsigned long lastEventTime = 0;
int cooldown = 1500;

void readFile() {
  File file = SPIFFS.open("/data.csv");

  if (!file) {
    Serial.println("Failed to open file");
    return;
  }

  Serial.println("\n--- FILE CONTENT ---");

  while (file.available()) {
    Serial.write(file.read());
  }

  Serial.println("\n--------------------");

  file.close();
}

void clearFile() {
  SPIFFS.remove("/data.csv");
  File file = SPIFFS.open("/data.csv", FILE_WRITE);
  file.close();
  Serial.println("File cleared ✔");
}

void save_event(const char* type, double lat, double lon) {

  File file = SPIFFS.open("/data.csv", FILE_APPEND);

  if (!file) {
    Serial.println("File open failed");
    return;
  }

  file.printf("%s,%.6f,%.6f\n", type, lat, lon);
  file.close();

  Serial.println("Saved to file ✔");
}

void setup() {
  Serial.begin(115200);

  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS Mount Failed");
    while (1);
  }
  Serial.println("SPIFFS Ready");

  File file = SPIFFS.open("/data.csv", FILE_APPEND);
  if (!file) {
    Serial.println("File creation failed");
  } else {
    Serial.println("File ready");
    file.close();
  }

  if (!accel.begin()) {
    Serial.println("ADXL345 not detected!");
    while (1);
  }

  accel.setRange(ADXL345_RANGE_16_G);
  Serial.println("ADXL345 Ready");

  gpsSerial.begin(9600, SERIAL_8N1, 16, 17);
  Serial.println("GPS Ready");

  Serial.println("\nCommands:");
  Serial.println("r → Read file");
  Serial.println("c → Clear file\n");

  Serial.println("SYSTEM READY 🚀");
}

void loop() {

  if (Serial.available()) {
    char cmd = Serial.read();

    if (cmd == 'r') {
      readFile();
    }
    else if (cmd == 'c') {
      clearFile();
    }
  }

  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }

  sensors_event_t event;
  accel.getEvent(&event);

  float magnitude = sqrt(
    event.acceleration.x * event.acceleration.x +
    event.acceleration.y * event.acceleration.y +
    event.acceleration.z * event.acceleration.z
  );

  filtered = alpha * magnitude + (1 - alpha) * prevFiltered;

  float diff1 = filtered - prevFiltered;
  float diff2 = prevFiltered - prev2Filtered;

  unsigned long now = millis();

  if (diff2 < -1.5 && diff1 > 2.5 && (now - lastEventTime > cooldown)) {

    Serial.println("\n=== POTHOLE DETECTED ===");

    if (gps.location.isValid()) {
      double lat = gps.location.lat();
      double lon = gps.location.lng();

      Serial.print("Lat: "); Serial.println(lat, 6);
      Serial.print("Lon: "); Serial.println(lon, 6);

      save_event("POTHOLE", lat, lon);
    } else {
      Serial.println("GPS NOT VALID");
    }

    Serial.println("========================");

    lastEventTime = now;
  }

  else if (diff2 > 0.5 && diff1 < -0.5 &&
           abs(filtered - prevFiltered) < 2.0 &&
           (now - lastEventTime > cooldown)) {

    Serial.println("\n=== SPEED BREAKER ===");

    if (gps.location.isValid()) {
      double lat = gps.location.lat();
      double lon = gps.location.lng();

      Serial.print("Lat: "); Serial.println(lat, 6);
      Serial.print("Lon: "); Serial.println(lon, 6);

      save_event("SPEED_BREAKER", lat, lon);
    } else {
      Serial.println("GPS NOT VALID");
    }

    Serial.println("=====================");

    lastEventTime = now;
  }

  prev2Filtered = prevFiltered;
  prevFiltered = filtered;

  delay(100);
}