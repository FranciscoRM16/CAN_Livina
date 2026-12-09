#include <esp_now.h>
#include <WiFi.h>
#include "FS.h"
#include "SD.h"
#include "SPI.h"

typedef struct struct_message {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
} struct_message;

struct_message incomingReadings;

void appendFile(fs::FS &fs, const char * path, String message) {
  File file = fs.open(path, FILE_APPEND);
  if(!file) return;
  file.println(message);
  file.close();
}

void OnDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len) {
  memcpy(&incomingReadings, incomingData, sizeof(incomingReadings));
  
  // Format as CSV: ID, Length, DataBytes...
  String dataString = String(incomingReadings.id, HEX) + "," + String(incomingReadings.len);
  for(int i=0; i<incomingReadings.len; i++) {
    dataString += "," + String(incomingReadings.data[i], HEX);
  }

  Serial.println(dataString); // Debug
  appendFile(SD, "/can_log.csv", dataString);
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  if (!SD.begin()) {
    Serial.println("SD Card Mount Failed");
    return;
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));
}

void loop() {
  // Everything happens in the callback
}