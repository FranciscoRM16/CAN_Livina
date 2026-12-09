#include <esp_now.h>
#include <WiFi.h>
#include "FS.h"
#include "SD.h"
#include "SPI.h"

typedef struct struct_message {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
    unsigned long timestamp; // Added timestamp to the struct
} struct_message;

// Create a queue handle that can hold 20 CAN messages
QueueHandle_t canQueue;

void appendFile(fs::FS &fs, const char * path, String message) {
  File file = fs.open(path, FILE_APPEND);
  if(!file) return;
  file.println(message);
  file.close();
}

// CALLBACK: Fast and minimal
void OnDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len) {
  struct_message packet;
  memcpy(&packet, incomingData, sizeof(packet));
  packet.timestamp = millis(); // Mark the time it arrived
  
  // Push to queue. "0" means don't wait if the queue is full.
  xQueueSend(canQueue, &packet, 0);
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  // Initialize Queue
  canQueue = xQueueCreate(20, sizeof(struct_message));

  if (!SD.begin()) {
    Serial.println("SD Card Mount Failed");
    while(1); // Don't proceed without SD
  }

  // Create Header
  if (!SD.exists("/can_log.csv")) {
    appendFile(SD, "/can_log.csv", "Timestamp,ID,Len,Data");
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));
}

void loop() {
  struct_message loggingPacket;

  // Check if there is data in the queue
  if (xQueueReceive(canQueue, &loggingPacket, portMAX_DELAY)) {
    
    // Format the CSV string
    String dataString = String(loggingPacket.timestamp) + "," + 
                        String(loggingPacket.id, HEX) + "," + 
                        String(loggingPacket.len);
    
    for(int i=0; i < loggingPacket.len; i++) {
      dataString += ",";
      if (loggingPacket.data[i] < 0x10) dataString += "0";
      dataString += String(loggingPacket.data[i], HEX);
    }

    // Write to SD (This can now take as long as it needs)
    appendFile(SD, "/can_log.csv", dataString);
    Serial.println("Logged: " + dataString);
  }
}