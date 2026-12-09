/** ESP32 display mac adress: 34:85:18:8F:A9:FC
 * ============================================================
 *  ESP32-S3 — CAN Bus Sniffer com Log no Cartão SD
 *  Framework: Arduino
 *  Bibliotecas: driver/twai.h (nativa), SD.h, SPI.h
 * ============================================================
 *
 *  Pinagem CAN (TWAI):
 *  ┌──────────────┬──────────────┐
 *  │  Sinal       │  Pino ESP32  │
 *  ├──────────────┼──────────────┤
 *  │  CAN RX      │  GPIO 4      │
 *  │  CAN TX      │  GPIO 5      │
 *  └──────────────┴──────────────┘
 *
 *  Pinagem SD (SPI personalizado, conforme diagrama):
 *  ┌──────────────┬──────────────┐
 *  │  Sinal SPI   │  Pino ESP32  │
 *  ├──────────────┼──────────────┤
 *  │  CS          │  GPIO 10     │
 *  │  MOSI        │  GPIO 11     │
 *  │  SCK         │  GPIO 12     │
 *  │  MISO        │  GPIO 13     │
 *  └──────────────┴──────────────┘
 *
 *  Formato do CSV gerado:
 *    timestamp_ms, can_id, dlc, b0, b1, b2, b3, b4, b5, b6, b7
 *
 * ============================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
// #include "driver/twai.h"
#include <esp_now.h>
#include <WiFi.h>
#include "FS.h"

// -----------------------------------------------------------
// Pinos CAN (TWAI)
// -----------------------------------------------------------
// #define CAN_RX_PIN  GPIO_NUM_4
// #define CAN_TX_PIN  GPIO_NUM_5

// -----------------------------------------------------------
// Pinos SD (SPI)
// -----------------------------------------------------------
#define SD_CS_PIN   10
#define SD_MOSI_PIN 11
#define SD_SCK_PIN  12
#define SD_MISO_PIN 13

// -----------------------------------------------------------
// Arquivo de log
// -----------------------------------------------------------
#define LOG_FILE         "/can_log.csv"
#define MAX_FILE_SIZE    (100 * 1024 * 1024)  // Rotaciona ao atingir 100 MB

// -----------------------------------------------------------
// Variáveis globais
// -----------------------------------------------------------
bool          sdPronto       = false;
unsigned long contadorMensagens = 0;
File          arquivoLog;          // Arquivo mantido aberto para melhor performance
unsigned long ultimoFlush    = 0;
#define FLUSH_INTERVAL_MS   2000   // Força flush no SD a cada 2s (segurança contra perda de dados)


typedef struct struct_message {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
    unsigned long timestamp; // Added timestamp to the struct
} struct_message;

struct_message incomingReadings;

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
  //packet.timestamp = millis(); // Mark the time it arrived
  
  // Push to queue. "0" means don't wait if the queue is full.
  xQueueSend(canQueue, &packet, 0);
}


void setup() {
  delay(10);
  Serial.begin(115200);
  delay(10);
  Serial.println("\n=== ESP32-S3 CAN Logger ===");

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

  appendFile(SD, "/can_log.csv", "# SESSION_START");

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