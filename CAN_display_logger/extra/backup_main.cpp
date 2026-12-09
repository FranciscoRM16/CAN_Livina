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
#define MAX_FILE_SIZE    (10 * 1024 * 1024)  // Rotaciona ao atingir 10 MB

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
} struct_message;

struct_message incomingReadings;

// ============================================================
//  FUNÇÕES AUXILIARES
// ============================================================

void appendFile(fs::FS &fs, const char * path, String message) {
  File file = fs.open(path, FILE_APPEND);
  if(!file) return;
  file.println(message);
  file.close();
}

void OnDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len) {
  memcpy(&incomingReadings, incomingData, sizeof(incomingReadings));
  
  // Get current timestamp in milliseconds
  unsigned long timestamp = millis();

  // Format as CSV: Timestamp, ID, Length, DataBytes...
  // We use String(timestamp) to start the line
  String dataString = String(timestamp) + "," + String(incomingReadings.id, HEX) + "," + String(incomingReadings.len);
  
  for(int i=0; i<incomingReadings.len; i++) {
    dataString += ",";
    if (incomingReadings.data[i] < 0x10) dataString += "0"; // Keep the 2-digit hex format
    dataString += String(incomingReadings.data[i], HEX);
  }

  // Serial.println(dataString); // Debug: Format will be "15204,1F0,8,01,02,03..."
  appendFile(SD, "/can_log.csv", dataString);
}
// void OnDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len) {
//   memcpy(&incomingReadings, incomingData, sizeof(incomingReadings));
  
//   // Format as CSV: ID, Length, DataBytes...
//   String dataString = String(incomingReadings.id, HEX) + "," + String(incomingReadings.len);
//   for(int i=0; i<incomingReadings.len; i++) {
//     dataString += "," + String(incomingReadings.data[i], HEX);
//   }

//   Serial.println(dataString); // Debug
//   appendFile(SD, "/can_log.csv", dataString);
// }
// -----------------------------------------------------------
//  Inicialização do SD
// -----------------------------------------------------------
bool inicializarSD() {
  Serial.println("[SD] Inicializando...");

  // SPI personalizado conforme diagrama
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);

  if (!SD.begin(SD_CS_PIN)) {
    Serial.println("[SD] ERRO: Falha ao inicializar! Verifique fiação e formato FAT32.");
    return false;
  }

  uint8_t tipo = SD.cardType();
  Serial.print("[SD] Tipo: ");
  switch (tipo) {
    case CARD_MMC:  Serial.println("MMC");  break;
    case CARD_SD:   Serial.println("SDSC"); break;
    case CARD_SDHC: Serial.println("SDHC"); break;
    default:        Serial.println("Desconhecido"); break;
  }
  Serial.printf("[SD] Tamanho: %llu MB | Livre: %llu MB\n",
                SD.cardSize() / (1024 * 1024),
                (SD.totalBytes() - SD.usedBytes()) / (1024 * 1024));

  // Rotação: se o arquivo anterior já está grande, arquiva-o
  if (SD.exists(LOG_FILE)) {
    File f = SD.open(LOG_FILE, FILE_READ);
    if (f && f.size() >= MAX_FILE_SIZE) {
      f.close();
      SD.remove("/can_log_old.csv");
      SD.rename(LOG_FILE, "/can_log_old.csv");
      Serial.println("[SD] Arquivo anterior arquivado como can_log_old.csv");
    } else if (f) {
      f.close();
      Serial.println("[SD] Arquivo existente encontrado — dados serão anexados.");
    }
  }

  // Abre o arquivo em modo append (mantém aberto para performance)
  arquivoLog = SD.open(LOG_FILE, FILE_APPEND);
  if (!arquivoLog) {
    Serial.println("[SD] ERRO: Não foi possível abrir o arquivo de log!");
    return false;
  }

  // Escreve cabeçalho apenas se o arquivo está vazio (novo)
  if (arquivoLog.size() == 0) {
    arquivoLog.println("timestamp_ms,can_id_hex,dlc,b0,b1,b2,b3,b4,b5,b6,b7");
    arquivoLog.flush();
    Serial.println("[SD] Cabeçalho CSV criado.");
  }

  Serial.println("[SD] Pronto para gravação.");
  return true;
}

// -----------------------------------------------------------
//  Inicialização do CAN (TWAI)
// -----------------------------------------------------------
// bool inicializarCAN() {
//   Serial.println("[CAN] Inicializando driver TWAI...");

//   twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
//     CAN_TX_PIN,
//     CAN_RX_PIN,
//     TWAI_MODE_LISTEN_ONLY   // Modo passivo: apenas escuta, sem ACKs
//   );
//   twai_timing_config_t  t_config = TWAI_TIMING_CONFIG_500KBITS();
//   twai_filter_config_t  f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

//   if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
//     Serial.println("[CAN] ERRO: Falha ao instalar driver!");
//     return false;
//   }
//   if (twai_start() != ESP_OK) {
//     Serial.println("[CAN] ERRO: Falha ao iniciar driver!");
//     return false;
//   }

//   Serial.println("[CAN] Driver iniciado. Escutando barramento CAN...");
//   return true;
// }

// -----------------------------------------------------------
//  Grava mensagem CAN no SD
//  Formato CSV: timestamp_ms, ID (hex), DLC, b0..b7
// -----------------------------------------------------------
// void gravarMensagemCAN(const twai_message_t& msg) {
//   if (!sdPronto || !arquivoLog) return;

//   // Monta linha CSV
//   // Timestamp
//   arquivoLog.print(millis());
//   arquivoLog.print(",0x");
//   // CAN ID em hexadecimal
//   char idHex[12];
//   snprintf(idHex, sizeof(idHex), "%03lX", msg.identifier);
//   arquivoLog.print(idHex);
//   arquivoLog.print(",");
//   arquivoLog.print(msg.data_length_code);

//   // Bytes de dados (sempre 8 colunas, vazio se DLC < 8)
//   for (int i = 0; i < 8; i++) {
//     arquivoLog.print(",");
//     if (i < msg.data_length_code) {
//       char byteHex[4];
//       snprintf(byteHex, sizeof(byteHex), "%02X", msg.data[i]);
//       arquivoLog.print(byteHex);
//     }
//     // Se não há dado nessa posição, a coluna fica vazia
//   }
//   arquivoLog.println();

//   contadorMensagens++;

//   // Pisca LED a cada 100 mensagens para não impactar performance
//   if (contadorMensagens % 100 == 0) {
//     Serial.printf("[LOG] %lu mensagens gravadas\n", contadorMensagens);
//   }
// }

// -----------------------------------------------------------
//  Imprime mensagem CAN no Serial (para debug)
// -----------------------------------------------------------
// void imprimirMensagemSerial(const twai_message_t& msg) {
//   Serial.printf("[CAN] ID: 0x%03lX | Len: %d | Data: ",
//                 msg.identifier, msg.data_length_code);
//   for (int i = 0; i < msg.data_length_code; i++) {
//     if (msg.data[i] < 0x10) Serial.print("0");
//     Serial.print(msg.data[i], HEX);
//     Serial.print(" ");
//   }
//   Serial.println();
// }

// ============================================================
//  SETUP
// ============================================================
void setup() {
  delay(100);
  Serial.begin(115200);
  delay(10);
  Serial.println("\n=== ESP32-S3 CAN Logger ===");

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


  // Inicializa SD
  sdPronto = inicializarSD();
  if (sdPronto) {
    
  } else {
    
    Serial.println("[AVISO] Continuando sem gravação no SD.");
  }

  // ===============================

  // Inicializa CAN
  // if (!inicializarCAN()) {
  //   Serial.println("[CRÍTICO] CAN falhou. Reiniciando em 5s...");
    
  //   ESP.restart();
  // }

  // Serial.println("\n[SISTEMA] Iniciando captura CAN...\n");
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  // twai_message_t message;

  // // Recebe mensagem CAN (timeout 1ms para não bloquear o loop)
  // if (twai_receive(&message, pdMS_TO_TICKS(1)) == ESP_OK) {
  //   // Ignora frames remotos (RTR) — sem dados úteis
  //   if (!message.rtr) {
  //     imprimirMensagemSerial(message);
  //     gravarMensagemCAN(message);
  //   }
  // }

  // // Flush periódico: garante que os dados chegam ao SD mesmo sem reiniciar
  // unsigned long agora = millis();
  // if (sdPronto && arquivoLog && (agora - ultimoFlush >= FLUSH_INTERVAL_MS)) {
  //   ultimoFlush = agora;
  //   arquivoLog.flush();
  //   // Serial.println("[SD] Flush realizado.");  // descomente para debug
  // }
}