#include <Arduino.h>
#include "driver/twai.h" // Biblioteca nativa do ESP32 para CAN
#include <esp_now.h>
#include <WiFi.h>

// --- CONFIGURAÇÃO DOS PINOS (AJUSTE CONFORME SUA LIGAÇÃO) ---
// NÃO USE pinos 0, 1, 3 (Serial/Boot) nem 6-11 (Flash interna)
#define RX_PIN GPIO_NUM_4  // Ligue no CRX do Módulo
#define TX_PIN GPIO_NUM_5  // Ligue no CTX do Módulo

// REPLACE WITH YOUR RECEIVER'S MAC ADDRESS
uint8_t broadcastAddress[] = {0x34,0x85,0x18,0x8F,0xA9,0xFC};

// Structure matches the CAN message for easy transmission
typedef struct struct_message {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
    unsigned long timestamp;
} struct_message;

struct_message canData;
struct_message vazio;


esp_now_peer_info_t peerInfo;

unsigned long int millisCAN = 0;

void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  // Optional: Debug if delivery failed
}

void setup() {
  delay(100);
  Serial.begin(115200);
  delay(10);
  //while (!Serial);
  Serial.println("Iniciando CAN Sniffer (Modo Passivo)...");
  delay(100);

  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  esp_now_register_send_cb(OnDataSent);
  
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;  
  peerInfo.encrypt = false;
  
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add peer");
    return;
  }

  // 1. Configuração Geral: AQUI ativamos o modo LISTEN_ONLY
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
    TX_PIN, 
    RX_PIN, 
    TWAI_MODE_LISTEN_ONLY  // <--- O SEGREDO: Hardware mudo (Sem ACKs, Sem TX)
  );

  // 2. Configuração de Timing: Nissan geralmente usa 500kbps
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();

  // 3. Configuração de Filtro: Aceita tudo (Promiscuous Mode)
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  // Instala o driver
  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
    Serial.println("Driver instalado com sucesso.");
  } else {
    Serial.println("ERRO: Falha ao instalar driver CAN.");
    return;
  }

  // Inicia o driver
  if (twai_start() == ESP_OK) {
    Serial.println("Driver iniciado. Escutando barramento...");
  } else {
    Serial.println("ERRO: Falha ao iniciar driver CAN.");
    return;
  }
}

void loop() {

  twai_message_t message;
  if (twai_receive(&message, pdMS_TO_TICKS(1)) == ESP_OK) {
    // Pack the data
    millisCAN = millis();
    canData.id = message.identifier;
    canData.len = message.data_length_code;
    canData.timestamp = millis();
    memcpy(canData.data, message.data, message.data_length_code);

    // Send via ESP-NOW
    esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *) &canData, sizeof(canData));
    Serial.println(canData.id);
  }

  if(millis() - millisCAN > 2000){
    millisCAN = millis();
    vazio.id = 0xffff;
    esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *) &vazio, sizeof(vazio));

  }
  
  // // Serial.println("teste");
  // // delay(100);
  // twai_message_t message;

  // // Tenta receber uma mensagem da fila (timeout de 1ms para não travar o loop)
  // if (twai_receive(&message, pdMS_TO_TICKS(1)) == ESP_OK) {
    
  //   // Imprime o ID da mensagem (Quem enviou?)
  //   Serial.print("ID: 0x");
  //   Serial.print(message.identifier, HEX);
    
  //   // Imprime o tamanho dos dados (DLC)
  //   Serial.print(" | Len: ");
  //   Serial.print(message.data_length_code);
  //   Serial.print(" | Data: ");

  //   // Imprime os bytes de dados (O conteúdo real)
  //   for (int i = 0; i < message.data_length_code; i++) {
  //     if (message.data[i] < 0x10) Serial.print("0"); // formatação bonita
  //     Serial.print(message.data[i], HEX);
  //     Serial.print(" ");
  //   }
  //   Serial.println();
  // }
  
  // Como é modo LISTEN_ONLY, não enviamos nada. Apenas lemos.
}





// #include <Arduino.h>
// #include "OBD2_CanBus.h"  // Include the library for OBD2 CanBus communication

// OBD2_CanBus CanBus(0, 1);  // RX, TX

// void setup() {
//   Serial.begin(115200);  // Start the default serial (for logging/debugging)
//   Serial.println("OBD2 CanBus Get Vehicle Info Example");

//   CanBus.setDebug(Serial);          // Optional: outputs debug messages to the selected serial port
//   CanBus.setProtocol("Automatic");  // Optional: communication protocol (default: Automatic; supported: 11b250. 11b500, 29b250, 29b500)
//   CanBus.setReadTimeout(200);       // Optional: maximum time (ms) to wait for a response after sending a request

//   Serial.println("OBD2 Starting.");
// }

// void loop() {
//   // Attempt to initialize OBD2 communication
//   if (CanBus.initOBD2()) {
//     String VIN = CanBus.getVehicleInfo(0x02);
//     Serial.print("VIN: "), Serial.println(VIN);

//     String CalibrationID = CanBus.getVehicleInfo(0x04);
//     Serial.print("CalibrationID: "), Serial.println(CalibrationID);

//     String CalibrationID_Num = CanBus.getVehicleInfo(0x06);
//     Serial.print("CalibrationID_Num: "), Serial.println(CalibrationID_Num);

//     Serial.println();
//     delay(1000);
//   }
// }