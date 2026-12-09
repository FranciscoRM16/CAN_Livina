/* Desnvolvido a partir de imu_2 para teste do display (can logger) sem conexão com a rede CAN*/



#include <Arduino.h>
#include "driver/twai.h" // Biblioteca nativa do ESP32 para CAN
#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// --- CONFIGURAÇÃO DOS PINOS (AJUSTE CONFORME SUA LIGAÇÃO) ---
// NÃO USE pinos 0, 1, 3 (Serial/Boot) nem 6-11 (Flash interna)
#define RX_PIN GPIO_NUM_4  // Ligue no CRX do Módulo
#define TX_PIN GPIO_NUM_5  // Ligue no CTX do Módulo

#define SDA_PIN 8
#define SCL_PIN 9

// #define SDA_PIN 20
// #define SCL_PIN 21

// I2C address: 0x68 (AD0 LOW) or 0x69 (AD0 HIGH)
#define MPU_ADDR 0x68

// Print interval in milliseconds
#define PRINT_INTERVAL_MS 500

Adafruit_MPU6050 mpu;

// Raw sensor values
int16_t rawAx, rawAy, rawAz;
int16_t rawGx, rawGy, rawGz;

int janela_media_acel = 500; //ms
unsigned long int millis_ultima_media_acel = 0;
#define TAMANHO_VETOR_ACEL 1000
int N_media_acel = 0;
float ax[TAMANHO_VETOR_ACEL];
float ay[TAMANHO_VETOR_ACEL];
float ax_mean = 0;
float ay_mean = 0;

// Scale factors
// Accelerometer: ±2g  → 16384 LSB/g
// Gyroscope:     ±250°/s → 131 LSB/(°/s)
const float ACCEL_SCALE = 16384.0f;
const float GYRO_SCALE  = 131.0f;

unsigned long lastPrint = 0;

void printSensorData(sensors_event_t &accel,
                     sensors_event_t &gyro,
                     sensors_event_t &temp) {
  Serial.println("─────────────────────────────────────");
  Serial.printf("Accel  X: %7.3f m/s²  Y: %7.3f m/s²  Z: %7.3f m/s²\n",
                accel.acceleration.x,
                accel.acceleration.y,
                accel.acceleration.z);
  Serial.printf("Gyro   X: %7.3f rad/s  Y: %7.3f rad/s  Z: %7.3f rad/s\n",
                gyro.gyro.x,
                gyro.gyro.y,
                gyro.gyro.z);
  Serial.printf("Temp   : %.2f °C\n", temp.temperature);
}


bool mpu_setup(){
  Serial.println("IMU Setup");
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);  // 400 kHz Fast Mode

  // mpu.begin() handles WHO_AM_I check internally
  if (!mpu.begin(MPU6050_I2CADDR_DEFAULT, &Wire)) {
    Serial.println("[ERROR] MPU-6050 not found. Check wiring and I2C address.");
  }else{
    Serial.println("[OK] MPU-6050 detected and initialized.");
  }
  // ── Accelerometer range ───────────────────────────────────────────────────
  // MPU6050_RANGE_2_G  → ±2g   (most sensitive, good for slow motion)
  // MPU6050_RANGE_4_G  → ±4g
  // MPU6050_RANGE_8_G  → ±8g
  // MPU6050_RANGE_16_G → ±16g  (least sensitive, good for impacts)
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);

  // ── Gyroscope range ───────────────────────────────────────────────────────
  // MPU6050_RANGE_250_DEG  → ±250 °/s  (most sensitive)
  // MPU6050_RANGE_500_DEG  → ±500 °/s
  // MPU6050_RANGE_1000_DEG → ±1000 °/s
  // MPU6050_RANGE_2000_DEG → ±2000 °/s (least sensitive, good for fast spins)
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);

  // ── DLPF bandwidth ────────────────────────────────────────────────────────
  // Digital Low Pass Filter — reduces noise at the cost of response speed.
  // MPU6050_BAND_260_HZ → no filtering  (raw, fastest)
  // MPU6050_BAND_184_HZ
  // MPU6050_BAND_94_HZ
  // MPU6050_BAND_44_HZ
  // MPU6050_BAND_21_HZ
  // MPU6050_BAND_10_HZ
  // MPU6050_BAND_5_HZ  → heavy filtering (smoothest, slowest)
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);

  Serial.println("[OK] Configuration applied. Starting readings...\n");
  return true;
}

void mpu_read(){
  sensors_event_t accel, gyro, temp;
  mpu.getEvent(&accel, &gyro, &temp);

  if (millis() - millis_ultima_media_acel > janela_media_acel) {
  ax_mean = 0;
  ay_mean = 0;
  for (int i = 0; i < N_media_acel; i++) {
    ax_mean += ax[i];
    ay_mean += ay[i];
  }
  if (N_media_acel > 0) {  // guard against div/0
    ax_mean /= N_media_acel;
    ay_mean /= N_media_acel;
  }
  N_media_acel = 0;
  millis_ultima_media_acel = millis();  // ← reset the window timer
  }
  // if(millis() - millis_ultima_media_acel > janela_media_acel){
  //   for(int i = 0; i < N_media_acel; i++){
  //     ax_mean += ax[i];
  //     ay_mean += ay[i];
  //   }
  //   ax_mean = ax_mean/N_media_acel;
  //   ay_mean = ay_mean/N_media_acel;

  //   N_media_acel = 0;
  // }else if(N_media_acel < TAMANHO_VETOR_ACEL -1){
  //   ax[N_media_acel] = accel.acceleration.x;
  //   ay[N_media_acel] = accel.acceleration.y;
  //   N_media_acel++;
  // }
  // unsigned long now = millis();
  // if (now - lastPrint >= PRINT_INTERVAL_MS) {
  //   lastPrint = now;
  //   printSensorData(accel, gyro, temp);
  // }

}

// REPLACE WITH YOUR RECEIVER'S MAC ADDRESS
uint8_t broadcastAddress[] = {0x34,0x85,0x18,0x8F,0xA9,0xFC};

// Structure matches the CAN message for easy transmission
// typedef struct struct_message {
//     uint32_t id;
//     uint8_t len;
//     uint8_t data[8];
//     unsigned long timestamp;
// } struct_message;

typedef struct struct_message {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
    unsigned long timestamp;
    float ax_media;
    float ay_media;
} struct_message;

struct_message canData;
struct_message vazio;


esp_now_peer_info_t peerInfo;

unsigned long int millisCAN = 0;

void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  // Optional: Debug if delivery failed
}

// void scanI2C() {
//   Serial.println("Scanning I2C bus...");
//   uint8_t found = 0;

//   for (uint8_t addr = 0x01; addr < 0x7F; addr++) {
//     Wire.beginTransmission(addr);
//     Serial.println(addr);
//     if (Wire.endTransmission() == 0) {
//       Serial.printf("  [FOUND] 0x%02X\n", addr);
//       found++;
//     }
//   }

//   if (found == 0) Serial.println("  No devices found.");
//   else Serial.printf("Scan complete — %d device(s) found.\n", found);
// }

void setup() {
  delay(5000);
  Serial.begin(115200);
  delay(10);
  //while (!Serial){}
  Serial.println("Iniciando CAN Sniffer (Modo Passivo)...");
  
  //Wire.begin(SDA_PIN, SCL_PIN);
  //mpu_setup();

  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }else{
    Serial.println("Esp_now inicializado");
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
  // twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
  //   TX_PIN, 
  //   RX_PIN, 
  //   TWAI_MODE_LISTEN_ONLY  // <--- O SEGREDO: Hardware mudo (Sem ACKs, Sem TX)
  // );

  // 2. Configuração de Timing: Nissan geralmente usa 500kbps
  // twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();

  // // 3. Configuração de Filtro: Aceita tudo (Promiscuous Mode)
  // twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  // Instala o driver
  // if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
  //   Serial.println("Driver instalado com sucesso.");
  // } else {
  //   Serial.println("ERRO: Falha ao instalar driver CAN.");
  //   return;
  // }

  // // Inicia o driver
  // if (twai_start() == ESP_OK) {
  //   Serial.println("Driver iniciado. Escutando barramento...");
  // } else {
  //   Serial.println("ERRO: Falha ao iniciar driver CAN.");
  //   return;
  // }
}

void loop() {

  // twai_message_t message;
  // if (twai_receive(&message, pdMS_TO_TICKS(1)) == ESP_OK) {
  //   // Pack the data
  //   millisCAN = millis();
  //   canData.id = message.identifier;
  //   canData.len = message.data_length_code;
  //   canData.timestamp = millis();
  //   canData.ax_media = ax_mean;
  //   canData.ay_media = ay_mean;
  //   memcpy(canData.data, message.data, message.data_length_code);

  //   // Send via ESP-NOW
  //   esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *) &canData, sizeof(canData));
  // }

  // if(millis() - millisCAN > 500){
  //   millisCAN = millis();
  //   vazio.id = 0xffff;
  //   esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *) &vazio, sizeof(vazio));
  //   Serial.println("Enviado vazio");

  // }
    if(millis() - millisCAN > 50){
    millisCAN = millis();
    vazio.id = 0x181;
    vazio.data[3] = random(0, 255);
    esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *) &vazio, sizeof(vazio));
    Serial.println(vazio.data[3]);

  }

  //mpu_read();
  //printSensorData();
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