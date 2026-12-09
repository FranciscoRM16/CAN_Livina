#include <Arduino.h>
#include "driver/twai.h" // Biblioteca nativa do ESP32 para CAN
#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>
#include <time.h>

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

//int janela_media_acel = 500; //ms
int indice_acel = 0;

unsigned long int millis_ultima_media_acel = 0;
unsigned long int millis_ultimo_gps = 0;
unsigned long int millis_ultimo_print = 0;

#define N_media_acel 10
float ax[N_media_acel];
float ay[N_media_acel];
float az[N_media_acel];
float ax_mean = 0;
float ay_mean = 0;
float az_mean = 0;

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
  ax[indice_acel] = accel.acceleration.x;
  ay[indice_acel] = accel.acceleration.y;
  az[indice_acel] = accel.acceleration.z;
  indice_acel++;

  if(indice_acel >= N_media_acel - 1){ // se encheu o vetor
    indice_acel = 0;
    ax_mean = 0;
    ay_mean = 0;
    az_mean = 0;
    for (int i = 0; i < N_media_acel; i++) {
      ax_mean += ax[i];
      ay_mean += ay[i];
      az_mean += az[i];
    }
    ax_mean /= N_media_acel;
    ay_mean /= N_media_acel;
    az_mean /= N_media_acel;
  }

}

// REPLACE WITH YOUR RECEIVER'S MAC ADDRESS
uint8_t broadcastAddress[] = {0x34,0x85,0x18,0x8F,0xA9,0xFC};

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

/////////////////////////////////////////////////////.  GPS ////////////////////////////////////////////////////////////

// ---------- Configuração ----------
static const int      GPS_RX_PIN = 1;     // ESP32 RX  <- TX do GPS
static const int      GPS_TX_PIN = 2;     // ESP32 TX  -> RX do GPS
static const uint32_t GPS_BAUD   = 9600;   // padrão do NEO-6M
static const int      TZ_OFFSET_H = -3;    // fuso local em relação ao UTC


// ---------- Objetos ----------
TinyGPSPlus  gps;
HardwareSerial GPSSerial(1);

// ---------- Estado do PPS ----------
volatile uint32_t ppsMicros = 0;
volatile bool     ppsFlag   = false;


// Base de tempo: época UTC (s) correspondente a um instante conhecido de micros()
bool     timeSynced = false;
time_t   baseEpoch  = 0;
uint32_t baseMicros = 0;

// Converte data/hora do GPS (UTC) em época Unix
time_t gpsToEpoch() {
  struct tm t = {};
  t.tm_year = gps.date.year() - 1900;
  t.tm_mon  = gps.date.month() - 1;
  t.tm_mday = gps.date.day();
  t.tm_hour = gps.time.hour();
  t.tm_min  = gps.time.minute();
  t.tm_sec  = gps.time.second();
  return mktime(&t);   // TZ do ESP32 é UTC por padrão, então isto é UTC
}

// Atualiza a base de tempo sempre que chega uma nova sentença válida
void updateTimeBase() {
  if (!(gps.time.isValid() && gps.date.isValid() && gps.time.isUpdated())) return;

  baseEpoch  = gpsToEpoch();
  baseMicros = micros() - (uint32_t)gps.time.centisecond() * 10000UL;
  timeSynced = true;
}

// Hora UTC atual com resolução de microssegundos desde a última sincronização
void getNowUTC(time_t &sec, uint32_t &usec) {
  uint64_t elapsed = (uint32_t)(micros() - baseMicros);
  sec  = baseEpoch + elapsed / 1000000ULL;
  usec = elapsed % 1000000ULL;
}


/////////////////////////////////////////////////////.  GPS ////////////////////////////////////////////////////////////

void setup() {
  //delay(5000);
  Serial.begin(115200);
  //while (!Serial){}
  Serial.println("Iniciando CAN Sniffer (Modo Passivo)...");

  mpu_setup();

  WiFi.mode(WIFI_STA);
  GPSSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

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
  while (GPSSerial.available()) {
    gps.encode(GPSSerial.read());
  }
  if(!timeSynced) updateTimeBase(); 

  if (timeSynced && millis() - millis_ultimo_print > 1000) {
    time_t sec; uint32_t us;
    getNowUTC(sec, us);

    struct tm utc, loc;
    gmtime_r(&sec, &utc);
    time_t secLocal = sec + TZ_OFFSET_H * 3600L;
    gmtime_r(&secLocal, &loc);

    Serial.printf("UTC   : %04d-%02d-%02d %02d:%02d:%02d.%06lu\n",
                  utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday,
                  utc.tm_hour, utc.tm_min, utc.tm_sec, (unsigned long)us);
    Serial.printf("Local : %04d-%02d-%02d %02d:%02d:%02d (UTC%+d)\n",
                  loc.tm_year + 1900, loc.tm_mon + 1, loc.tm_mday,
                  loc.tm_hour, loc.tm_min, loc.tm_sec, TZ_OFFSET_H);
    millis_ultimo_print = millis();
  }

  twai_message_t message;
  if (twai_receive(&message, pdMS_TO_TICKS(1)) == ESP_OK) {
    // Pack the data
    millisCAN = millis();
    canData.id = message.identifier;
    canData.len = message.data_length_code;
    canData.timestamp = millis();
    canData.ax_media = ax_mean;
    canData.ay_media = ay_mean;
    memcpy(canData.data, message.data, message.data_length_code);

    // Send via ESP-NOW
    esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *) &canData, sizeof(canData));
  }

  if(gps.location.isValid() && gps.location.age() < 2000 && millis() - millis_ultimo_gps > 1000){
    millisCAN = millis();
    vazio.id = 0xfffe;
    esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *) &vazio, sizeof(vazio));
    millis_ultimo_gps = millis();
    if (gps.location.isValid() && gps.location.age() < 2000) {
      Serial.printf("Lat   : %.6f\n", gps.location.lat());
      Serial.printf("Lon   : %.6f\n", gps.location.lng());
      Serial.printf("Alt   : %.1f m\n", gps.altitude.meters());
      Serial.printf("Vel   : %.2f km/h | Rumo: %.1f°\n",
                    gps.speed.kmph(), gps.course.deg());
    } else {
      Serial.println("Localização: sem fix válido");
    }
  }

  if(millis() - millisCAN > 500){
    millisCAN = millis();
    vazio.id = 0xffff;
    esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *) &vazio, sizeof(vazio));
  }

  mpu_read();
  //printSensorData();
}