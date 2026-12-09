#include <Arduino.h>
#include "driver/twai.h" // Biblioteca nativa do ESP32 para CAN
#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>


#define RX_PIN GPIO_NUM_4  // Ligue no CRX do Módulo
#define TX_PIN GPIO_NUM_5  // Ligue no CTX do Módulo

#define SDA_PIN 8
#define SCL_PIN 9
#define MPU_INT_PIN 0

// I2C address: 0x68 (AD0 LOW) or 0x69 (AD0 HIGH)
#define MPU_ADDR 0x68

// Print interval in milliseconds
#define PRINT_INTERVAL_MS 500

Adafruit_MPU6050 mpu;

// Raw sensor values
int16_t rawAx, rawAy, rawAz;
int16_t rawGx, rawGy, rawGz;

// Scale factors
// Accelerometer: ±2g  → 16384 LSB/g
// Gyroscope:     ±250°/s → 131 LSB/(°/s)
const float ACCEL_SCALE = 16384.0f;
const float GYRO_SCALE  = 131.0f;

unsigned long lastPrint = 0;

bool mpuDataReady = true;

void IRAM_ATTR mpuISR() {
  mpuDataReady = true;
  Serial.println(" . ");
}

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

  mpu.setInterruptPinLatch(true);   // hold INT pin until cleared
  mpu.setInterruptPinPolarity(true); // active low
  mpu.setMotionInterrupt(false);
  mpu.enableCycle(false);
  // Enable data-ready interrupt
  mpu.enableSleep(false);
  mpu.setHighPassFilter(MPU6050_HIGHPASS_DISABLE);

  //================ Configura interrupter pin
  // After all mpu.setXxx() calls:
  uint8_t val;
  // Read current INT_ENABLE register (0x38)
  Wire.beginTransmission(MPU6050_I2CADDR_DEFAULT);
  Wire.write(0x38);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU6050_I2CADDR_DEFAULT, (uint8_t)1);
  val = Wire.read();

  // Set bit 0 = DATA_RDY_EN
  val |= 0x01;
  Wire.beginTransmission(MPU6050_I2CADDR_DEFAULT);
  Wire.write(0x38);
  Wire.write(val);
  Wire.endTransmission();

  delay(10);
  pinMode(MPU_INT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(MPU_INT_PIN), mpuISR, LOW);

  Serial.println("[OK] Configuration applied. Starting readings...\n");
  return true; // DEVE SER MODIFICADO, SEMPRE RETORNA TRUE
}

void mpu_read(){
  sensors_event_t accel, gyro, temp;
  mpu.getEvent(&accel, &gyro, &temp);

  unsigned long now = millis();
  if (now - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = now;
    printSensorData(accel, gyro, temp);
  }

}

// ── State ─────────────────────────────────────────────────────────────────
struct Vec3 { double x, y, z; };

Vec3 accelSum    = {0, 0, 0};
Vec3 gyroSum     = {0, 0, 0};
Vec3 velocity    = {0, 0, 0};  // m/s
Vec3 position    = {0, 0, 0};  // m
Vec3 angle       = {0, 0, 0};  // radians
Vec3 meanAccel   = {0, 0, 0};

int sampleCount   = 0;
unsigned long int windowStart = 0;
unsigned long int lastSampleTime = 0;
unsigned long int lastSampleUs = 0;

// ── Per-sample call (call this when mpuDataReady == true) ─────────────────

// void mpu_sample() {
//     sensors_event_t accel, gyro, temp;
//     mpu.getEvent(&accel, &gyro, &temp);

//     unsigned long now = millis();
//     double dt = (now - lastSampleTime) / 1000.0f;  // seconds since last sample
//     lastSampleTime = now;

//     // Accumulate for mean
//     accelSum.x += accel.acceleration.x;
//     accelSum.y += accel.acceleration.y;
//     accelSum.z += accel.acceleration.z;
//     gyroSum.x  += gyro.gyro.x;
//     gyroSum.y  += gyro.gyro.y;
//     gyroSum.z  += gyro.gyro.z;
//     sampleCount++;

//     // Integrate position and angle at full sample rate (most precise)
//     // Remove gravity from Z before integrating if sensor is flat
//     velocity.x += accel.acceleration.x * dt;
//     velocity.y += accel.acceleration.y * dt;
//     velocity.z += (accel.acceleration.z - 9.81f) * dt;

//     position.x += velocity.x * dt;
//     position.y += velocity.y * dt;
//     position.z += velocity.z * dt;

//     angle.x += gyro.gyro.x * dt;
//     angle.y += gyro.gyro.y * dt;
//     angle.z += gyro.gyro.z * dt;

//     // ── 1-second window flush ─────────────────────────────────────────────
//     if (now - windowStart >= 1000) {
//         Vec3 meanAccel = {
//             accelSum.x / sampleCount,
//             accelSum.y / sampleCount,
//             accelSum.z / sampleCount
//         };
//         Vec3 meanGyro = {
//             gyroSum.x / sampleCount,
//             gyroSum.y / sampleCount,
//             gyroSum.z / sampleCount
//         };

//         Serial.printf("Samples: %d | Mean Accel: %.4f %.4f %.4f |  Angle: %.4f %.4f %.4f | Pos: %.4f %.4f %.4f\n",
//             sampleCount,
//             meanAccel.x, meanAccel.y, meanAccel.z,
//             angle.x, angle.y, angle.z,
//             position.x, position.y, position.z);

//         // Reset window
//         accelSum    = {0, 0, 0};
//         gyroSum     = {0, 0, 0};
//         sampleCount = 0;
//         windowStart = now;
//     }
// }

// Complementary filter constant — 0.98 means trust gyro 98% each step
// and correct with accelerometer 2%
#define ALPHA 0.98f

struct Angles { float roll, pitch; };  // yaw unobservable without magnetometer
Angles orientation = {0, 0};

void updateOrientation(sensors_event_t &accel, sensors_event_t &gyro, float dt) {
    // Gyro integration (fast, drifts over time)
    orientation.roll  += gyro.gyro.x * dt;
    orientation.pitch += gyro.gyro.y * dt;

    // Accelerometer tilt estimate (noisy but drift-free)
    float accelRoll  = atan2f(accel.acceleration.y, accel.acceleration.z);
    float accelPitch = atan2f(-accel.acceleration.x,
                               sqrtf(accel.acceleration.y * accel.acceleration.y +
                                     accel.acceleration.z * accel.acceleration.z));

    // Blend: correct gyro drift with accel
    orientation.roll  = ALPHA * orientation.roll  + (1.0f - ALPHA) * accelRoll;
    orientation.pitch = ALPHA * orientation.pitch + (1.0f - ALPHA) * accelPitch;
}

void removeGravity(sensors_event_t &accel, Vec3 &linearAccel) {
    float cr = cosf(orientation.roll),  sr = sinf(orientation.roll);
    float cp = cosf(orientation.pitch), sp = sinf(orientation.pitch);

    // Gravity vector in sensor frame given current orientation
    Vec3 gravity = {
        -9.81f * sp,          // X component of gravity
         9.81f * cp * sr,     // Y component of gravity
         9.81f * cp * cr      // Z component of gravity
    };

    linearAccel.x = accel.acceleration.x - gravity.x;
    linearAccel.y = accel.acceleration.y - gravity.y;
    linearAccel.z = accel.acceleration.z - gravity.z;
}

void mpu_sample() {
    sensors_event_t accel, gyro, temp;
    mpu.getEvent(&accel, &gyro, &temp);

    unsigned long nowUs = micros();
    float dt = (nowUs - lastSampleUs) / 1000000.0f;
    lastSampleUs = nowUs;

    // 1. Update orientation estimate
    updateOrientation(accel, gyro, dt);  // or use Madgwick

    // 2. Remove gravity
    Vec3 linearAccel;
    removeGravity(accel, linearAccel);

    // 3. Zero out noise — accelerometers are very noisy at rest
    //    without this, tiny noise still explodes through integration
    const float ACCEL_THRESHOLD = 0.05f;  // m/s², tune this
    if (fabsf(linearAccel.x) < ACCEL_THRESHOLD) linearAccel.x = 0;
    if (fabsf(linearAccel.y) < ACCEL_THRESHOLD) linearAccel.y = 0;
    if (fabsf(linearAccel.z) < ACCEL_THRESHOLD) linearAccel.z = 0;

    // 4. Integrate — now gravity-free
    velocity.x += linearAccel.x * dt;
    velocity.y += linearAccel.y * dt;
    velocity.z += linearAccel.z * dt;

    position.x += velocity.x * dt;
    position.y += velocity.y * dt;
    position.z += velocity.z * dt;

    // 5. Accumulate for mean
    accelSum.x += linearAccel.x;
    accelSum.y += linearAccel.y;
    accelSum.z += linearAccel.z;
    gyroSum.x  += gyro.gyro.x;
    gyroSum.y  += gyro.gyro.y;
    gyroSum.z  += gyro.gyro.z;
    sampleCount++;
            Serial.printf("Samples: %d | Mean Accel: %.4f %.4f %.4f |  Angle: %.4f %.4f %.4f | Pos: %.4f %.4f %.4f\n",
            sampleCount,
            meanAccel.x, meanAccel.y, meanAccel.z,
            angle.x, angle.y, angle.z,
            position.x, position.y, position.z);
}

uint8_t broadcastAddress[] = {0x34,0x85,0x18,0x8F,0xA9,0xFC}; //Endereço do receiver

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
  Serial.println("Iniciando CAN Sniffer (Modo Passivo)...");
  
  mpu_setup();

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
  if (mpuDataReady) {
    mpuDataReady = false;  // clear flag first
    //mpu_sample();          // then process
  }

  mpu_sample();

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
  }

  if(millis() - millisCAN > 2000){
    millisCAN = millis();
    vazio.id = 0xffff;
    esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *) &vazio, sizeof(vazio));

  }
}