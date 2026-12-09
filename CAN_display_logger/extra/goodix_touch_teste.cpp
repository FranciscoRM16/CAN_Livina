#include <Arduino.h>
#include <Wire.h>

#define I2C_SDA 19
#define I2C_SCL 20
#define RST_PIN 38
#define TOUCH_ADDR 0x5D

#define MAX_x 65024
#define MAX_Y 65281
int max_x = 0;
int max_y = 0;

// Estrutura simplificada para o toque
struct TouchPoint {
  uint16_t x;
  uint16_t y;
  uint8_t id;
};

TouchPoint points[5];
uint8_t touchCount = 0;

void resetGT911() {
  pinMode(RST_PIN, OUTPUT);
  digitalWrite(RST_PIN, LOW);
  delay(20);
  digitalWrite(RST_PIN, HIGH);
  delay(200); 
}

bool readGT911() {
  // 1. Ler o registro de status (0x814E)
  Wire.beginTransmission(TOUCH_ADDR);
  Wire.write(0x81);
  Wire.write(0x4E);
  if (Wire.endTransmission() != 0) return false;

  Wire.requestFrom(TOUCH_ADDR, 1);
  if (!Wire.available()) return false;
  
  uint8_t status = Wire.read();
  
  // Se o bit 7 não estiver alto, não há dados novos
  if (!(status & 0x80)) return false;

  touchCount = status & 0x0F; // Quantos dedos encostados (0 a 5)

  if (touchCount > 0) {
    for (uint8_t i = 0; i < touchCount; i++) {
      // Cada ponto ocupa 8 bytes a partir de 0x814F
      Wire.beginTransmission(TOUCH_ADDR);
      uint16_t reg = 0x814F + (i * 8);
      Wire.write(reg >> 8);
      Wire.write(reg & 0xFF);
      Wire.endTransmission();

      Wire.requestFrom(TOUCH_ADDR, 4); // Lendo X (2 bytes) e Y (2 bytes)
      if (Wire.available() == 4) {
        uint8_t xl = Wire.read();
        uint8_t xh = Wire.read();
        uint8_t yl = Wire.read();
        uint8_t yh = Wire.read();
        points[i].x = xl | (xh << 8);
        points[i].y = yl | (yh << 8);
      }
    }
  }

  // 2. IMPORTANTÍSSIMO: Limpar o status para o chip liberar a próxima leitura
  Wire.beginTransmission(TOUCH_ADDR);
  Wire.write(0x81);
  Wire.write(0x4E);
  Wire.write(0x00); 
  Wire.endTransmission();

  return true;
}

void setup() {
  Serial.begin(115200);
  //resetGT911();
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  Serial.println("Iniciando leitura manual do GT911...");
}

void loop() {
  if (readGT911()) {
    for (int i = 0; i < touchCount; i++) {
      if(points[i].x > max_x){
        max_x = points[i].x;
      }
      if(points[i].y > max_y){
        max_y = points[i].y;
      }
      Serial.printf("Ponto %d -> X: %d, Y: %d, Max_x = %d, Max_y = %d\n", i, points[i].x, points[i].y, max_x, max_y);
    }
  }
  delay(10); // Polling de 100Hz
}