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
#include <ESPAsyncWebServer.h>
#include "FS.h"
#include <Arduino_GFX_Library.h>
#include <Wire.h>
//#include <QRCode.h>
#include "qrcode.h"
#include <Preferences.h>

// Touch display
#define I2C_SDA 19
#define I2C_SCL 20
#define RST_PIN 38
#define TOUCH_ADDR 0x5D

#define MAX_x 65024
#define MAX_y 65281

// Async Web Server (transfere arquivo WiFi)
AsyncWebServer server(80);
bool apActive = false;

// Estrutura simplificada para o toque
struct TouchPoint {
  uint16_t x;
  uint16_t y;
  uint8_t id;
  uint16_t x_1;
  uint16_t y_1;
  unsigned long int millis;
  unsigned long int millisDesativa;
  int duracaoDesativacao = 500;
  bool ponteiroLigado = true;
  int duracaoPonteiro = 700;
  bool alive = true;
};

TouchPoint touch[5];
uint8_t touchCount = 0;
// -----------------------------------------------------------
// Pinos CAN (TWAI)
// -----------------------------------------------------------
// #define CAN_RX_PIN  GPIO_NUM_4
// #define CAN_TX_PIN  GPIO_NUM_5

// ============= DISPLAY ==========================
#define BACKGROUND BLACK
#define GFX_BL DF_GFX_BL // default backlight pin, you may replace DF_GFX_BL to actual backlight pin
#define TFT_BL 2
#define L_display 480
#define H_display 272
bool atualizaDisplay = true;
bool telaInicial = true;
bool telaExport = false;
bool telaPlot = false;
unsigned long int millisAtualizacaoDisplay = 0;
unsigned long int millisTelemetria = 0;

/* More dev device declaration: https://github.com/moononournation/Arduino_GFX/wiki/Dev-Device-Declaration */
#if defined(DISPLAY_DEV_KIT)
Arduino_GFX *gfx = create_default_Arduino_GFX();
#else /* !defined(DISPLAY_DEV_KIT) */

/* More data bus class: https://github.com/moononournation/Arduino_GFX/wiki/Data-Bus-Class */
//Arduino_DataBus *bus = create_default_Arduino_DataBus();

/* More display class: https://github.com/moononournation/Arduino_GFX/wiki/Display-Class */
//Arduino_GFX *gfx = new Arduino_ILI9341(bus, DF_GFX_RST, 0 /* rotation */, false /* IPS */);
Arduino_ESP32RGBPanel *bus = new Arduino_ESP32RGBPanel(
    GFX_NOT_DEFINED /* CS */, GFX_NOT_DEFINED /* SCK */, GFX_NOT_DEFINED /* SDA */,
    40 /* DE */, 41 /* VSYNC */, 39 /* HSYNC */, 42 /* PCLK */,
    45 /* R0 */, 48 /* R1 */, 47 /* R2 */, 21 /* R3 */, 14 /* R4 */,
    5 /* G0 */, 6 /* G1 */, 7 /* G2 */, 15 /* G3 */, 16 /* G4 */, 4 /* G5 */,
    8 /* B0 */, 3 /* B1 */, 46 /* B2 */, 9 /* B3 */, 1 /* B4 */
);

// option 1:
// ILI6485 LCD 480x272
Arduino_RPi_DPI_RGBPanel *gfx = new Arduino_RPi_DPI_RGBPanel(
  bus,
  480 /* width */, 0 /* hsync_polarity */, 8 /* hsync_front_porch */, 4 /* hsync_pulse_width */, 43 /* hsync_back_porch */,
  272 /* height */, 0 /* vsync_polarity */, 8 /* vsync_front_porch */, 4 /* vsync_pulse_width */, 12 /* vsync_back_porch */,
  1 /* pclk_active_neg */, 9000000 /* prefer_speed */, true /* auto_flush */);
  

#endif /* !defined(DISPLAY_DEV_KIT) */

unsigned long int millis_plot = 0;
// -----------------------------------------------------------
// Pinos SD (SPI)
// -----------------------------------------------------------
#define SD_CS_PIN   10
#define SD_MOSI_PIN 11
#define SD_SCK_PIN  12
#define SD_MISO_PIN 13
volatile bool logToSD = true;
volatile bool isLoggingPaused = false;   // Flag para confirmar que parou de usar o SD

// -----------------------------------------------------------
// Arquivo de log
// -----------------------------------------------------------
//#define LOG_FILE         "/can_log.csv"
#define MAX_FILE_SIZE    (100 * 1024 * 1024)  // Rotaciona ao atingir 100 MB


// -----------------------------------------------------------
// Variáveis globais
// -----------------------------------------------------------
bool          sdPronto       = false;
unsigned long contadorMensagens = 0;
File          arquivoLog;          // Arquivo mantido aberto para melhor performance
unsigned long ultimoFlush    = 0;
#define FLUSH_INTERVAL_MS   2000   // Força flush no SD a cada 2s (segurança contra perda de dados)

const char* can_ids[] = {
  "1f9", "2de", "5c5", "5e4", "35d", "60d", "161", "181", "215",
  "216", "280", "300", "355", "358", "500", "511", "551", "625"
};

const uint32_t can_ids_hex[] = {
  0x1F9, 0x2DE, 0x5C5, 0x5E4, 0x35D, 0x60D, 0x161, 0x181, 0x215,
  0x216, 0x280, 0x300, 0x355, 0x358, 0x500, 0x511, 0x551, 0x625
};
#define N_ids 18

// struct id_data{
//   uint32_t id = 0xffff;
//   uint8_t id_byte = 0;
//   int max = 255;
//   int min = 0;
//   int conversao = 0;
//   int valor = 0;
// };

// id_data acelerador1;
//acelerador1.id = 0x181;


int aceleradorInfo[2] = {0x181,3}; // id = 181, byte = 3
int rotacaoInfoMSB[2] = {0x181,0};
int rotacaoInfoLSB[2] = {0x181,1};
int velocidadeInfoMSB[2] = {0x280,4};
int velocidadeInfoLSB[2] = {0x280,5};
int temperaturaInfo[2] = {0x551,0};

int acelerador = 0;
int rotacao = 0;
int velocidade = 0;
int velocidade_max = 15000;
int temperatura = 40;


float odom_parcial = 0;
unsigned long int millis_velocidade = 0;

float ax = 0;
float ay = 0;
int long millis_aceleracao = 0;

typedef struct struct_message {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
    unsigned long timestamp; // Added timestamp to the struct
    float ax_media;
    float ay_media;
} struct_message;


// typedef struct struct_message {
//     uint32_t id;
//     uint8_t len;
//     uint8_t data[8];
//     unsigned long timestamp; // Added timestamp to the struct
// } struct_message;

struct_message incomingReadings;

QueueHandle_t canQueue;

int posIdSelecionado = 0;
uint32_t id_selecionado = 0x280;
byte bytes_selecionados [8] = {0,0,0,0,0,0,0,0};
#define N_dados_salvos 1000
uint8_t dados_id_selecionado[N_dados_salvos][8];
uint8_t dados_id_selecionado_1[N_dados_salvos][8];
int indice_dados_id = 0;

volatile unsigned long int millisUltimoCAN = 0;
volatile unsigned long int millisUltimoTX = 0;
volatile unsigned long int millisUltimoGPS = 0;
volatile bool SD_funcional = false;
volatile bool GPS_funcional = false;

uint16_t rgb(uint8_t r, uint8_t g, uint8_t b){
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

uint8_t r_cor(uint16_t cor){
  return (cor & 0b1111100000000000) >> 8;
}

uint8_t g_cor(uint16_t cor){
  return (cor & 0b0000011111100000) >> 3;
}

uint8_t b_cor(uint16_t cor){
  return (cor & 0b0000000000011111) << 3;
}

uint16_t escala_cor_float(uint16_t cor1, uint16_t cor2, float porcentagem){ //porcentagem entre 0 e 100

  if(porcentagem > 100.0) porcentagem = 100.0;
    
  int r1 = r_cor(cor1);
  int g1 = g_cor(cor1);
  int b1 = b_cor(cor1);
  int r2 = r_cor(cor2);
  int g2 = g_cor(cor2);
  int b2 = b_cor(cor2);

  uint8_t r = r1 + float(r2 - r1) * porcentagem/100.0;
  uint8_t g = g1 + float(g2 - g1) * porcentagem/100.0;
  uint8_t b = b1 + float(b2 - b1) * porcentagem/100.0;

  return rgb(r, g, b);
}

uint16_t escala_cor(uint16_t cor1, uint16_t cor2, int porcentagem){ // porcentagem como int também
  
  if (porcentagem > 100) porcentagem = 100;

  int r1 = r_cor(cor1);
  int g1 = g_cor(cor1);
  int b1 = b_cor(cor1);
  
  int r2 = r_cor(cor2);
  int g2 = g_cor(cor2);
  int b2 = b_cor(cor2);

  int r = r1 + ((r2 - r1) * porcentagem) / 100;
  int g = g1 + ((g2 - g1) * porcentagem) / 100;
  int b = b1 + ((b2 - b1) * porcentagem) / 100;

  return rgb(r, g, b);
}


void printDisplay(int x0, int y0, int size, uint16_t cor, const char* texto){
  gfx->setCursor(x0,y0);
  gfx->setTextSize(size);
  gfx->setTextColor(cor);
  gfx->print(texto);
}

void progressBar(int index, int tamanho){
  int x0 = 10;
  int y0 = 200;
  int L = 100;
  int H = 60;
  if(index > tamanho){
    index = tamanho;
  }
  gfx->fillRect(x0,y0,L,H,LIGHTGREY);
  gfx->fillRect(x0,y0,int(L*index/tamanho),H,GREEN);
  printDisplay(x0+L+2,y0+int(H/2)-5,2,WHITE,"");
  gfx->print(int(tamanho/1000));
  gfx->print(" kB");

}

void drawQRCode(const char* text) {
  // 1. Gera o QR code
  QRCode qrcode;
  uint8_t qrcodeData[qrcode_getBufferSize(3)]; // versão 3 = suficiente para uma URL curta
  qrcode_initText(&qrcode, qrcodeData, 3, ECC_LOW, text);

  // 2. Calcula tamanho de cada módulo (pixel) para centralizar no display
  //int moduleSize = min(tft.width(), tft.height()) / (qrcode.size + 4); // +4 de margem
  int L_QR = 120; // tamanho desejado, corrigido posteriormente
  int moduleSize = 120/qrcode.size;
  L_QR = qrcode.size * moduleSize;
  int margemFundoQR = 10;
  int x0 = L_display - L_QR - margemFundoQR - 10;
  int y0 = H_display - L_QR - margemFundoQR - 10;


  // 3. Fundo branco (obrigatório para leitura do QR)
  gfx->fillRect(x0 - margemFundoQR, y0 - margemFundoQR, L_QR + 2*margemFundoQR, L_QR + 2*margemFundoQR, WHITE);

  // 4. Desenha módulo a módulo
  for (uint8_t y = 0; y < qrcode.size; y++) {
    for (uint8_t x = 0; x < qrcode.size; x++) {
      //uint16_t color = qrcode_getModule(&qrcode, x, y) ? TFT_BLACK : TFT_WHITE;
      if(qrcode_getModule(&qrcode, x, y)){
        gfx->fillRect(x0 + x * moduleSize,y0 + y * moduleSize,moduleSize, moduleSize, BLACK);
      }
    }
  }
}

bool verificaTouch(int x, int y, int l, int h, int tolerancia){
  int touch_x = touch[0].x;
  int touch_y = touch[0].y;
  if(touch[0].alive){
    if(touch_x >= x - tolerancia && touch_x <= x + l + tolerancia){
      if(touch_y >= y - tolerancia && touch_y <= y + h + tolerancia){
        touch[0].alive = false;
        touch[0].millisDesativa = millis();
        return true;
      }
    }
  }
  return false;
}

bool verificaTouch(int x, int y, int l, int h){
  int tolerancia = 5;
  int touch_x = touch[0].x;
  int touch_y = touch[0].y;
  if(touch[0].alive){
    if(touch_x >= x - tolerancia && touch_x <= x + l + tolerancia){
      if(touch_y >= y - tolerancia && touch_y <= y + h + tolerancia){
        touch[0].alive = false;
        touch[0].millisDesativa = millis();
        return true;
      }
    }
  }
  return false;
}

void stopAP() {
  if (!apActive) return;

  server.end();           // stops accepting new requests
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);   // back to STA-only so ESP-NOW keeps working

  delay(50);             // same courtesy delay as startAP
  logToSD = true;
  apActive = false;

  Serial.println("AP desligado.");
}

void interfaceExportData(){
  //gfx->fillRoundRect(10,10,100,100,10,PURPLE);
  printDisplay(50,10,3,WHITE, "Exportar Dados");
  printDisplay(10,80,2,WHITE,"Wi-Fi: Livina");
  printDisplay(10,120,2,YELLOW,"http://192.168.4.1");
  drawQRCode("http://192.168.4.1");
  //Botão desconectar
  int l_desconectar = 140;
  int h_desconectar = 22;
  int x0_desconectar = 10;
  int y0_desconectar = H_display - h_desconectar - 10;

  gfx->fillRoundRect(x0_desconectar,y0_desconectar,l_desconectar,h_desconectar,5,rgb(200,80,100));
  
  printDisplay(x0_desconectar+5,y0_desconectar+5,2,BLACK,"Desconectar");

  if(verificaTouch(x0_desconectar,y0_desconectar,l_desconectar,h_desconectar)){
    stopAP();
    telaExport = false;
    telaInicial = true;
    atualizaDisplay = true;
  }
}



void startAP() {
  if (apActive) return;

  logToSD = false;
  Serial.println("1");
  unsigned long startWait = millis();
  while (!isLoggingPaused) {
    vTaskDelay(pdMS_TO_TICKS(10));
    
    // Se passar de 2 segundos sem pausar, força a saída para não travar
    if (millis() - startWait > 2000) {
      Serial.println("Timeout aguardando pausa do SD!");
      break;
    }
  }

  Serial.println("SD Pausado com sucesso, iniciando AP...");

  Serial.println("2");
  interfaceExportData();
  Serial.println("3");

  // Muda para AP+STA sem derrubar o ESP-NOW
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP("Livina", "Livinissimo", 1); // canal 1 — deve ser o mesmo do ESP-NOW
  delay(50);

  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");

  // Registra as rotas só na primeira vez
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
    String html = "<h2>Arquivos no SD</h2><ul>";
    File root = SD.open("/");
    if (!root) {
      req->send(500, "text/plain", "Erro ao abrir SD");
      return;
    }
    File file = root.openNextFile();
    while (file) {
      String name = String(file.name());
      if (!file.isDirectory()) { // Only list files, not directories
        html += "<li><a href='/download?f=" + name + "'>" + name + "</a></li>";
      }
      file.close(); // CRITICAL: Close each file immediately
      file = root.openNextFile();
    }
    root.close(); // CRITICAL: Close root directory
    html += "</ul>";
    html += "<br><a href='/stop'>Desligar AP</a>";
    req->send(200, "text/html", html);
  });

  server.on("/download", HTTP_GET, [](AsyncWebServerRequest* req) {
      if (!req->hasParam("f")) { req->send(400, "text/plain", "Param ausente"); return; }
      String filename = "/" + req->getParam("f")->value();
      if (!SD.exists(filename)) { req->send(404, "text/plain", "Não encontrado"); return; }

      File file = SD.open(filename, FILE_READ); // Stack-based, simpler
      if (!file) { req->send(500, "text/plain", "Erro ao abrir arquivo"); return; }
      
      size_t fileSize = file.size();

      // Use built-in SD streaming instead of custom callback
      req->send(SD, filename, "text/csv", true);
      // File will be closed automatically by ESPAsyncWebServer
  });


  // Rota para desligar o AP pela interface
  server.on("/stop", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "text/html", "<h3>AP desligado. Pode desconectar.</h3>");
    //stopAP(); // agenda o desligamento
  });

  server.begin();
  apActive = true;
  Serial.println("AP iniciado: " + WiFi.softAPIP().toString());
}

bool appendFile(fs::FS &fs, const char * path, String message) {
  File file = fs.open(path, FILE_APPEND);
  if(!file) return false;
  file.println(message);
  file.close();
  return true;
}

void salva_dados(struct_message packet_recebido){
  //Serial.println(id_selecionado);
  if(packet_recebido.id == id_selecionado){
    for(int i = 0; i < 8; i++){
      dados_id_selecionado[indice_dados_id][i] = packet_recebido.data[i];
    }
    indice_dados_id++;
    if(indice_dados_id > N_dados_salvos - 1){
      indice_dados_id = 0;
    }
  }
  ax = packet_recebido.ax_media;
  ay = packet_recebido.ay_media;

  if(packet_recebido.id == aceleradorInfo[0]){  // Não foi usada estrutura if-else pois há informações no mesmo id (acelerador e rotaçaõ, por ex). Estrutura a melhorar posteriormente
    acelerador = packet_recebido.data[aceleradorInfo[1]];
  }
  if(packet_recebido.id == rotacaoInfoMSB[0]){
    rotacao = 256*packet_recebido.data[rotacaoInfoMSB[1]] + packet_recebido.data[rotacaoInfoLSB[1]];
  }
  if(packet_recebido.id == velocidadeInfoMSB[0]){
    unsigned int long agora = millis();
    velocidade = 256*packet_recebido.data[velocidadeInfoMSB[1]] + packet_recebido.data[velocidadeInfoLSB[1]];
    odom_parcial += velocidade * (agora - millis_velocidade)/360000000.0;
    millis_velocidade = agora;
  }
  if(packet_recebido.id == temperaturaInfo[0]){
    temperatura = packet_recebido.data[temperaturaInfo[1]];
  }
}

// CALLBACK: Fast and minimal
void OnDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len) {
  struct_message packet;
  memcpy(&packet, incomingData, sizeof(packet));
      //Serial.println(packet.id);

  if(packet.id == 0xffff){
    millisUltimoTX = millis();
  }else if(packet.id == 0xfffe){
    millisUltimoGPS = millis();
    GPS_funcional = true;
  }else{
    millisUltimoCAN = millis();
    millisUltimoTX = millis();
    xQueueSend(canQueue, &packet, 0); // Push to queue. "0" means don't wait if the queue is full.
    salva_dados(packet);
  }
}

Preferences prefs;
String logFilename;  // global, used by the logging task

void inicializaSD() {
  if (!SD.begin()) {
    Serial.println("SD Card Mount Failed");
    gfx->println("Falha ao ler SD");
    delay(500);
    SD_funcional = false;
    return;
  }
  SD_funcional = true;

  // Read and increment the log index from NVS
  prefs.begin("logger", false);  // namespace "logger", RW mode
  uint16_t logIndex = prefs.getUShort("log_index", 0);
  prefs.putUShort("log_index", logIndex + 1);
  prefs.end();

  // Build filename: can_log_0001.csv
  char filename[24];
  snprintf(filename, sizeof(filename), "/can_log_%04d.csv", logIndex);
  logFilename = String(filename);

  // Create file with header
  appendFile(SD, logFilename.c_str(), "Timestamp,ID,Len,Data");

  Serial.println("Log file: " + logFilename);
}

void inicializaDisplay(){
  #ifdef TFT_BL
    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, HIGH);
  #endif

  gfx->begin();
  //gfx->fillScreen(rgb(200,100,100));
  gfx->fillScreen(BLACK);
  gfx->setCursor(120,100);
  gfx->setTextSize(6);
  gfx->setTextColor(WHITE);
  gfx->print("LIVINA");

}

void loggingTask(void* pvParameters) {
  struct_message loggingPacket;
  int msgsSinceLastFlush = 0;
  const int FLUSH_INTERVAL = 50; // Ajuste conforme a necessidade de segurança

  // 1. Abre o arquivo fora do loop
  File file = SD.open(logFilename.c_str(), FILE_APPEND);
  
  if(!file) {
    SD_funcional = false;
    vTaskDelete(NULL); // Deleta a task se o SD falhar
  }
  
  SD_funcional = true;

  // 2. Loop infinito obrigatório da Task
  while (1) {
    // if(logToSD && isLoggingPaused) {
    //   isLoggingPaused = false; // Confirma que a task retomou
    //   file = SD.open(logFilename.c_str(), FILE_APPEND);
    // }

    if(logToSD){
      if (xQueueReceive(canQueue, &loggingPacket, pdMS_TO_TICKS(100))) {
        String dataString = String(loggingPacket.timestamp) + "," +
                            String(loggingPacket.id, HEX) + "," +
                            String(loggingPacket.len);

        for (int i = 0; i < loggingPacket.len; i++) {
          dataString += ",";
          if (loggingPacket.data[i] < 0x10) dataString += "0";
          dataString += String(loggingPacket.data[i], HEX);
        }

        // 3. Apenas escreve no buffer da memória
        file.println(dataString);
        msgsSinceLastFlush++;
        Serial.println("hey there");

        // 4. Grava fisicamente no SD a cada N mensagens
        if (msgsSinceLastFlush >= FLUSH_INTERVAL) {
          file.flush();
          msgsSinceLastFlush = 0;
        }
      }
    } else if(!isLoggingPaused) {
      file.close();
      isLoggingPaused = true;
      Serial.println("Logging paused, file closed.");
    }else{
      Serial.println("Logging paused, waiting...");
      vTaskDelay(pdMS_TO_TICKS(100)); // Previne travamento se logToSD for falso
    }
  }
}

bool readGT911() {
  // 1. Ler o registro de status (0x814E)
  Wire.beginTransmission(TOUCH_ADDR);
  Wire.write(0x81);
  Wire.write(0x4E);
  if (Wire.endTransmission() != 0) return false;

  Wire.requestFrom(TOUCH_ADDR, (uint8_t)1);
  if (!Wire.available()) return false;
  
  uint8_t status = Wire.read();
  
  // Se o bit 7 não estiver alto, não há dados novos
  if (!(status & 0x80)) return false;
  
  touchCount = status & 0x0F; // Quantos dedos encostados (0 a 5)

  if (touchCount > 0 && touchCount <= 5) {
    for (uint8_t i = 0; i < touchCount; i++) {
      // Cada ponto começa em 0x814F + (i * 8)
      // O bloco de dados de um ponto é: [ID] [XL] [XH] [YL] [YH] [SizeL] [SizeH] [Reserved]
      uint16_t reg = 0x814F + (i * 8);
      
      Wire.beginTransmission(TOUCH_ADDR);
      Wire.write(reg >> 8);
      Wire.write(reg & 0xFF);
      Wire.endTransmission();

      // Solicitamos 6 bytes para garantir que pegamos o ID e as coordenadas completas
      Wire.requestFrom(TOUCH_ADDR, (uint8_t)6); 
      
      if (Wire.available() >= 6) {
        uint8_t trackId = Wire.read(); // 0x814F: Importante para alinhar o ponteiro
        uint8_t xl = Wire.read();      // 0x8150
        uint8_t xh = Wire.read();      // 0x8151
        uint8_t yl = Wire.read();      // 0x8152
        uint8_t yh = Wire.read();      // 0x8153
        uint8_t sizeL = Wire.read();   // 0x8154 (ignorado, mas lido para manter o fluxo)

        // Reconstrução dos valores de 16 bits
        touch[i].x_1 = touch[i].x;
        touch[i].y_1 = touch[i].y;
        touch[i].x = (uint16_t)(xl | (xh << 8));
        touch[i].y = (uint16_t)(yl | (yh << 8));
        touch[i].x = L_display - touch[i].x;
        touch[i].y = H_display - touch[i].y;
        if(millis() - touch[i].millisDesativa > touch[i].duracaoDesativacao){
          touch[i].alive = true;
        }
        

        touch[i].millis = millis();
      }
    }
  }

  // 2. IMPORTANTÍSSIMO: Limpar o status para o chip liberar a próxima leitura
  // Se não fizer isso, o chip trava no estado atual.
  Wire.beginTransmission(TOUCH_ADDR);
  Wire.write(0x81);
  Wire.write(0x4E);
  Wire.write(0x00); 
  Wire.endTransmission();

  return true;
}

#define x0_plot 10
#define y0_plot 50
int l_plot = L_display - 2*x0_plot;
int h_plot = H_display - y0_plot - x0_plot;
#define margem_eixos_plot 5
int l_plot_util = l_plot - 2*margem_eixos_plot;
int h_plot_util = h_plot - 2*margem_eixos_plot;
#define base_arrow 5
#define h_arrow 5

void draw_grafico(byte byte_selecionado, uint16_t cor_plot, int amostras){
  float delta_zero = 0.2;
  int max_y = 0;
  //Serial.println("Drawing");
  float x_pixel = 0;
  float y_pixel = y0_plot+h_plot_util+margem_eixos_plot; // É o zero do gráfico (y = 0 seria o topo da tela)
  float x_pixel_1 = 0;
  float y_pixel_1 = y0_plot+h_plot_util+margem_eixos_plot;

  // Determina y_max para escala
  for(int j = 0; j <= amostras; j++){
    int indice = indice_dados_id - j;
    if (indice < 0){
      indice+= N_dados_salvos;
    }
    if(dados_id_selecionado[indice][byte_selecionado] > max_y){
      max_y = dados_id_selecionado[indice][byte_selecionado];
    }
  }
  Serial.println(max_y);

  // Apenas plota os pontos
  if(amostras >= l_plot){
    for(int t = 0; t <= amostras; t++){
      int indice_t = indice_dados_id-t;
      if(indice_t < 0){
        indice_t += N_dados_salvos;
      }
      y_pixel = y0_plot+h_plot_util+margem_eixos_plot;
      x_pixel = x0_plot+margem_eixos_plot+l_plot_util-((float)(t*l_plot_util)/(float)amostras);
      if(max_y > delta_zero){
        y_pixel = y0_plot+h_plot_util+margem_eixos_plot-((float)(h_plot_util*dados_id_selecionado[indice_t][byte_selecionado])/(float)max_y);
      }
      // Serial.print(x_pixel);
      // Serial.println("  ");
      // Serial.println(y_pixel);
      gfx->drawPixel((int)x_pixel,int(y_pixel),cor_plot);
      gfx->drawPixel((int)x_pixel,int(y_pixel)+1,cor_plot);
    }
  }else{ // Liga os pontos com linhas
    x_pixel_1 = x0_plot+margem_eixos_plot+l_plot_util; // t=0
    if(max_y > delta_zero){
      y_pixel_1 = y0_plot+h_plot_util+margem_eixos_plot-((float)(h_plot_util*dados_id_selecionado[indice_dados_id][byte_selecionado])/(float)max_y); // t=0
    }

    for(int t = 0; t <= amostras; t++){
      int indice_t = indice_dados_id-t;
      if(indice_t < 0){
        indice_t += N_dados_salvos;
      }
      x_pixel = x0_plot+margem_eixos_plot+l_plot_util-((float)(t*l_plot_util)/(float)amostras);
      y_pixel = y0_plot+h_plot_util+margem_eixos_plot;
      if(max_y > delta_zero){
        y_pixel = y0_plot+h_plot_util+margem_eixos_plot-((float)(h_plot_util*dados_id_selecionado[indice_t][byte_selecionado])/(float)max_y);
      }
      // Serial.print(x_pixel);
      // Serial.print("  ");
      // Serial.println(y_pixel);
      gfx->drawLine(int(x_pixel),int(y_pixel),int(x_pixel_1),int(y_pixel_1),cor_plot);
      gfx->drawLine(int(x_pixel),int(y_pixel)+1,int(x_pixel_1),int(y_pixel_1)+1,cor_plot);
      
      x_pixel_1 = x_pixel;
      y_pixel_1 = y_pixel;
    }
  }
}

void plotGrafico(){
  int amostras_t = 250;
  uint16_t coresPlot[8] = {RED, BLUE, GREEN, YELLOW, PURPLE, CYAN, PINK, DARKGREEN};
  // Eixo X
  gfx->fillRect(x0_plot,y0_plot,l_plot,h_plot,WHITE);
  //titulo 
  gfx->setCursor(50,12);
  gfx->setTextSize(3);
  gfx->setTextColor(WHITE);
  gfx->print(can_ids[posIdSelecionado]);

  // plot Bytes selecionaveis
  const int x0_bytes = 120;
  const int y0_bytes = 10;
  const int margem_bytes = 10;
  const int n_bytes = 8;
  const int l_bytes = (L_display-x0_bytes-(n_bytes+1)*margem_bytes)/n_bytes;
  const int h_bytes = 20;
  const int raio_bytes = 5;
  
  uint16_t cor_bytes = DARKGREY;
  //uint16_t cor_byte_selecionado = GREEN;
  uint16_t cor_bytes_zerados = LIGHTGREY;
  gfx->setTextSize(2);
  gfx->setTextColor(BLACK);

  // Detecção de toque no seletor de bytes
  for(int i = 0; i < n_bytes; i++){
      if(touch[0].x >= x0_bytes+i*(margem_bytes+l_bytes)-(margem_bytes/2) && touch[0].x <= x0_bytes+i*(margem_bytes+l_bytes)+(margem_bytes/2)+l_bytes){
        if(touch[0].y >= y0_bytes-(margem_bytes/2) && touch[0].y <= y0_bytes+(margem_bytes/2)+h_bytes){
          if(touch[0].alive){
            touch[0].alive = false;
            touch[0].millisDesativa = millis();

            if(bytes_selecionados[i] == 0){
              bytes_selecionados[i] = 1;
            }else{
              bytes_selecionados[i] = 0;
            }

            // for(int z = 0; z < N_dados_salvos; z++){
            //   for(int k = 0; k < 8; k++){
            //     dados_id_selecionado_1[z][k] = dados_id_selecionado[z][k];
            //     dados_id_selecionado[z][k] = 0;
            //   }
              
            // }
          }
        }
      }
    }

  for(int i = 0; i < n_bytes; i++){
    uint16_t corTemp = cor_bytes;
    if(bytes_selecionados[i] == 1){
      corTemp = coresPlot[i];
    }
    gfx->fillRoundRect(x0_bytes+i*(margem_bytes+l_bytes),y0_bytes,l_bytes,h_bytes,raio_bytes,corTemp);
    gfx->setCursor(x0_bytes+i*(margem_bytes+l_bytes)+12,y0_bytes+3);
    gfx->print(i);
  }
  

  // GRID
  #define nh_grid 10
  #define nv_grid 20
  #define color_grid LIGHTGREY
  for(int h = 0; h < nh_grid; h++){
    gfx->drawFastHLine(x0_plot+margem_eixos_plot,y0_plot+margem_eixos_plot+h*(h_plot_util/nh_grid),l_plot_util,color_grid);
  }
  for(int v = 0; v < nv_grid; v++){
    gfx->drawFastVLine(x0_plot+margem_eixos_plot+l_plot_util-v*(l_plot_util/nv_grid),y0_plot+margem_eixos_plot,h_plot_util,color_grid);
  }
  gfx->drawFastHLine(x0_plot, y0_plot+h_plot-5,l_plot-margem_eixos_plot, BLACK);
  gfx->drawFastVLine(x0_plot+5, y0_plot+5,h_plot-margem_eixos_plot, BLACK);
  // seta x
  gfx->fillTriangle(x0_plot+l_plot-margem_eixos_plot, y0_plot+h_plot-margem_eixos_plot-(int)base_arrow/2,
                    x0_plot+l_plot-margem_eixos_plot, y0_plot+h_plot-margem_eixos_plot+(int)base_arrow/2,
                    x0_plot+l_plot-margem_eixos_plot+h_arrow, y0_plot+h_plot-margem_eixos_plot, BLACK);
  //seta y
  gfx->fillTriangle(x0_plot+margem_eixos_plot-(int)base_arrow/2, y0_plot+margem_eixos_plot,
                    x0_plot+margem_eixos_plot+(int)base_arrow/2, y0_plot+margem_eixos_plot,
                    x0_plot+margem_eixos_plot, y0_plot-margem_eixos_plot+h_arrow, BLACK);

  int max_y = 0;
  if(amostras_t > N_dados_salvos){
    amostras_t = N_dados_salvos;
  }

  // for(int j = 0; j <= amostras_t; j++){
  //   int indice = indice_dados_id - j;
  //   if (indice < 0){
  //     indice+= N_dados_salvos;
  //   }
  //   if(dados_id_selecionado[indice][0] > max_y){
  //     max_y = dados_id_selecionado[indice][0];
  //   }
  // }

  ///printa max_y para escala
  // gfx->setCursor(x0_plot+margem_eixos_plot+3,y0_plot);
  // gfx->setTextSize(1);
  // gfx->setTextColor(BLACK);
  // gfx->print((int)max_y);

  for(int i = 0; i < 8; i++){
    if(bytes_selecionados[i] == 1){
      draw_grafico(i,coresPlot[i],amostras_t);
    }
  }
}

void plotEnderecosCan(){
  const int nL = 2; //numero linhas
  const int nC = 9; //numero colunas
  const byte lBotao = 40;
  const byte hBotao = 20;
  const uint8_t raioBotao = 5;
  const uint8_t tamanhoTexto = 2;
  const byte espacamentoTexto = 3;
  const int espacamento = (L_display-nC*lBotao)/(nC+1);
  const uint16_t corBotao = CYAN;
  const uint16_t corTexto = BLACK;

  for(int l = 0; l < nL; l++){
    for(int c = 0; c < nC; c++){
      if(touch[0].x >=(c+1)*espacamento+c*lBotao-(espacamento/2) && touch[0].x <= (c+1)*espacamento+c*lBotao+(espacamento/2)+lBotao){
        if(touch[0].y >= (l+1)*espacamento+l*hBotao-(espacamento/2) && touch[0].y <= (l+1)*espacamento+l*hBotao+(espacamento/2)+hBotao){
          if(touch[0].alive){
            touch[0].alive = false;
            touch[0].millisDesativa = millis();
            posIdSelecionado = l*nC+c;
            id_selecionado = can_ids_hex[posIdSelecionado];
            Serial.println(id_selecionado);
            telaPlot = true;
            telaInicial = false;
          }
        }
      }
    }
  }

  if(telaPlot){
    return;
  }

  gfx->setTextSize(tamanhoTexto);
  gfx->setTextColor(corTexto);
  

  for(int l = 0; l < nL; l++){
    for(int c = 0; c < nC; c++){
      gfx->fillRoundRect((c+1)*espacamento+c*lBotao,(l+1)*espacamento+l*hBotao,lBotao,hBotao,raioBotao,corBotao);
      gfx->setCursor((c+1)*espacamento+c*lBotao+espacamentoTexto,(l+1)*espacamento+l*hBotao+espacamentoTexto);
      gfx->print(can_ids[l*nC+c]);
    }
  }
}

bool plotBotaoVoltar(){ //retorna TRUE se o botao for pressionado
  const int x0 = 8;
  const int y0 = 8;
  const int l = 30;
  const int h = 30;
  const int margemTouch = 5;
  uint16_t cor = LIGHTGREY;
  gfx->fillTriangle(x0+l,y0,x0+l,y0+h,x0,y0+h/2,cor);

  if(touch[0].x >= x0 - margemTouch && touch[0].x <= x0 + l + margemTouch){
    if(touch[0].y >= y0 - margemTouch && touch[0].y <= y0 + h + margemTouch){
      if(touch[0].alive){
        touch[0].millisDesativa = millis();
        touch[0].alive = false;
        //Serial.println("Botao voltar!!");
        touch[0].alive = false;
        return true;
      }
    }
  }
  return false;
}

void indicadoresStatus(){
  int larguraStatus = 25;
  int espacoStatus = 8;
  int y_cursor = H_display - 7;
    if(millis() - millisUltimoTX < 3000){
      gfx->fillRoundRect(0,H_display - 10,larguraStatus,10,5,GREEN);
      gfx->setTextSize(0);
      gfx->setTextColor(BLACK);
      gfx->setCursor(7,y_cursor);
      gfx->print("TX");
    }else{
      gfx->fillRoundRect(0,H_display - 10,larguraStatus,10,5,RED);
      gfx->setTextSize(0);
      gfx->setTextColor(WHITE);
      gfx->setCursor(7,y_cursor);
      gfx->print("TX");
    }

    int offset_CAN = larguraStatus + espacoStatus;
    if(millis() - millisUltimoCAN < 1000){
      gfx->fillRoundRect(0 + offset_CAN,H_display - 10,larguraStatus,10,5,GREEN);
      gfx->setTextSize(0);
      gfx->setTextColor(BLACK);
      gfx->setCursor(4 + offset_CAN,y_cursor);
      gfx->print("CAN");
    }else{
      gfx->fillRoundRect(0 + offset_CAN,H_display - 10,larguraStatus,10,5,RED);
      gfx->setTextSize(0);
      gfx->setTextColor(WHITE);
      gfx->setCursor(4 + offset_CAN,y_cursor);
      gfx->print("CAN");
    }

    int offset_SD = 2*larguraStatus + 2*espacoStatus;
    if(SD_funcional){
      gfx->fillRoundRect(0 + offset_SD,H_display - 10,larguraStatus,10,5,GREEN);
      gfx->setTextSize(0);
      gfx->setTextColor(BLACK);
      gfx->setCursor(6 + offset_SD,y_cursor);
      gfx->print("SD");
    }else{
      gfx->fillRoundRect(0 + offset_SD,H_display - 10,larguraStatus,10,5,RED);
      gfx->setTextSize(0);
      gfx->setTextColor(WHITE);
      gfx->setCursor(6 + offset_SD,y_cursor);
      gfx->print("SD");
    }

    int offset_GPS = 3*larguraStatus + 3*espacoStatus;
    if(GPS_funcional){
      if(millis() - millisUltimoGPS > 10000){
        GPS_funcional = false;
      }
      gfx->fillRoundRect(0 + offset_GPS,H_display - 10,larguraStatus,10,5,GREEN);
      gfx->setTextSize(0);
      gfx->setTextColor(BLACK);
      gfx->setCursor(6 + offset_GPS,y_cursor);
      gfx->print("GPS");
    }else{
      gfx->fillRoundRect(0 + offset_GPS,H_display - 10,larguraStatus,10,5,RED);
      gfx->setTextSize(0);
      gfx->setTextColor(WHITE);
      gfx->setCursor(6 + offset_GPS,y_cursor);
      gfx->print("GPS");
    }
}

void drawBotaoserverAP(){
  int l = 95;
  int h = 20;
  int pos_x = L_display - l - 4;
  int pos_y = H_display - h - 4;

  gfx->fillRoundRect(pos_x,pos_y,l,h,5,DARKGREEN);
  gfx->setCursor(pos_x+5,pos_y+5);
  gfx->setTextSize(1);
  gfx->setTextColor(BLACK);
  gfx->print("Exportar Dados");

  if(verificaTouch(pos_x,pos_y,l,h,5)){
    telaExport = true;
    telaInicial = false;
    startAP();
    interfaceExportData();
    //Serial.println("Wifi touch");
  }
}

//Grid plots tela inicial

int x0_grid = 5;
int y0_grid = 80;
int L_grid = L_display - 2*x0_grid;
int H_grid = H_display - y0_grid - 40;
int espacamento = 8;
int L_vertical = 60;
int L_horizontal = 170;
uint16_t cor_fundo_mostradores = DARKGREY;

void plotAcelerador(){
  int acelerador_max = 100; //valor convertido
  float a_acelerador = 0.41841004184;
  float b_acelerador = -6.69456066945;
  int x0 = x0_grid;
  int y0 = y0_grid;
  int L = L_vertical;
  int H = H_grid;
  float acel_conv = a_acelerador*acelerador + b_acelerador;
  int H_ativo = int(acel_conv * H/acelerador_max);
  if (H_ativo < 0){
    H_ativo = 0;
  }else if(H_ativo > H){
    H_ativo = H;
  }
  gfx->fillRect(x0,y0,L,H,cor_fundo_mostradores);
  gfx->fillRect(x0,y0+H-H_ativo,L,H_ativo,CYAN);
  printDisplay(x0+4,y0+int(H/2),3,BLACK,"");
  gfx->print(int(acel_conv));
  gfx->print("%");
}

void plorRotacao(){
  int rotacao_max = 7000;
  float rotacao_rpm = rotacao/10;
  int x0 = x0_grid + 60 + espacamento;
  int y0 = y0_grid;
  int L = L_horizontal;
  int L_ativo = int(L*rotacao_rpm/rotacao_max);
  int H = (H_grid - espacamento)/2;
  uint16_t cor_rotacao = GREEN;

  if(L_ativo > L){
    L_ativo = L;
    cor_rotacao = RED;
  }else if(rotacao_rpm > 2500){
    cor_rotacao = escala_cor_float(GREEN, RED, (rotacao_rpm - 2500) / (rotacao_max - 2500));
    Serial.println(cor_rotacao);
  }else if(L_ativo < 0){
    L_ativo = 0;
  }

  gfx->fillRect(x0,y0,L,H,cor_fundo_mostradores);
  gfx->fillRect(x0,y0,L_ativo,H,cor_rotacao);
  printDisplay(x0+20,y0+int(H/2),3,BLACK,"");
  gfx->print(int(rotacao_rpm));
  gfx->print(" rpm");
}

void plotVelocidade(){
  int x0 = x0_grid + 60 + espacamento;
  int y0 = y0_grid + (H_grid + espacamento)/2;
  int L = L_horizontal;
  int L_ativo = int(L*velocidade/velocidade_max);
  int H = (H_grid - espacamento)/2;
  gfx->fillRect(x0,y0,L,H,cor_fundo_mostradores);
  gfx->fillRect(x0,y0,L_ativo,H,BLUE);
  printDisplay(x0+20,y0+int(H/2),3,BLACK,"");
  gfx->print(int(velocidade/100));
  gfx->print(" Km/h");

  if(L_ativo > L){
    L_ativo = L;
  }else if(L_ativo < 0){
    L_ativo = 0;
  }

  int x_odom = L_display/2;
  int y_odom = H_display - 15;
  int H_odom = H_display - y_odom;
  int L_odom = 100;
  gfx->fillRect(x_odom,y_odom,L_odom,H_odom, BLACK);
  printDisplay(x_odom,y_odom, 2, WHITE, "");
  gfx->print(int(odom_parcial));
  gfx->print( ",");
  int decimal = int(1000*(odom_parcial-(int(odom_parcial))));
  if(decimal < 100) gfx->print("0");
  if(decimal < 10) gfx->print("0");
  gfx->print(decimal);
  gfx->print(" km");
}

void plotTemperatura(){
  //int temperatura_max = 140;
  //int temperatura_conv = 100; //Valor equivalente da temperatura máxima
  uint16_t cor_temperatura = ORANGE;
  int max_temp = 120; //graus, temperatura ja convertida
  // float a_temp = 0.952380952;
  // float b_temp = -33.333333333;
  int H = H_grid;
  int L = L_vertical;
  int x0 = x0_grid + L_grid - L;
  int y0 = y0_grid;
  //float temp_graus = a_temp*temperatura + b_temp;
  float temp_graus = temperatura - 40;
  int H_ativo = int(H*temp_graus/max_temp);
  if(H_ativo > H){
    H_ativo = H;
    cor_temperatura = RED;
  }else if(temp_graus > 90){
    cor_temperatura = escala_cor_float(ORANGE, RED, (temp_graus - 90) / (max_temp - 90));
  }else if( H_ativo < 0){
    H_ativo = 0;
  }
  gfx->fillRect(x0,y0,L,H,cor_fundo_mostradores);
  gfx->fillRect(x0,y0+H-H_ativo,L,H_ativo,cor_temperatura);
  printDisplay(x0+4,y0+int(H/2),3,BLACK,"");
  gfx->print(int(temp_graus));
  //gfx->print(" C");

}

void plotGforces(){
  if(millis() - millis_aceleracao < 100){
    return;
  }
  millis_aceleracao = millis();
  int R = H_grid/2;
  int r_marcador = 4;
  int x_c = x0_grid + L_vertical + L_horizontal + 2*espacamento + R;
  int y_c = y0_grid + H_grid/2;

  uint16_t cor_borda = WHITE;
  uint16_t cor_marcador = RED;
  
  float a_max = 4; // m/s2

  if(ax > a_max){
    ax = a_max;
  }else if(ax < -a_max){
    ax = -a_max;
  }
  if(ay > a_max){
    ay = a_max;
  }else if(ay < -a_max){
    ay = -a_max;
  }
  int d_x = ax * R / a_max;
  int d_y = -ay * R / a_max;
  int d_modulo = sqrt(d_x*d_x + d_y*d_y);

  if(d_modulo > R){
    d_x = d_x * R / d_modulo;
    d_y = d_y * R / d_modulo;
  }

  gfx->fillCircle(x_c,y_c,R,cor_borda);
  gfx->fillCircle(x_c,y_c,R-2,cor_fundo_mostradores); //preenche fundo
  // gfx->drawCircle(x_c,y_c,R,cor_borda);
  // gfx->drawCircle(x_c,y_c,R - 1,cor_borda);
  // gfx->drawCircle(x_c,y_c,R - 2,cor_borda);
  gfx->fillCircle(x_c + d_x, y_c + d_y, r_marcador, cor_marcador);
}

void setup() {
  Serial.begin(115200);
  Serial.println("\n=== ESP32-S3 CAN Logger ===");
  millis();
  Wire.begin(I2C_SDA, I2C_SCL, 400000);  // inicializa touch i2c

  // Initialize Queue
  canQueue = xQueueCreate(1000, sizeof(struct_message));

  xTaskCreatePinnedToCore(
    loggingTask,
    "CANLogger",
    4096,   // stack size — increase if you get stack overflows
    NULL,
    1,      // priority
    NULL,
    1       // core 1 (core 0 handles Wi-Fi)
  );

  inicializaDisplay();
  
  inicializaSD();

  // for(int i = 0; i < 1000; i++){
  //   for(int k = 0; k < 8; k++){
  //     //dados_id_selecionado[i][k] = (int)100*meu_seno(10*k*i);
  //     dados_id_selecionado[i][k] = 100*k+i;
  //   }
  // }

  gfx->setTextSize(2);

  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
  }

  esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));
  delay(10);
  Serial.println("Fim setup");
}

void loop() {
  struct_message loggingPacket;
  if(readGT911()){
    atualizaDisplay = true;
  }

  // if(millis() - millisAtualizacaoDisplay > 60000){
  //   atualizaDisplay = true;
  // }
  if(millis() - millisTelemetria > 200 && telaInicial){
    millisTelemetria = millis();

    indicadoresStatus();

    plotAcelerador();
    plorRotacao();
    plotVelocidade();
    plotTemperatura();
    plotGforces();
  }


  if(atualizaDisplay && millis() - millisAtualizacaoDisplay >= 100){
    atualizaDisplay = false;
    millisAtualizacaoDisplay = millis();
    gfx->fillScreen(BLACK);

    if(telaInicial){
      plotEnderecosCan();
      drawBotaoserverAP();
      indicadoresStatus();

      plotAcelerador();
      plorRotacao();
      plotVelocidade();
      plotTemperatura();
      plotGforces();

    }else if(telaPlot){
      plotGrafico();
      atualizaDisplay = true; 
      if(plotBotaoVoltar()){
        telaPlot = false;
        telaInicial = true;
        //atualizaDisplay = true;
      }
    }else if(telaExport){
      interfaceExportData();
      if(plotBotaoVoltar()){
        telaExport = false;
        telaInicial = true;
        atualizaDisplay = true;
      }
    }

    // Ponteiro touch
    for (int i = 0; i < 5; i++){
      if(millis() - touch[i].millis <= touch[i].duracaoPonteiro){
        gfx->fillCircle(touch[i].x,touch[i].y,5,LIGHTGREY); 
        gfx->drawCircle(touch[i].x,touch[i].y,5,WHITE);
      }
    }
  }
}