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
#include <Arduino_GFX_Library.h>
#include <Wire.h>

// Touch display
#define I2C_SDA 19
#define I2C_SCL 20
#define RST_PIN 38
#define TOUCH_ADDR 0x5D

#define MAX_x 65024
#define MAX_y 65281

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
unsigned long int millisAtualizacaoDisplay = 0;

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

const char* can_ids[] = {
  "1f9", "2de", "5c5", "5e4", "35d", "60d", "161", "181", 
  "215", "216", "280", "300", "355", "358", "500", "511", 
  "551", "625"
};

const uint32_t can_ids_hex[] = {
  0x1F9, 0x2DE, 0x5C5, 0x5E4, 0x35D, 0x60D, 0x161, 0x181, 
  0x215, 0x216, 0x280, 0x300, 0x355, 0x358, 0x500, 0x511, 
  0x551, 0x625
};
#define N_ids 18

typedef struct struct_message {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
    unsigned long timestamp; // Added timestamp to the struct
} struct_message;

struct_message incomingReadings;

QueueHandle_t canQueue;

int posIdSelecionado = 0;
uint32_t id_selecionado = 280;
byte bytes_selecionados [8] = {0,0,0,0,0,0,0,0};
#define N_dados_salvos 1000
uint8_t dados_id_selecionado[N_dados_salvos][8];
uint8_t dados_id_selecionado_1[N_dados_salvos][8];
int indice_dados_id = 0;

volatile unsigned long int millisUltimoCAN = 0;
volatile unsigned long int millisUltimoTX = 0;
volatile bool SD_funcional = false;

bool appendFile(fs::FS &fs, const char * path, String message) {
  File file = fs.open(path, FILE_APPEND);
  if(!file) return false;
  file.println(message);
  file.close();
  return true;
}

void salva_dados(struct_message packet_recebido){
  if(packet_recebido.id == id_selecionado){
    for(int i = 0; i < 8; i++){
      dados_id_selecionado[indice_dados_id][i] = packet_recebido.data[i];
      indice_dados_id++;
      if(indice_dados_id > N_dados_salvos - 1){
        indice_dados_id = 0;
      }
    }
  }
}

// CALLBACK: Fast and minimal
void OnDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len) {
  struct_message packet;
  memcpy(&packet, incomingData, sizeof(packet));

  if(packet.id = 0xffff){
    millisUltimoTX = millis();
  }else{
    millisUltimoCAN = millis();
    millisUltimoTX = millis();
    salva_dados(packet);
    // Push to queue. "0" means don't wait if the queue is full.
    xQueueSend(canQueue, &packet, 0);
  }
}

void inicializaSD(){
  if (!SD.begin()) {
    Serial.println("SD Card Mount Failed");
    gfx->println("Falha ao ler SD");
    while(1); // Don't proceed without SD
  }

  // Create Header
  if (!SD.exists("/can_log.csv")) {
    appendFile(SD, "/can_log.csv", "Timestamp,ID,Len,Data");
  }

  appendFile(SD, "/can_log.csv", "# SESSION_START");
}

uint16_t rgb(uint8_t r, uint8_t g, uint8_t b){
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

void inicializaDisplay(){
  #ifdef TFT_BL
    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, HIGH);
  #endif

  gfx->begin();
  gfx->fillScreen(rgb(200,100,100));

  gfx->setCursor(120,100);
  gfx->setTextSize(6);
  gfx->setTextColor(WHITE);
  gfx->print("LIVINA");

}

void loggingTask(void* pvParameters) {
  struct_message loggingPacket; // declare your struct type here
  for (;;) {
    // portMAX_DELAY is fine here — this task is ALLOWED to block
    if (xQueueReceive(canQueue, &loggingPacket, portMAX_DELAY)) {
      String dataString = String(loggingPacket.timestamp) + "," +
                          String(loggingPacket.id, HEX) + "," +
                          String(loggingPacket.len);

      for (int i = 0; i < loggingPacket.len; i++) {
        dataString += ",";
        if (loggingPacket.data[i] < 0x10) dataString += "0";
        dataString += String(loggingPacket.data[i], HEX);
      }

      if(appendFile(SD, "/can_log.csv", dataString)){
        SD_funcional = true;
      }else{
        SD_funcional = false;
      }
      Serial.println("Logged: " + dataString);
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
  int max_y = 0;
  Serial.println("Drawing");

  for(int j = 0; j <= amostras; j++){
    int indice = indice_dados_id - j;
    if (indice < 0){
      indice+= N_dados_salvos;
    }
    if(dados_id_selecionado[indice][byte_selecionado] > max_y){
      max_y = dados_id_selecionado[indice][byte_selecionado];
    }
  }

  // Apenas plota os pontos
  if(amostras >= l_plot){
    for(int t = 0; t <= amostras; t++){
      int indice_t = indice_dados_id-t;
      if(indice_t < 0){
        indice_t += N_dados_salvos;
      }
      float x_pixel = x0_plot+margem_eixos_plot+l_plot_util-((float)(t*l_plot_util)/(float)amostras);
      float y_pixel = y0_plot+h_plot_util+margem_eixos_plot-((float)(h_plot_util*dados_id_selecionado[indice_t][byte_selecionado])/(float)max_y);
      Serial.print(x_pixel);
      Serial.println("  ");
      Serial.println(y_pixel);
      gfx->drawPixel((int)x_pixel,(int)y_pixel,cor_plot);
    }
  }else{
    float x_pixel_1 = x0_plot+margem_eixos_plot+l_plot_util; // t=0
    float y_pixel_1 = y0_plot+h_plot_util+margem_eixos_plot-((float)(h_plot_util*dados_id_selecionado[indice_dados_id][byte_selecionado])/(float)max_y); // t=0

    for(int t = 0; t <= amostras; t++){
      int indice_t = indice_dados_id-t;
      if(indice_t < 0){
        indice_t += N_dados_salvos;
      }
      float x_pixel = x0_plot+margem_eixos_plot+l_plot_util-((float)(t*l_plot_util)/(float)amostras);
      float y_pixel = y0_plot+h_plot_util+margem_eixos_plot-((float)(h_plot_util*dados_id_selecionado[indice_t][byte_selecionado])/(float)max_y);
      // Serial.print(x_pixel);
      // Serial.print("  ");
      // Serial.println(y_pixel);
      gfx->drawLine(x_pixel,y_pixel,x_pixel_1,y_pixel_1,cor_plot);
      x_pixel_1 = x_pixel;
      y_pixel_1 = y_pixel;
    }
  }
}

void plotGrafico(){
  int amostras_t = 100;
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

double meu_seno(double x) {
  // Constante PI
  //const double PI = 3.14159265358979323846;

  // 1. Reduz x para o intervalo [-2*PI, 2*PI]
  x = x - (int)(x / (2.0 * PI)) * (2.0 * PI);

  // 2. Reduz para [-PI, PI]
  if (x > PI)  x -= 2.0 * PI;
  if (x < -PI) x += 2.0 * PI;

  // 3. Série de Taylor (7 termos — erro < 1e-14 no intervalo [-PI, PI])
  double term   = x;      // primeiro termo: x^1 / 1!
  double result = x;

  for (int n = 1; n <= 7; n++) {
    term   *= -x * x / ((2*n) * (2*n + 1));  // multiplica pelo próximo fator
    result += term;
  }

  return result;
}

bool telaPlot = false;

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
            posIdSelecionado = l*nL+c;
            id_selecionado = can_ids_hex[posIdSelecionado];
            telaPlot = true;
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
      gfx->print(can_ids[l*nL+c]);
    }
  }

  
  Serial.println("plotEnderecosCan");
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

void setup() {
  Serial.begin(115200);
  Serial.println("\n=== ESP32-S3 CAN Logger ===");
  millis();
  Wire.begin(I2C_SDA, I2C_SCL, 400000);  // inicializa touch i2c

  // Initialize Queue
  canQueue = xQueueCreate(20, sizeof(struct_message));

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

  for(int i = 0; i < 1000; i++){
    for(int k = 0; k < 8; k++){
      //dados_id_selecionado[i][k] = (int)100*meu_seno(10*k*i);
      dados_id_selecionado[i][k] = 100*k+i;
    }
  }

  gfx->setTextSize(2);

  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
  }

  esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));
  delay(500);
  Serial.println("Fim setup");
}

void loop() {
  struct_message loggingPacket;
  readGT911();


  //*********************************** */
  if(millis() - millisAtualizacaoDisplay > 1000){
    atualizaDisplay = true;
    millisAtualizacaoDisplay = millis();
  }

  if(telaPlot){
    plotGrafico();
    if(plotBotaoVoltar()){
      telaPlot = false;
    } 
  }

  if(readGT911()){
    atualizaDisplay = true;
  }

  if(atualizaDisplay){
    atualizaDisplay = false;
    gfx->fillScreen(BLACK);

    // Conexão com CAN transmitter, rede CAN
    int larguraStatus = 25;
    int espacoStatus = 8;
    if(millis() - millisUltimoTX < 3000){
      gfx->fillRoundRect(0,H_display - 10,larguraStatus,10,5,GREEN);
      gfx->setTextSize(0);
      gfx->setTextColor(BLACK);
      gfx->setCursor(7,H_display-8);
      gfx->print("TX");
    }else{
      gfx->fillRoundRect(0,H_display - 10,larguraStatus,10,5,RED);
      gfx->setTextSize(0);
      gfx->setTextColor(WHITE);
      gfx->setCursor(7,H_display-8);
      gfx->print("TX");
    }

    int offset_CAN = larguraStatus + espacoStatus;
    if(millis() - millisUltimoCAN < 1000){
      gfx->fillRoundRect(0 + offset_CAN,H_display - 10,larguraStatus,10,5,GREEN);
      gfx->setTextSize(0);
      gfx->setTextColor(BLACK);
      gfx->setCursor(4 + offset_CAN,H_display-8);
      gfx->print("CAN");
    }else{
      gfx->fillRoundRect(0 + offset_CAN,H_display - 10,larguraStatus,10,5,RED);
      gfx->setTextSize(0);
      gfx->setTextColor(WHITE);
      gfx->setCursor(4 + offset_CAN,H_display-8);
      gfx->print("CAN");
    }

    int offset_SD = 2*larguraStatus + 2*espacoStatus;
    if(SD_funcional){
      gfx->fillRoundRect(0 + offset_SD,H_display - 10,larguraStatus,10,5,GREEN);
      gfx->setTextSize(0);
      gfx->setTextColor(BLACK);
      gfx->setCursor(6 + offset_SD,H_display-8);
      gfx->print("SD");
    }else{
      gfx->fillRoundRect(0 + offset_SD,H_display - 10,larguraStatus,10,5,RED);
      gfx->setTextSize(0);
      gfx->setTextColor(WHITE);
      gfx->setCursor(6 + offset_SD,H_display-8);
      gfx->print("SD");
    }

    //plotEnderecosCan();
    if(!telaPlot){
      plotEnderecosCan();
    }
    for (int i = 0; i < 5; i++){
      if(millis() - touch[i].millis <= touch[i].duracaoPonteiro){
        gfx->fillCircle(touch[i].x,touch[i].y,5,LIGHTGREY); 
      }
    }
    delay(50);
  }
  
}