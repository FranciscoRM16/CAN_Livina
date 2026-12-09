#include <WiFi.h>
#include <ESPAsyncWebServer.h>

AsyncWebServer server(80);
bool apActive = false;

void startAP() {
  if (apActive) return;

  // Muda para AP+STA sem derrubar o ESP-NOW
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP("ESP32-CAN-Data", "12345678", 1); // canal 1 — deve ser o mesmo do ESP-NOW

  // Registra as rotas só na primeira vez
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
    String html = "<h2>Arquivos no SD</h2><ul>";
    File root = SD.open("/");
    File file = root.openNextFile();
    while (file) {
      String name = String(file.name());
      html += "<li><a href='/download?f=" + name + "'>" + name + "</a></li>";
      file = root.openNextFile();
    }
    html += "</ul>";
    html += "<br><a href='/stop'>Desligar AP</a>"; // botão para desligar
    req->send(200, "text/html", html);
  });

  server.on("/download", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!req->hasParam("f")) { req->send(400, "text/plain", "Param ausente"); return; }
    String filename = "/" + req->getParam("f")->value();
    if (!SD.exists(filename)) { req->send(404, "text/plain", "Não encontrado"); return; }
    req->send(SD, filename, "text/csv", true);
  });

  // Rota para desligar o AP pela interface
  server.on("/stop", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "text/html", "<h3>AP desligado. Pode desconectar.</h3>");
    stopAP(); // agenda o desligamento
  });

  server.begin();
  apActive = true;
  Serial.println("AP iniciado: " + WiFi.softAPIP().toString());
}

void stopAP() {
  if (!apActive) return;

  server.end();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA); // volta ao modo original do ESP-NOW
  apActive = false;
  Serial.println("AP desligado, ESP-NOW restaurado.");
}