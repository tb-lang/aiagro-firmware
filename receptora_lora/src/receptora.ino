/**
 * RECEPTORA LORA - AI AGRO ESP32 + RA-02 (GENERICA + OTA)
 *
 * 1 source serve TODAS as receptoras. O que muda por dispositivo vem via
 * build_flags no platformio.ini:
 *   -DDEVICE_CODIGO         ex: "UNIUBE_PIVOT_RECEPTORA"
 *   -DESTACAO_ESPERADA      ex: "UNIUBE_PIVOT_EST1" (filtro de origem LoRa)
 *   -DDISP_ID_ESTACAO       UUID do dispositivo estacao no Supabase
 *   -DDISP_ID_RECEPTORA     UUID do dispositivo receptora no Supabase
 *   -DWIFI_SSID / -DWIFI_PASS
 *
 * OTA: checa GitHub no boot e a cada 6h. So atualiza pra cima (VERSAO_NUM).
 *
 * PINOS (Placa AI Agro): LoRa SCK 18 | MISO 19 | MOSI 23 | SS 5 | RST 14 | DIO0 27 | LED 2
 *
 * ---------------------------------------------------------------------------
 * v15 (15/dez/2026) — watchdog x HTTPS
 *   Erro da v14: watchdog de 120 s e o handshake TLS do WiFiClientSecure tem
 *   timeout padrao de 120 s, sem alimentar o WDT no meio. Com WiFi fraco o ESP
 *   podia reiniciar no meio do HTTPS (OTA, POST) e nunca postar nada.
 *   Correcao: toda conexao HTTPS usa handshake de no maximo 20 s e conexao de
 *   10 s (prepararTLS/prepararHTTP) e o WDT e alimentado antes de cada chamada.
 *   Pior caso por chamada ~40 s, bem abaixo dos 120 s do WDT.
 * ---------------------------------------------------------------------------
 * v14 (07/dez/2026) — "so manda quando alguem liga" (Bela Vista)
 *
 * O banco mostrou (receptora e3ec937e, Bela):
 *   - heartbeat diario 17:33 de 07/11 a 21/11, depois SOME;
 *   - boot de 29/11 ~15:51 sem heartbeat, 30/11 sem heartbeat, 01/12 15:52 ok;
 *   - rajadas de 6 pacotes chegando com 1, 2 ou 4 (30/11: 1 de 6);
 *   - WiFi da receptora em 11-28% (~ -85 dBm): rede no limite.
 * Erros da v13 que explicam isso:
 *   1. Heartbeat: 1 tentativa de WiFi de 8 s. Falhou -> espera 24 h
 *      (ultimaBateria = millis() mesmo na falha). Receptora fica invisivel dias.
 *   2. Pacote de estacao: se o WiFi falha, o pacote e PERDIDO. Sem fila.
 *   3. Radio: LoRa.parsePacket() poe o SX1278 em standby depois de cada pacote
 *      e em RX_SINGLE (escuta ~100 ms e desliga) entre as chamadas. Durante o
 *      POST (ate 3 x 8 s de WiFi + TLS) o radio estava SURDO.
 *   4. Radio nunca e reconfigurado. Se o SX1278 resetar (picada de tensao no
 *      3,3 V quando o WiFi liga, brownout desligado), ele volta em FSK/434 MHz
 *      e o parsePacket nao consegue voltar pra LoRa (o bit LongRange so muda
 *      em SLEEP). Fica surdo ate alguem desligar e ligar.
 *   5. Sem watchdog: ESP travado (WiFi/TLS) so volta religando.
 *   6. WiFi.disconnect(true, true) apagava a config de WiFi da flash a cada
 *      pacote (gasto de flash a toa).
 * O que a v14 faz:
 *   - FILA em RAM (40 linhas): pacote e heartbeat entram na fila e so saem
 *     depois do HTTP 201. Retenta a cada 5 min.
 *   - Hora real da leitura: sincroniza NTP quando tem WiFi e manda
 *     recebido_em = hora em que o pacote CHEGOU no radio (nao a hora do POST).
 *     Sem NTP ainda, deixa o banco carimbar (now()).
 *   - WiFi: ate 3 tentativas de 15 s, resetando o radio WiFi entre elas.
 *   - LoRa em RX CONTINUO de verdade: le o flag RxDone por SPI e volta pro
 *     RX continuo logo depois de copiar o pacote, ANTES do WiFi.
 *   - Saude do LoRa a cada 60 s (registro de versao e modo). Errado -> reinicia
 *     o radio. Nao voltou -> reinicia o ESP.
 *   - Watchdog de 120 s (OTA ganha 10 min).
 *   - Reinicio preventivo: depois de 24 h ligado (fila vazia e sem pacote nos
 *     ultimos 5 min) ou 6 h tentando postar sem conseguir.
 * ---------------------------------------------------------------------------
 */
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <ArduinoJson.h>
#include <esp_task_wdt.h>
#include <time.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ====== Versao do firmware (sincronizar com arquivo VERSION do repo) ======
#define VERSAO_FW "15"
#define VERSAO_NUM 15

// Clock da CPU: 80 MHz desde a v13 (~20-25 mA em repouso; 80 e o piso do WiFi).
#ifndef CPU_MHZ
  #define CPU_MHZ 80
#endif

// ====== Config por dispositivo (defaults; sobrescritos por build_flags) ======
#ifndef DEVICE_CODIGO
  #define DEVICE_CODIGO "UNIUBE_PIVOT_RECEPTORA"
#endif
#ifndef ESTACAO_ESPERADA
  #define ESTACAO_ESPERADA "UNIUBE_PIVOT_EST1"
#endif
#ifndef DISP_ID_ESTACAO
  #define DISP_ID_ESTACAO "19ac767a-1c2a-4257-a7fa-0afdea4b9b27"
#endif
#ifndef DISP_ID_RECEPTORA
  #define DISP_ID_RECEPTORA "c84191fb-21cb-45b0-985e-69e137c2e8ad"
#endif
#ifndef WIFI_SSID
  #define WIFI_SSID "Ap6401-2G"
#endif
#ifndef WIFI_PASS
  #define WIFI_PASS "21012003"
#endif

// ====== Multi-estacao: mapa origem -> UUID Supabase ======
struct EstacaoMap {
  const char* origem;
  const char* uuid;
};
static const EstacaoMap ESTACOES_ATENDIDAS[] = {
#ifdef MULTI_ESTACOES
  { "UNIUBE_LORA_CAFE",  "92c33471-df32-487e-a895-f044fa280def" },
  { "UNIUBE_PIVOT_EST1", "19ac767a-1c2a-4257-a7fa-0afdea4b9b27" },
#else
  { ESTACAO_ESPERADA, DISP_ID_ESTACAO },
  #ifdef TESTE_FAZENDA_EST2
  // Estacao secundaria pra TESTE DE ALCANCE LoRa (mesmo UUID; distinguir por versao_fw).
  { "FAZENDA_EST2", DISP_ID_ESTACAO },
  #endif
#endif
};
static const int NUM_ESTACOES = sizeof(ESTACOES_ATENDIDAS)/sizeof(ESTACOES_ATENDIDAS[0]);

const char* getDispIdFor(const char* origem) {
  for (int i = 0; i < NUM_ESTACOES; i++) {
    if (strcmp(origem, ESTACOES_ATENDIDAS[i].origem) == 0) return ESTACOES_ATENDIDAS[i].uuid;
  }
  return NULL;
}

// ====== Pinos ======
#define LORA_SCK   18
#define LORA_MISO  19
#define LORA_MOSI  23
#define LORA_SS     5
#define LORA_RST   14
#define LORA_DIO0  27
#define LED_PIN     2
#define VOLT_PIN   34   // ADC1_CH6 — divisor da bateria 12V da receptora

// ====== Registros do SX1278 usados na checagem de saude ======
#define REG_OP_MODE_SX     0x01
#define REG_IRQ_FLAGS_SX   0x12
#define REG_VERSION_SX     0x42
#define IRQ_RX_DONE_SX     0x40
#define OPMODE_LORA_RXCONT 0x85   // LongRange (0x80) + RX continuo (0x05)

// ====== Endpoints fixos ======
const char* GOOGLE_SCRIPT_URL =
  "https://script.google.com/macros/s/AKfycby9tF9b7n79DXCQ8qT47U_0Ao-9eiUhsNe6iDo8579LLQOscyLphv2C4UxR7Y6Orn3P/exec";
const char* SUPABASE_URL = "https://bwtotmprzmldczafjhrg.supabase.co/rest/v1/leituras";
const char* SUPABASE_ANON_KEY =
  "eyJhbGciOiJIUzI1NiIsInR5cCI6IkpXVCJ9.eyJpc3MiOiJzdXBhYmFzZSIsInJlZiI6ImJ3dG90bXByem1sZGN6YWZqaHJnIiwicm9sZSI6ImFub24iLCJpYXQiOjE3NzgwNzI0MjAsImV4cCI6MjA5MzY0ODQyMH0.-ZiY9JSdsUoCC2dSsesYemH-vN61Gl5odX9XrRxc-jo";

// ====== URLs OTA (derivadas do DEVICE_CODIGO) ======
const char* OTA_URL_VERSION =
  "https://raw.githubusercontent.com/tb-lang/aiagro-firmware/main/receptora_lora/VERSION";
const String OTA_URL_BINARIO =
  String("https://raw.githubusercontent.com/tb-lang/aiagro-firmware/main/receptora_lora/builds/")
  + DEVICE_CODIGO + ".bin";

// ====== Tempos ======
const unsigned long INTERVALO_OTA_MS      = 6UL * 3600UL * 1000UL;   // 6 h
#ifndef INTERVALO_BATERIA_H
  #define INTERVALO_BATERIA_H 24
#endif
const unsigned long INTERVALO_BATERIA_MS  = (unsigned long)INTERVALO_BATERIA_H * 3600UL * 1000UL;
const unsigned long INTERVALO_RETENTA_MS  = 5UL * 60UL * 1000UL;     // fila: retenta a cada 5 min
const unsigned long INTERVALO_SAUDE_MS    = 60UL * 1000UL;           // checa o radio a cada 60 s
const unsigned long REINICIO_PREVENTIVO_MS = 24UL * 3600UL * 1000UL; // 24 h ligado
const unsigned long SEM_POST_MAX_MS       = 6UL * 3600UL * 1000UL;   // 6 h tentando sem conseguir
const unsigned long QUIETO_ANTES_REINICIO_MS = 5UL * 60UL * 1000UL;  // nao reinicia no meio de rajada
const unsigned long WIFI_TIMEOUT_MS       = 15000UL;
const int           WIFI_TENTATIVAS       = 3;
const int           WDT_SEGUNDOS          = 120;
const int           WDT_SEGUNDOS_OTA      = 600;

unsigned long ultimaCheckOTA   = 0;
unsigned long ultimaBateria    = 0;
unsigned long ultimaRetenta    = 0;
unsigned long ultimaSaude      = 0;
unsigned long ultimoPostOK     = 0;   // ultimo HTTP 201
unsigned long ultimoPacoteLoRa = 0;
bool          relogioOK        = false;

// ====== Estatistica ======
uint32_t totalRecebidos = 0;
uint32_t totalIgnorados = 0;
uint32_t totalSupabaseOK = 0, totalSupabaseFalha = 0;
uint32_t totalDescartados = 0;
uint32_t totalReinitLoRa = 0;

// ====== Fila de envio (RAM) ======
// Cada item e o JSON pronto pro Supabase, menos o recebido_em, que e
// calculado na hora do POST a partir de quando o pacote chegou.
#define FILA_MAX 40
struct ItemFila {
  String json;          // JSON sem recebido_em
  time_t epochChegada;  // hora UTC em que chegou (0 = relogio ainda nao sincronizado)
  unsigned long msChegada;
};
ItemFila fila[FILA_MAX];
int filaIni = 0, filaQtd = 0;

void alimentarWDT() { esp_task_wdt_reset(); }

// v15: limites de tempo do HTTPS, todos bem abaixo do WDT de 120 s.
const unsigned long TLS_HANDSHAKE_S   = 20;     // padrao do core era 120 s
const int           HTTP_CONNECT_MS   = 10000;
void prepararTLS(WiFiClientSecure& c) {
  c.setInsecure();
  c.setHandshakeTimeout(TLS_HANDSHAKE_S);
  c.setTimeout(10);                              // leitura do socket, em segundos
  alimentarWDT();
}
void prepararHTTP(HTTPClient& h, int timeoutMs) {
  h.setConnectTimeout(HTTP_CONNECT_MS);
  h.setTimeout(timeoutMs);
}

void piscarLED(int vezes, int ms) {
  for (int i = 0; i < vezes; i++) {
    digitalWrite(LED_PIN, HIGH); delay(ms);
    digitalWrite(LED_PIN, LOW); delay(ms);
  }
}

int rssiParaPct(int rssi, int rssiMin, int rssiMax) {
  if (rssi < rssiMin) rssi = rssiMin;
  if (rssi > rssiMax) rssi = rssiMax;
  return map(rssi, rssiMin, rssiMax, 0, 100);
}

// Le ADC raw da bateria (media de 4 amostras). Sempre com WiFi desligado.
uint16_t lerBateriaRaw() {
  analogSetAttenuation(ADC_11db);
  uint32_t soma = 0;
  for (int i = 0; i < 4; i++) { soma += analogRead(VOLT_PIN); delay(5); }
  return soma / 4;
}

// ====== LoRa ======
// Leitura direta de registro do SX1278 (a biblioteca nao expoe readRegister).
uint8_t loraLerRegistro(uint8_t reg) {
  SPI.beginTransaction(SPISettings(8E6, MSBFIRST, SPI_MODE0));
  digitalWrite(LORA_SS, LOW);
  SPI.transfer(reg & 0x7F);
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(LORA_SS, HIGH);
  SPI.endTransaction();
  return v;
}

bool iniciarLoRa() {
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);  delay(200);
  digitalWrite(LORA_RST, HIGH); delay(500);
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  for (int i = 1; i <= 5; i++) {
    alimentarWDT();
    if (LoRa.begin(915E6)) {
      LoRa.setSpreadingFactor(7);
      LoRa.setSignalBandwidth(125E3);
      LoRa.setCodingRate4(5);
      LoRa.receive();   // RX continuo
      Serial.println("LoRa OK (915MHz / SF7 / BW125 / CR4/5) em RX continuo");
      piscarLED(3, 100);
      return true;
    }
    Serial.printf("LoRa tentativa %d falhou\n", i);
    delay(500);
  }
  return false;
}

// Confere se o radio ainda esta em LoRa + RX continuo. Se nao estiver
// (reset por picada de tensao, travado), reconfigura. Sem volta -> reinicia.
void checarSaudeLoRa() {
  uint8_t versao = loraLerRegistro(REG_VERSION_SX);
  uint8_t modo   = loraLerRegistro(REG_OP_MODE_SX);
  if (versao == 0x12 && modo == OPMODE_LORA_RXCONT) return;

  Serial.printf("[LORA] radio fora do modo (versao=0x%02X modo=0x%02X) -> reconfigurando\n",
                versao, modo);
  totalReinitLoRa++;
  if (!iniciarLoRa()) {
    Serial.println("[LORA] nao voltou -> reiniciando o ESP");
    delay(200);
    ESP.restart();
  }
}

// ====== Relogio (NTP) ======
void sincronizarRelogio() {
  if (WiFi.status() != WL_CONNECTED) return;
  configTime(0, 0, "pool.ntp.org", "time.google.com");
  struct tm t;
  if (getLocalTime(&t, 5000)) {
    if (!relogioOK) Serial.println("[NTP] relogio sincronizado (UTC)");
    relogioOK = true;
  } else {
    Serial.println("[NTP] falhou (segue sem hora; banco carimba now())");
  }
}

time_t agoraEpoch() {
  if (!relogioOK) return 0;
  time_t t = time(nullptr);
  return (t > 1700000000) ? t : 0;
}

// ====== WiFi ======
void desligarWiFi() {
  WiFi.disconnect(true, false);   // desliga o radio, NAO apaga a config (era true,true)
  WiFi.mode(WIFI_OFF);
  delay(50);
}

bool conectarWiFi() {
  if (WiFi.status() == WL_CONNECTED) return true;
  for (int tentativa = 1; tentativa <= WIFI_TENTATIVAS; tentativa++) {
    Serial.printf("Conectando WiFi (tentativa %d/%d)", tentativa, WIFI_TENTATIVAS);
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_TIMEOUT_MS) {
      delay(250); Serial.print(".");
      alimentarWDT();
    }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("WiFi OK | IP %s | RSSI %d dBm\n",
                    WiFi.localIP().toString().c_str(), WiFi.RSSI());
      piscarLED(2, 200);
      if (!relogioOK) sincronizarRelogio();
      return true;
    }
    Serial.printf("WiFi FAIL (status %d)\n", WiFi.status());
    desligarWiFi();          // reseta o radio WiFi antes de tentar de novo
    delay(1000);
  }
  return false;
}

// ====== OTA ======
void verificarOTA() {
  if (!conectarWiFi()) {
    Serial.println("OTA: sem WiFi, pulando check");
    return;
  }
  Serial.printf("OTA: checando versao (atual: %s)...\n", VERSAO_FW);
  WiFiClientSecure client;
  prepararTLS(client);
  HTTPClient http;
  String urlVersion = String(OTA_URL_VERSION) + "?cb=" + String(esp_random());
  if (!http.begin(client, urlVersion)) {
    Serial.println("OTA: falha ao abrir URL de versao");
    return;
  }
  prepararHTTP(http, 10000);
  int code = http.GET();
  if (code != 200) {
    Serial.printf("OTA: HTTP %d ao ler VERSION, pulando\n", code);
    http.end();
    return;
  }
  String novaVersao = http.getString();
  novaVersao.trim();
  http.end();

  long numRemoto = novaVersao.toInt();
  if (numRemoto <= VERSAO_NUM) {
    Serial.printf("OTA: remoto %s <= local %s, nada a fazer\n", novaVersao.c_str(), VERSAO_FW);
    return;
  }

  Serial.printf("OTA: nova versao %s (atual %s)\n", novaVersao.c_str(), VERSAO_FW);
  String urlBin = OTA_URL_BINARIO + "?cb=" + String(esp_random());
  WiFiClientSecure clientUpdate;
  prepararTLS(clientUpdate);
  httpUpdate.rebootOnUpdate(true);
  esp_task_wdt_init(WDT_SEGUNDOS_OTA, true);   // download pode passar de 2 min
  alimentarWDT();
  t_httpUpdate_return ret = httpUpdate.update(clientUpdate, urlBin);
  esp_task_wdt_init(WDT_SEGUNDOS, true);
  alimentarWDT();
  switch (ret) {
    case HTTP_UPDATE_FAILED:
      Serial.printf("OTA: FALHOU (%d): %s\n",
        httpUpdate.getLastError(), httpUpdate.getLastErrorString().c_str());
      break;
    case HTTP_UPDATE_NO_UPDATES:
      Serial.println("OTA: sem update (inesperado)");
      break;
    case HTTP_UPDATE_OK:
      Serial.println("OTA: OK (vai reiniciar)");
      break;
  }
}

// ====== POSTs ======
bool postParaSupabase(const String& jsonStr) {
  if (WiFi.status() != WL_CONNECTED) return false;
  WiFiClientSecure client;
  prepararTLS(client);
  HTTPClient http;
  if (!http.begin(client, SUPABASE_URL)) return false;
  prepararHTTP(http, 10000);
  http.addHeader("apikey", SUPABASE_ANON_KEY);
  http.addHeader("Authorization", String("Bearer ") + SUPABASE_ANON_KEY);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Prefer", "return=minimal");
  int httpCode = http.POST(jsonStr);
  Serial.printf("  [Supabase] HTTP %d\n", httpCode);
  if (httpCode != 201 && httpCode > 0) {
    String resp = http.getString();
    if (resp.length() < 300) Serial.println(resp);
  }
  http.end();
  alimentarWDT();
  return (httpCode == 201);
}

// Planilha legada: so tenta se o WiFi ja esta de pe, nunca segura o envio.
void postParaSheets(const String& jsonStr) {
  if (WiFi.status() != WL_CONNECTED) return;
  WiFiClientSecure client;
  prepararTLS(client);
  HTTPClient http;
  if (!http.begin(client, GOOGLE_SCRIPT_URL)) return;
  prepararHTTP(http, 5000);
  http.addHeader("Content-Type", "application/json");
  int httpCode = http.POST(jsonStr);
  Serial.printf("  [Sheets] HTTP %d\n", httpCode);
  http.end();
  alimentarWDT();
}

// ====== Fila ======
void enfileirar(const String& json) {
  if (filaQtd == FILA_MAX) {            // cheia: descarta a mais velha
    filaIni = (filaIni + 1) % FILA_MAX;
    filaQtd--;
    totalDescartados++;
    Serial.println("[FILA] cheia, descartei a linha mais antiga");
  }
  int pos = (filaIni + filaQtd) % FILA_MAX;
  fila[pos].json         = json;
  fila[pos].epochChegada = agoraEpoch();
  fila[pos].msChegada    = millis();
  filaQtd++;
  Serial.printf("[FILA] %d pendente(s)\n", filaQtd);
}

// Monta o JSON final com recebido_em = hora em que o dado chegou.
String jsonComHora(int idx) {
  const ItemFila& it = fila[idx];
  time_t quando = it.epochChegada;
  if (quando == 0) {
    time_t agora = agoraEpoch();
    if (agora != 0) quando = agora - (time_t)((millis() - it.msChegada) / 1000UL);
  }
  if (quando == 0) return it.json;      // sem relogio: banco carimba now()

  char iso[32];
  struct tm t;
  gmtime_r(&quando, &t);
  strftime(iso, sizeof(iso), "%Y-%m-%dT%H:%M:%SZ", &t);
  // it.json termina em '}' : injeta o campo no fim
  String s = it.json;
  s.remove(s.length() - 1);
  s += ",\"recebido_em\":\"";
  s += iso;
  s += "\"}";
  return s;
}

// Liga o WiFi, manda tudo que esta na fila, desliga. Retorna true se esvaziou.
bool esvaziarFila() {
  if (filaQtd == 0) return true;
  ultimaRetenta = millis();
  if (!conectarWiFi()) {
    totalSupabaseFalha++;
    Serial.printf("[FILA] sem WiFi, %d pendente(s); tento de novo em 5 min\n", filaQtd);
    desligarWiFi();
    return false;
  }
  // Sinal de WiFi gravado na linha = o da hora do envio (como na v13).
  String campoWifi = String("\"sinal_wifi_pct\":") + rssiParaPct(WiFi.RSSI(), -100, -30);
  while (filaQtd > 0) {
    // Nao deixa pacote LoRa esperando no FIFO do radio enquanto posta
    if (loraLerRegistro(REG_IRQ_FLAGS_SX) & IRQ_RX_DONE_SX) break;
    fila[filaIni].json.replace("\"sinal_wifi_pct\":0", campoWifi);
    if (!postParaSupabase(jsonComHora(filaIni))) {
      totalSupabaseFalha++;
      break;
    }
    totalSupabaseOK++;
    ultimoPostOK = millis();
    fila[filaIni].json = "";
    filaIni = (filaIni + 1) % FILA_MAX;
    filaQtd--;
  }
  Serial.printf("Stats: rx=%u ign=%u | Supa ok=%u falha=%u | fila=%d descart=%u | reinitLoRa=%u\n",
                totalRecebidos, totalIgnorados, totalSupabaseOK, totalSupabaseFalha,
                filaQtd, totalDescartados, totalReinitLoRa);
  desligarWiFi();
  return filaQtd == 0;
}

// ====== Heartbeat: bateria da propria receptora ======
// Entra na fila como qualquer leitura: se o WiFi falhar, retenta a cada 5 min
// (na v13 esperava 24 h).
void enfileirarHeartbeat() {
  uint16_t batRaw = lerBateriaRaw();   // WiFi desligado aqui
  Serial.printf("\n[BATERIA] heartbeat | repouso (WiFi off): raw=%u\n", batRaw);

  StaticJsonDocument<384> doc;
  doc["dispositivo_id"]     = DISP_ID_RECEPTORA;
  doc["receptora_id"]       = DISP_ID_RECEPTORA;
  doc["versao_fw"]          = VERSAO_FW;
  doc["ciclo"]              = 0;
  doc["pacote"]             = 0;
  doc["sensor_pos"]         = 0;
  doc["voltagem_bateria"]   = batRaw;
  doc["voltagem_receptora"] = batRaw;
  doc["sinal_lora_pct"]     = 0;
  doc["sinal_wifi_pct"]     = 0;    // preenchido no envio (esvaziarFila)
  String json;
  serializeJson(doc, json);
  enfileirar(json);
}

// ====== Pacote LoRa da estacao ======
// So monta o JSON e poe na fila. O radio ja voltou pro RX continuo antes daqui.
void processarPacote(const String& payload, int rssiLora, float snrLora) {
  Serial.println("\n=========================================");
  Serial.printf("RX | RSSI %d dBm | SNR %.1f | %d bytes\n", rssiLora, snrLora, payload.length());
  Serial.println(payload);

  StaticJsonDocument<384> docIn;
  DeserializationError err = deserializeJson(docIn, payload);
  if (err) {
    Serial.print("JSON invalido: "); Serial.println(err.c_str());
    return;
  }

  String origem = docIn["origem"] | "";
  const char* dispIdEstacao = getDispIdFor(origem.c_str());
  if (dispIdEstacao == NULL) {
    Serial.printf("IGNORADO: origem=%s nao esta mapeada\n", origem.c_str());
    totalIgnorados++;
    return;
  }
  Serial.printf("OK: origem=%s -> disp_id=%s\n", origem.c_str(), dispIdEstacao);

  int sinalLora = rssiParaPct(rssiLora, -120, -30);
  uint16_t batReceptora = lerBateriaRaw();   // WiFi desligado: leitura limpa

  StaticJsonDocument<512> docSupa;
  docSupa["dispositivo_id"]     = dispIdEstacao;
  docSupa["receptora_id"]       = DISP_ID_RECEPTORA;
  docSupa["versao_fw"]          = docIn["versao"] | "";
  docSupa["ciclo"]              = docIn["ciclo"]  | 0;
  docSupa["pacote"]             = docIn["pacote"] | 0;
  docSupa["sensor_pos"]         = docIn["sensor"]    | 0;
  docSupa["umid_solo"]          = docIn["umid_solo"] | 0.0;
  docSupa["temp_solo"]          = docIn["temp_solo"] | 0.0;
  docSupa["ec"]                 = docIn["ec"]        | 0;
  docSupa["ph"]                 = docIn["ph"]        | 0.0;
  docSupa["n_mg_kg"]            = docIn["n"]         | 0;
  docSupa["p_mg_kg"]            = docIn["p"]         | 0;
  docSupa["k_mg_kg"]            = docIn["k"]         | 0;
  docSupa["temp_ar"]            = docIn["temp_ar"]   | 0.0;
  docSupa["umid_ar"]            = docIn["umid_ar"]   | 0.0;
  docSupa["pluviometro_pulsos"] = docIn["pluv"]      | 0;
  docSupa["voltagem_bateria"]   = docIn["bat"]       | 0;   // bateria da ESTACAO (ADC raw)
  docSupa["voltagem_receptora"] = batReceptora;             // bateria da RECEPTORA
  docSupa["sinal_lora_pct"]     = sinalLora;
  docSupa["sinal_wifi_pct"]     = 0;                        // preenchido no envio (esvaziarFila)
  String jsonSupa;
  serializeJson(docSupa, jsonSupa);

  // Planilha legada: guarda pra mandar junto se o WiFi subir
  StaticJsonDocument<512> docSheets;
  docSheets["origem"]     = origem;
  docSheets["versao"]     = docIn["versao"] | "";
  docSheets["ciclo"]      = docIn["ciclo"]  | 0;
  docSheets["pacote"]     = docIn["pacote"] | 0;
  docSheets["sinal_lora"] = sinalLora;
  JsonArray arr = docSheets.createNestedArray("sensores");
  JsonObject s = arr.createNestedObject();
  s["id"]        = docIn["sensor"]    | 0;
  s["umid_solo"] = docIn["umid_solo"] | 0.0;
  s["temp_solo"] = docIn["temp_solo"] | 0.0;
  s["ec"]        = docIn["ec"]        | 0;
  s["ph"]        = docIn["ph"]        | 0.0;
  s["n"]         = docIn["n"]         | 0;
  s["p"]         = docIn["p"]         | 0;
  s["k"]         = docIn["k"]         | 0;
  s["temp_ar"]   = docIn["temp_ar"]   | 0.0;
  s["umid_ar"]   = docIn["umid_ar"]   | 0.0;
  String jsonSheets;
  serializeJson(docSheets, jsonSheets);

  enfileirar(jsonSupa);

  // Tenta mandar ja (esvaziarFila liga e desliga o WiFi).
  bool tudoEnviado = esvaziarFila();
  if (tudoEnviado && conectarWiFi()) { postParaSheets(jsonSheets); desligarWiFi(); }
}

// ====== Reinicio preventivo ======
void talvezReiniciar() {
  unsigned long agora = millis();
  bool quieto = (agora - ultimoPacoteLoRa > QUIETO_ANTES_REINICIO_MS);

  if (agora > REINICIO_PREVENTIVO_MS && filaQtd == 0 && quieto) {
    Serial.println("[REINICIO] 24 h ligado, fila vazia: reinicio preventivo");
    delay(200);
    ESP.restart();
  }
  if (filaQtd > 0 && agora - ultimoPostOK > SEM_POST_MAX_MS && quieto) {
    // Perde a fila (RAM), mas WiFi preso ha 6 h nao ia mandar mesmo.
    Serial.println("[REINICIO] 6 h sem conseguir postar: reiniciando");
    delay(200);
    ESP.restart();
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  setCpuFrequencyMhz(CPU_MHZ);
  btStop();

  Serial.begin(115200);
  delay(1000);

  esp_task_wdt_init(WDT_SEGUNDOS, true);   // travou 2 min -> reinicia sozinho
  esp_task_wdt_add(NULL);

  WiFi.persistent(false);                  // nao grava config de WiFi na flash

  Serial.println("\n=========================================");
  Serial.printf("RECEPTORA %s | FW v%s | reset: %d\n", DEVICE_CODIGO, VERSAO_FW, (int)esp_reset_reason());
  Serial.printf("CPU %d MHz | heartbeat a cada %dh | fila %d | WDT %ds\n",
                getCpuFrequencyMhz(), INTERVALO_BATERIA_H, FILA_MAX, WDT_SEGUNDOS);
  Serial.printf("Atende %d estacao(oes):\n", NUM_ESTACOES);
  for (int i = 0; i < NUM_ESTACOES; i++) {
    Serial.printf("  - %s -> %s\n", ESTACOES_ATENDIDAS[i].origem, ESTACOES_ATENDIDAS[i].uuid);
  }
  Serial.println("=========================================");
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  if (!iniciarLoRa()) {
    Serial.println("ERRO: LoRa nao iniciou; reinicio em 60 s");
    for (int i = 0; i < 60; i++) { piscarLED(1, 50); delay(900); alimentarWDT(); }
    ESP.restart();
  }

  // Heartbeat de boot (bateria lida antes do WiFi)
  enfileirarHeartbeat();
  ultimaBateria = millis();

  if (conectarWiFi()) verificarOTA();
  ultimaCheckOTA = millis();
  ultimoPostOK   = millis();   // conta as 6 h a partir do boot
  esvaziarFila();

  LoRa.receive();
  ultimaSaude = millis();
  Serial.println("Aguardando pacotes (LoRa RX continuo, WiFi off)...");
}

void loop() {
  alimentarWDT();

  // RX continuo: so mexe no radio quando o flag RxDone subir.
  uint8_t irq = loraLerRegistro(REG_IRQ_FLAGS_SX);
  if (irq & IRQ_RX_DONE_SX) {
    int tamanho = LoRa.parsePacket();   // le, limpa flags (CRC ruim -> 0)
    String payload = "";
    int rssi = 0; float snr = 0;
    if (tamanho > 0) {
      while (LoRa.available()) payload += (char)LoRa.read();
      rssi = LoRa.packetRssi();
      snr  = LoRa.packetSnr();
    }
    LoRa.receive();                     // volta a escutar ANTES do WiFi
    if (tamanho > 0) {
      totalRecebidos++;
      ultimoPacoteLoRa = millis();
      piscarLED(2, 100);
      processarPacote(payload, rssi, snr);
    } else {
      Serial.println("RX com CRC ruim, descartado");
    }
  }

  // Fila pendente: retenta a cada 5 min
  if (filaQtd > 0 && millis() - ultimaRetenta > INTERVALO_RETENTA_MS) {
    esvaziarFila();
  }

  // Heartbeat a cada 24 h (entra na fila; falha nao espera mais 24 h)
  if (millis() - ultimaBateria > INTERVALO_BATERIA_MS) {
    enfileirarHeartbeat();
    ultimaBateria = millis();
    esvaziarFila();
  }

  // OTA a cada 6 h
  if (millis() - ultimaCheckOTA > INTERVALO_OTA_MS) {
    Serial.println("\n[OTA] Check periodico de 6h...");
    verificarOTA();
    desligarWiFi();
    ultimaCheckOTA = millis();
  }

  // Saude do radio a cada 60 s
  if (millis() - ultimaSaude > INTERVALO_SAUDE_MS) {
    checarSaudeLoRa();
    ultimaSaude = millis();
  }

  talvezReiniciar();
  delay(20);
}
