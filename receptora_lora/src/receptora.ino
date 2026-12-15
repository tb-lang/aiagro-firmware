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
 * OTA: checa GitHub no boot e a cada 6h. Se VERSION remoto != VERSAO_FW local,
 * baixa builds/<DEVICE_CODIGO>.bin e auto-flasha.
 *
 * Faz dual write: Google Sheets (legado) + Supabase (novo).
 *
 * PINOS (Placa AI Agro): LoRa SCK 18 | MISO 19 | MOSI 23 | SS 5 | RST 14 | DIO0 27 | LED 2
 *
 * ---------------------------------------------------------------------------
 * v15 (15/dez/2026) = v13 (que funcionava) + 3 mudancas, nada mais:
 *   1. FILA: pacote e heartbeat entram numa fila em RAM e so saem depois do
 *      HTTP 201 do Supabase. Sem WiFi, tenta de novo a cada 5 min.
 *      (v13: WiFi falhou = pacote perdido.)
 *   2. RAJADA INTEIRA ANTES DE ENVIAR: chegou pacote, guarda e espera 90 s
 *      sem pacote novo; so entao liga o WiFi e manda tudo. A estacao manda
 *      os pacotes com 30 s / 60 s entre eles, entao o radio nao fica surdo
 *      no meio da rajada. (v13: ligava o WiFi a cada pacote -> 1 de 6.)
 *   3. HEARTBEAT QUE TENTA DE NOVO: o heartbeat de bateria entra na mesma
 *      fila; se falhar, tenta de novo a cada 5 min ate entrar.
 *      (v13: 1 tentativa de 8 s; falhou -> so em 24 h.)
 * Mantido da v13 sem mudar: radio LoRa, WiFi (8 s), OTA, Sheets, sem watchdog.
 * Limite conhecido: linha que entra depois de uma falha recebe a hora do
 * banco (now()) na hora em que entrou, nao a hora em que chegou no radio.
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
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ====== Versao do firmware (sincronizar com arquivo VERSION do repo) ======
// v11 (jun/2026): SEM light sleep (a v10 com light sleep + DIO0 wake travou
// em campo — receptora dormiu e nao acordou). Modelo: ESP32 sempre acordado,
// WiFi OFF entre pacotes. Quando chega pacote LoRa, liga WiFi (timeout 5s,
// nao 20s), posta no Supabase, desliga WiFi. Mais robusto que light sleep.
// Consumo medio: ~30mA (LoRa RX + ESP32 active + WiFi off).
// Mantem TESTE_FAZENDA_EST2 + leitura bateria propria + voltagem_receptora.
#define VERSAO_FW "15"
#define VERSAO_NUM 15

// Clock da CPU. Ate a v12 a receptora rodava a 240 MHz o tempo todo, mesmo
// passando ~24h/dia so em polling de SPI (LoRa.parsePacket + delay 20ms).
// A 80 MHz o ESP32 sai de ~40-45mA para ~20-25mA; o WiFi segue funcionando
// (80 MHz e o piso dele). Medido em bancada antes de virar producao.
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
// Receptora pode atender VARIAS estacoes no ar. Cada pacote LoRa traz "origem"
// (string), e procuramos aqui o dispositivo_id certo pra subir pro Supabase.
// Se MULTI_ESTACOES estiver definido, usa esse mapa; senao usa ESTACAO_ESPERADA
// + DISP_ID_ESTACAO (modo single-estacao, retro-compativel).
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
  // Estacao secundaria pra TESTE DE ALCANCE LoRa.
  // Usa o MESMO UUID da estacao principal — distinguir pelo campo versao_fw
  // (a estacao de teste deve compilar com VERSAO_FW="TESTE").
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

// Le ADC raw da bateria (media de 4 amostras)
uint16_t lerBateriaRaw() {
  analogSetAttenuation(ADC_11db);
  uint32_t soma = 0;
  for (int i = 0; i < 4; i++) { soma += analogRead(VOLT_PIN); delay(5); }
  return soma / 4;
}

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

// ====== Controle OTA ======
const unsigned long INTERVALO_OTA_MS = 6UL * 3600UL * 1000UL; // 6h
unsigned long ultimaCheckOTA = 0;

// ====== Heartbeat de bateria da receptora (1x/dia) ======
// Independe de pacote de estacao: mesmo que NENHUMA estacao mande nada, a
// receptora se reporta 1x/dia com a propria bateria. Assim da pra ver no
// Supabase que ela esta viva e com carga.
// Producao = 24h. Em ensaio de consumo usa-se 1h pra ter curva em vez de
// um ponto solto; o custo extra e ~2% (o gasto e o repouso, nao o envio).
#ifndef INTERVALO_BATERIA_H
  #define INTERVALO_BATERIA_H 24
#endif
const unsigned long INTERVALO_BATERIA_MS = (unsigned long)INTERVALO_BATERIA_H * 3600UL * 1000UL;
unsigned long ultimaBateria = 0;

// ====== Estatistica ======
uint32_t totalRecebidos = 0;
uint32_t totalIgnorados = 0;
uint32_t totalSheetsOK = 0, totalSheetsFalha = 0;
uint32_t totalSupabaseOK = 0, totalSupabaseFalha = 0;
uint32_t totalDescartados = 0;

// ====== v15: fila de envio (RAM) ======
// Cada item guarda o JSON do Supabase e o do Sheets (vazio no heartbeat).
// O sinal de WiFi so e conhecido na hora do envio: o JSON sai com o marcador
// SINAL_WIFI_PENDENTE e ele e trocado pelo valor real antes do POST.
#define FILA_MAX 30
#define SINAL_WIFI_PENDENTE -1
struct ItemFila {
  String supa;
  String sheets;
};
ItemFila fila[FILA_MAX];
int filaIni = 0, filaQtd = 0;

const unsigned long QUIETO_ANTES_ENVIO_MS = 90UL * 1000UL;      // 90 s sem pacote = rajada acabou
const unsigned long INTERVALO_RETENTA_MS  = 5UL * 60UL * 1000UL; // sem WiFi: tenta de novo em 5 min
unsigned long ultimoPacoteMs   = 0;      // 0 = nenhum pacote desde o boot
unsigned long ultimaTentativa  = 0;
bool          temItemNovo      = false;  // entrou item desde a ultima tentativa -> tenta ja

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

void iniciarLoRa() {
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);  delay(200);
  digitalWrite(LORA_RST, HIGH); delay(500);
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  for (int i = 1; i <= 5; i++) {
    if (LoRa.begin(915E6)) {
      LoRa.setSpreadingFactor(7);
      LoRa.setSignalBandwidth(125E3);
      LoRa.setCodingRate4(5);
      Serial.println("LoRa OK (915MHz / SF7 / BW125 / CR4/5)");
      piscarLED(3, 100);
      return;
    }
    Serial.printf("LoRa tentativa %d falhou\n", i);
    delay(500);
  }
  Serial.println("ERRO FATAL: LoRa nao iniciou");
  while (true) { piscarLED(1, 50); delay(200); }
}

bool conectarWiFi() {
  if (WiFi.status() == WL_CONNECTED) return true;
  Serial.print("Conectando WiFi");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long start = millis();
  // Timeout 8s (era 20s) — desistir cedo pra nao bloquear LoRa
  while (WiFi.status() != WL_CONNECTED && millis() - start < 8000) {
    delay(200); Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi OK | IP: "); Serial.println(WiFi.localIP());
    piscarLED(2, 200);
    return true;
  }
  Serial.println("WiFi FAIL");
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
  client.setInsecure();
  HTTPClient http;
  // cache-buster: ?cb=<random> evita o cache distribuido do CDN do GitHub
  // (sem isso, maquinas diferentes do POP servem versoes diferentes por ~5 min)
  String urlVersion = String(OTA_URL_VERSION) + "?cb=" + String(esp_random());
  if (!http.begin(client, urlVersion)) {
    Serial.println("OTA: falha ao abrir URL de versao");
    return;
  }
  int code = http.GET();
  if (code != 200) {
    Serial.printf("OTA: HTTP %d ao ler VERSION, pulando\n", code);
    http.end();
    return;
  }
  String novaVersao = http.getString();
  novaVersao.trim();
  http.end();

  // Comparacao NUMERICA com bloqueio de downgrade. Antes era `!=` cego: uma
  // placa gravada com versao nova via o VERSION defasado no GitHub e se
  // REBAIXAVA sozinha, em loop. E exatamente o caso agora — a v13 roda em
  // bancada enquanto o repo ainda publica 12.
  long numRemoto = novaVersao.toInt();
  if (numRemoto <= VERSAO_NUM) {
    Serial.printf("OTA: remoto %s <= local %s, nada a fazer\n",
                  novaVersao.c_str(), VERSAO_FW);
    return;
  }

  Serial.printf("OTA: nova versao disponivel: %s (atual %s)\n", novaVersao.c_str(), VERSAO_FW);
  String urlBin = OTA_URL_BINARIO + "?cb=" + String(esp_random());
  Serial.printf("OTA: baixando %s\n", urlBin.c_str());
  WiFiClientSecure clientUpdate;
  clientUpdate.setInsecure();
  httpUpdate.rebootOnUpdate(true);
  t_httpUpdate_return ret = httpUpdate.update(clientUpdate, urlBin);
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
bool postParaSheets(const String& jsonStr) {
  if (WiFi.status() != WL_CONNECTED) { if (!conectarWiFi()) return false; }
  HTTPClient http;
  http.begin(GOOGLE_SCRIPT_URL);
  http.setTimeout(8000);
  http.addHeader("Content-Type", "application/json");
  int httpCode = http.POST(jsonStr);
  Serial.printf("  [Sheets] HTTP %d\n", httpCode);
  http.end();
  return (httpCode == 200 || httpCode == 302);
}

// v15: devolve o codigo HTTP (201 = entrou; <= 0 = erro de rede).
int postParaSupabase(const String& jsonStr) {
  if (WiFi.status() != WL_CONNECTED) { if (!conectarWiFi()) return -1; }
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  http.begin(client, SUPABASE_URL);
  http.setTimeout(10000);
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
  return httpCode;
}

// ====== v15: fila ======
void desligarWiFi() {
  WiFi.disconnect(true, true);   // igual a v13
  WiFi.mode(WIFI_OFF);
  delay(50);
}

void enfileirar(const String& supa, const String& sheets) {
  if (filaQtd == FILA_MAX) {             // cheia: descarta a mais velha
    filaIni = (filaIni + 1) % FILA_MAX;
    filaQtd--;
    totalDescartados++;
    Serial.println("[FILA] cheia, descartei a linha mais antiga");
  }
  int pos = (filaIni + filaQtd) % FILA_MAX;
  fila[pos].supa   = supa;
  fila[pos].sheets = sheets;
  filaQtd++;
  temItemNovo = true;
  Serial.printf("[FILA] %d pendente(s)\n", filaQtd);
}

void tirarDaFila() {
  fila[filaIni].supa = "";
  fila[filaIni].sheets = "";
  filaIni = (filaIni + 1) % FILA_MAX;
  filaQtd--;
}

// Liga o WiFi, manda tudo o que esta na fila, desliga o WiFi.
// So tira da fila depois do HTTP 201. Erro de rede: para e tenta em 5 min.
// Erro 4xx (o banco recusou a linha): descarta, senao a fila trava nela.
void esvaziarFila() {
  temItemNovo = false;
  ultimaTentativa = millis();
  if (filaQtd == 0) return;
  Serial.printf("\n[FILA] enviando %d pendente(s)...\n", filaQtd);
  if (!conectarWiFi()) {
    totalSupabaseFalha++;
    Serial.printf("[FILA] sem WiFi, %d pendente(s); tento de novo em 5 min\n", filaQtd);
    desligarWiFi();
    return;
  }
  int sinalWifi = rssiParaPct(WiFi.RSSI(), -100, -30);
  String marcadorSupa   = String("\"sinal_wifi_pct\":") + SINAL_WIFI_PENDENTE;
  String marcadorSheets = String("\"sinal_wifi\":") + SINAL_WIFI_PENDENTE;
  while (filaQtd > 0) {
    ItemFila& it = fila[filaIni];
    it.supa.replace(marcadorSupa, String("\"sinal_wifi_pct\":") + sinalWifi);
    if (it.sheets.length() > 0) {        // Sheets e legado: 1 tentativa, nunca segura a fila
      it.sheets.replace(marcadorSheets, String("\"sinal_wifi\":") + sinalWifi);
      Serial.println("Mandando p/ Sheets...");
      if (postParaSheets(it.sheets)) totalSheetsOK++; else totalSheetsFalha++;
      it.sheets = "";
    }
    Serial.println("Mandando p/ Supabase...");
    int code = postParaSupabase(it.supa);
    if (code == 201) {
      totalSupabaseOK++;
      tirarDaFila();
    } else if (code >= 400 && code < 500) {
      totalSupabaseFalha++;
      totalDescartados++;
      Serial.printf("[FILA] banco recusou (HTTP %d), descartei a linha\n", code);
      tirarDaFila();
    } else {
      totalSupabaseFalha++;
      Serial.printf("[FILA] falha (HTTP %d), %d pendente(s); tento de novo em 5 min\n", code, filaQtd);
      break;
    }
  }
  Serial.printf("Stats: rx=%u ign=%u | Sheets ok=%u falha=%u | Supa ok=%u falha=%u | descartadas=%u | fila=%d\n",
                totalRecebidos, totalIgnorados,
                totalSheetsOK, totalSheetsFalha,
                totalSupabaseOK, totalSupabaseFalha, totalDescartados, filaQtd);
  desligarWiFi();
}

// ====== Heartbeat: SO a bateria da propria receptora ======
// Le a bateria da receptora e coloca na fila uma linha de `leituras` com
// dispositivo_id = a propria receptora (sensores zerados).
// Chamado no boot e a cada 24h — NAO depende de pacote de estacao.
// v15: entra na fila; se o envio falhar, tenta de novo a cada 5 min.
void enfileirarHeartbeat() {
  Serial.println("\n[BATERIA] Heartbeat da receptora (independe de estacao)...");

  // Ler a bateria ANTES de ligar o WiFi. Ate a v12 a ordem era inversa, e o
  // radio derrubava o rail: medido em bancada, ligar o WiFi baixa a leitura
  // em 25 raw no USB e ~60 raw na bateria, e multiplica o ruido por 10.
  // Todo heartbeat historico foi medido no pior instante possivel.
  uint16_t batRaw = lerBateriaRaw();
  Serial.printf("[BATERIA] repouso (WiFi off): raw=%u\n", batRaw);

  StaticJsonDocument<384> doc;
  doc["dispositivo_id"]     = DISP_ID_RECEPTORA;   // a PROPRIA receptora
  doc["receptora_id"]       = DISP_ID_RECEPTORA;
  doc["versao_fw"]          = VERSAO_FW;
  doc["ciclo"]              = 0;
  doc["pacote"]             = 0;
  doc["sensor_pos"]         = 0;
  doc["voltagem_bateria"]   = batRaw;   // bateria da receptora (mesmo valor nos 2 campos)
  doc["voltagem_receptora"] = batRaw;
  doc["sinal_lora_pct"]     = 0;
  doc["sinal_wifi_pct"]     = SINAL_WIFI_PENDENTE;   // trocado pelo real na hora do envio
  String json;
  serializeJson(doc, json);
  Serial.printf("[BATERIA] raw=%u -> fila\n", batRaw);
  enfileirar(json, "");
}

void processarEEnviar(const String& payload, int rssiLora, float snrLora) {
  Serial.println("\n=========================================");
  Serial.printf("RX | RSSI %d dBm | SNR %.1f | %d bytes\n",
                rssiLora, snrLora, payload.length());
  Serial.println(payload);

  StaticJsonDocument<384> docIn;
  DeserializationError err = deserializeJson(docIn, payload);
  if (err) {
    Serial.print("JSON invalido: "); Serial.println(err.c_str());
    return;
  }

  // FILTRO: so processa pacotes de origens mapeadas
  String origem = docIn["origem"] | "";
  const char* dispIdEstacao = getDispIdFor(origem.c_str());
  if (dispIdEstacao == NULL) {
    Serial.printf("IGNORADO: origem=%s nao esta mapeada\n", origem.c_str());
    totalIgnorados++;
    return;
  }
  Serial.printf("OK: origem=%s -> disp_id=%s\n", origem.c_str(), dispIdEstacao);

  // v15: NAO liga o WiFi aqui. O pacote vai para a fila e sai depois que a
  // rajada inteira chegar (90 s sem pacote novo). O sinal de WiFi e
  // preenchido na hora do envio.
  int sinalLora = rssiParaPct(rssiLora, -120, -30);
  int sinalWifi = SINAL_WIFI_PENDENTE;

  // --- JSON Google Sheets (schema B) ---
  StaticJsonDocument<512> docSheets;
  docSheets["origem"]     = origem;
  docSheets["versao"]     = docIn["versao"] | "";
  docSheets["ciclo"]      = docIn["ciclo"]  | 0;
  docSheets["pacote"]     = docIn["pacote"] | 0;
  docSheets["sinal_lora"] = sinalLora;
  docSheets["sinal_wifi"] = sinalWifi;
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

  // --- JSON Supabase ---
  StaticJsonDocument<512> docSupa;
  docSupa["dispositivo_id"]  = dispIdEstacao;   // resolvido pelo mapa
  docSupa["receptora_id"]    = DISP_ID_RECEPTORA;
  docSupa["versao_fw"]       = docIn["versao"] | "";
  docSupa["ciclo"]           = docIn["ciclo"]  | 0;
  docSupa["pacote"]          = docIn["pacote"] | 0;
  docSupa["sensor_pos"]      = docIn["sensor"]    | 0;
  docSupa["umid_solo"]       = docIn["umid_solo"] | 0.0;
  docSupa["temp_solo"]       = docIn["temp_solo"] | 0.0;
  docSupa["ec"]              = docIn["ec"]        | 0;
  docSupa["ph"]              = docIn["ph"]        | 0.0;
  docSupa["n_mg_kg"]         = docIn["n"]         | 0;
  docSupa["p_mg_kg"]         = docIn["p"]         | 0;
  docSupa["k_mg_kg"]         = docIn["k"]         | 0;
  docSupa["temp_ar"]            = docIn["temp_ar"] | 0.0;
  docSupa["umid_ar"]            = docIn["umid_ar"] | 0.0;
  docSupa["pluviometro_pulsos"] = docIn["pluv"]    | 0;     // repassa do pacote LoRa
  docSupa["voltagem_bateria"]   = docIn["bat"]     | 0;     // repassa do pacote LoRa (ADC raw)
  docSupa["voltagem_receptora"] = lerBateriaRaw();          // bateria da PROPRIA receptora
  docSupa["sinal_lora_pct"]     = sinalLora;
  docSupa["sinal_wifi_pct"]     = sinalWifi;
  String jsonSupa;
  serializeJson(docSupa, jsonSupa);

  enfileirar(jsonSupa, jsonSheets);
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  setCpuFrequencyMhz(CPU_MHZ);   // v13: 80 MHz (era 240 fixo ate a v12)
  btStop();                      // radio BT nunca e usado aqui

  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=========================================");
  Serial.printf("RECEPTORA %s | FW v%s (wifi off entre pacotes)\n", DEVICE_CODIGO, VERSAO_FW);
  Serial.printf("CPU %d MHz | heartbeat de bateria a cada %dh\n",
                getCpuFrequencyMhz(), INTERVALO_BATERIA_H);
  Serial.printf("Atende %d estacao(oes):\n", NUM_ESTACOES);
  for (int i = 0; i < NUM_ESTACOES; i++) {
    Serial.printf("  - %s -> %s\n", ESTACOES_ATENDIDAS[i].origem, ESTACOES_ATENDIDAS[i].uuid);
  }
  Serial.println("=========================================");
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  iniciarLoRa();
  conectarWiFi();

  // OTA check no boot
  verificarOTA();
  ultimaCheckOTA = millis();

  // Heartbeat inicial: ja reporta a bateria da receptora no boot.
  // v15: a bateria e lida com o WiFi DESLIGADO (o boot acabou de usar o WiFi
  // no OTA), entra na fila e sai na hora.
  desligarWiFi();
  delay(100);
  enfileirarHeartbeat();
  ultimaBateria = millis();
  esvaziarFila();          // desliga o WiFi no fim

  // WiFi desligado - so liga quando houver algo na fila.

  Serial.println("Aguardando pacotes (LoRa RX continuo, WiFi off)...");
  LoRa.receive();
}

void loop() {
  int tamanho = LoRa.parsePacket();
  if (tamanho > 0) {
    totalRecebidos++;
    piscarLED(2, 100);
    String payload = "";
    while (LoRa.available()) payload += (char)LoRa.read();
    int rssi = LoRa.packetRssi();
    float snr = LoRa.packetSnr();
    // v15: so coloca na fila; o envio espera a rajada acabar
    processarEEnviar(payload, rssi, snr);
    ultimoPacoteMs = millis();
    LoRa.receive();
  }

  // v15: envia a fila quando a rajada acabou (90 s sem pacote novo) e
  //  - entrou item novo desde a ultima tentativa, ou
  //  - a ultima tentativa falhou ha mais de 5 min.
  bool rajadaAcabou = (ultimoPacoteMs == 0) || (millis() - ultimoPacoteMs > QUIETO_ANTES_ENVIO_MS);
  if (filaQtd > 0 && rajadaAcabou &&
      (temItemNovo || millis() - ultimaTentativa > INTERVALO_RETENTA_MS)) {
    esvaziarFila();
    LoRa.receive();
  }

  // OTA check periodico (a cada 6h)
  if (millis() - ultimaCheckOTA > INTERVALO_OTA_MS) {
    Serial.println("\n[OTA] Check periodico de 6h...");
    conectarWiFi();
    verificarOTA();
    WiFi.disconnect(true, true);
    WiFi.mode(WIFI_OFF);
    ultimaCheckOTA = millis();
    LoRa.receive();
  }

  // Heartbeat de bateria da receptora (a cada 24h, independente de estacao)
  // v15: entra na fila; o bloco acima envia (e tenta de novo se falhar)
  if (millis() - ultimaBateria > INTERVALO_BATERIA_MS) {
    enfileirarHeartbeat();
    ultimaBateria = millis();
  }

  delay(20);
}
