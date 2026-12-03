/*
 * =============================================================================
 * Trabalho Final C213 - Ventilação inteligente por CO2 com controle fuzzy
 * Versão simulada: ESP32 no Wokwi
 *
 * - Planta: sala de aula simulada (modelo discreto de 1ª ordem, seção 4.8)
 * - Controlador: fuzzy Mamdani 5x5, entradas e e Δe, centroide (seções 4.4-4.7)
 * - Comunicação: MQTT com o dashboard (seção 4.9)
 *
 * Cada passo de controle roda a cada 1 s e representa 1 minuto de tempo real.
 * Modo malha aberta: publicar 0 a 100 no tópico "manual" fixa o exaustor;
 * publicar -1 volta para o controle fuzzy.
 * Perturbação analógica: um potenciômetro (lido pelo ADC) soma uma geração
 * extra de CO2 de 0 a 20 ppm/min (equivale a 0 a 10 pessoas a mais).
 * =============================================================================
 */

#include <WiFi.h>
#include <PubSubClient.h>

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

// -----------------------------------------------------------------------------
// CONFIGURAÇÃO DE REDE E MQTT
// -----------------------------------------------------------------------------
const char* WIFI_SSID   = "Wokwi-GUEST";   // rede virtual do Wokwi, sem senha
const char* WIFI_SENHA  = "";
const char* MQTT_BROKER = "broker.hivemq.com";
const int   MQTT_PORTA  = 1883;

// TROQUEM "grupoX" por um nome só de vocês: o broker é público
#define PREFIXO "inatel/c213/str_amb_pad/"

const char* TOPICO_SP1     = PREFIXO "sp1";      // valor do SP1 (ppm)
const char* TOPICO_SP2     = PREFIXO "sp2";      // valor do SP2 (ppm)
const char* TOPICO_SP3     = PREFIXO "sp3";      // valor do SP3 (ppm)
const char* TOPICO_ATIVO   = PREFIXO "ativo";    // setpoint ativo: 1, 2 ou 3
const char* TOPICO_PESSOAS = PREFIXO "pessoas";  // número de pessoas na sala
const char* TOPICO_RESET   = PREFIXO "reset";    // qualquer mensagem reinicia a sala
const char* TOPICO_MANUAL  = PREFIXO "manual";   // malha aberta: 0 a 100 fixa o exaustor; -1 volta ao automático
const char* TOPICO_ESTADO  = PREFIXO "estado";   // ESP32 publica o estado (JSON)

// -----------------------------------------------------------------------------
// PINOS (LEDs no Wokwi)
// -----------------------------------------------------------------------------
const int PINO_EXAUSTOR = 18;   // LED azul: brilho = velocidade do exaustor
const int PINO_VERDE    = 19;   // CO2 abaixo do setpoint
const int PINO_AMARELO  = 21;   // CO2 até 100 ppm acima do setpoint
const int PINO_VERMELHO = 22;   // CO2 mais de 100 ppm acima do setpoint
const int PINO_POT      = 34;   // potenciômetro: perturbação analógica (entrada do ADC)

// -----------------------------------------------------------------------------
// PARÂMETROS DA PLANTA (seção 4.8)
// C[k] = a*C[k-1] + (1-a)*C_ext + g*N[k] + d[k] - b*u[k],  com C >= C_ext
// -----------------------------------------------------------------------------
const float A_INERCIA = 0.98f;    // fração do CO2 que permanece na sala por passo
const float B_GANHO   = 0.968f;   // ppm/min removidos por 1% de exaustor
const float G_PESSOA  = 2.0f;     // ppm/min gerados por pessoa
const float C_EXT     = 420.0f;   // CO2 do ar externo (ppm)
const float D_MAX     = 20.0f;    // perturbação extra máxima do potenciômetro (ppm/min)

// -----------------------------------------------------------------------------
// PARÂMETROS DO CONTROLADOR FUZZY (seções 4.5 e 4.6)
// -----------------------------------------------------------------------------
const float E_MAX  = 200.0f;   // universo do erro: [-200, +200] ppm
const float DE_MAX = 60.0f;    // universo da variação do erro: [-60, +60] ppm/min
const int   N_PONTOS = 101;    // saída discretizada: 0, 1, ..., 100 %

// Base de regras: índice do termo de saída para cada (e, Δe)
// Linhas: e = NG, NP, Z, PP, PG | Colunas: Δe = NG, NP, Z, PP, PG
// Saída: 0 = MB, 1 = B, 2 = M, 3 = A, 4 = MA
const uint8_t REGRAS[5][5] = {
  {0, 0, 0, 1, 2},   // e = NG
  {0, 0, 1, 2, 3},   // e = NP
  {0, 1, 2, 3, 4},   // e = Z
  {1, 2, 3, 4, 4},   // e = PP
  {2, 3, 4, 4, 4}    // e = PG
};

const unsigned long PASSO_MS = 1000;   // 1 passo = 1 s real = 1 min simulado

// -----------------------------------------------------------------------------
// ESTADO DO SISTEMA
// -----------------------------------------------------------------------------
float setpoints[3] = {800.0f, 1000.0f, 1120.0f};
int   spAtivo      = 1;          // índice: 0 = SP1, 1 = SP2, 2 = SP3
int   pessoas      = 30;
float extra        = 0.0f;       // d: perturbação analógica do potenciômetro (ppm/min)
float co2          = C_EXT;      // sala começa ventilada
float co2Anterior  = C_EXT;
float erro = 0, dErro = 0, saida = 0;
unsigned long passo = 0;
bool  modoManual = false;        // true = malha aberta (exaustor fixo, sem controlador)
float uManual    = 0.0f;
unsigned long ultimoPasso = 0, ultimaTentativaMqtt = 0;

WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);

// =============================================================================
// FUNÇÕES DE PERTINÊNCIA
// =============================================================================

// Triângulo com vértices a (início), b (pico) e c (fim)
float trimf(float x, float a, float b, float c) {
  if (x == b) return 1.0f;
  if (x <= a || x >= c) return 0.0f;
  if (x < b) return (x - a) / (b - a);
  return (c - x) / (c - b);
}

// Ombro esquerdo: 1 até b, cai a 0 em c (termo NG)
float ombroEsq(float x, float b, float c) {
  if (x <= b) return 1.0f;
  if (x >= c) return 0.0f;
  return (c - x) / (c - b);
}

// Ombro direito: 0 até a, sobe a 1 em b (termo PG)
float ombroDir(float x, float a, float b) {
  if (x <= a) return 0.0f;
  if (x >= b) return 1.0f;
  return (x - a) / (b - a);
}

// Pertinência de uma entrada nos 5 termos de um universo [-L, +L]
void pertinenciaEntrada(float x, float L, float mu[5]) {
  x = constrain(x, -L, L);   // satura fora do universo
  mu[0] = ombroEsq(x, -L, -L / 2);        // NG
  mu[1] = trimf(x, -L, -L / 2, 0);        // NP
  mu[2] = trimf(x, -L / 2, 0, L / 2);     // Z
  mu[3] = trimf(x, 0, L / 2, L);          // PP
  mu[4] = ombroDir(x, L / 2, L);          // PG
}

// Pertinência de um valor de saída u (%) em um termo de saída
float pertinenciaSaida(uint8_t termo, float u) {
  switch (termo) {
    case 0:  return trimf(u, 0, 0, 25);      // MB
    case 1:  return trimf(u, 0, 25, 50);     // B
    case 2:  return trimf(u, 25, 50, 75);    // M
    case 3:  return trimf(u, 50, 75, 100);   // A
    default: return trimf(u, 75, 100, 100);  // MA
  }
}

// =============================================================================
// ETAPAS DO CONTROLADOR (exigidas na seção 4.8.1)
// =============================================================================

// Leitura: na simulação, devolve o CO2 calculado pela planta
float lerSensor() {
  return co2;
}

// Perturbação analógica: lê o potenciômetro pelo ADC (0 a 4095) e converte para ppm/min
float lerPerturbacao() {
  int bruto = analogRead(PINO_POT);
  return bruto / 4095.0f * D_MAX;
}

// Fuzzificação: graus de pertinência do erro e da variação do erro
void fuzzificar(float e, float de, float muE[5], float muDE[5]) {
  pertinenciaEntrada(e, E_MAX, muE);
  pertinenciaEntrada(de, DE_MAX, muDE);
}

// Inferência Mamdani: AND = mínimo, implicação = corte, agregação = máximo
void inferir(const float muE[5], const float muDE[5], float agregado[N_PONTOS]) {
  for (int p = 0; p < N_PONTOS; p++) agregado[p] = 0.0f;

  for (int i = 0; i < 5; i++) {
    for (int j = 0; j < 5; j++) {
      float forca = min(muE[i], muDE[j]);
      if (forca <= 0.0f) continue;
      uint8_t termo = REGRAS[i][j];
      for (int p = 0; p < N_PONTOS; p++) {
        float corte = min(forca, pertinenciaSaida(termo, (float)p));
        agregado[p] = max(agregado[p], corte);
      }
    }
  }
}

// Defuzzificação pelo centroide, com saturação em [0, 100] %
float defuzzificar(const float agregado[N_PONTOS]) {
  float numerador = 0.0f, denominador = 0.0f;
  for (int p = 0; p < N_PONTOS; p++) {
    numerador   += p * agregado[p];
    denominador += agregado[p];
  }
  if (denominador == 0.0f) return 50.0f;   // proteção: nenhuma regra disparou
  return constrain(numerador / denominador, 0.0f, 100.0f);
}

// Atuação: aplica a velocidade no exaustor (LED) e avança a planta um passo
void atuar(float u) {
  int duty = (int)(u / 100.0f * 255.0f + 0.5f);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PINO_EXAUSTOR, duty);
#else
  ledcWrite(0, duty);
#endif

  // LEDs de qualidade do ar (em relação ao setpoint ativo)
  float sp = setpoints[spAtivo];
  digitalWrite(PINO_VERDE,    co2 <= sp);
  digitalWrite(PINO_AMARELO,  co2 > sp && co2 <= sp + 100);
  digitalWrite(PINO_VERMELHO, co2 > sp + 100);

  // Planta: C[k] = a*C[k-1] + (1-a)*C_ext + g*N + d - b*u
  co2 = A_INERCIA * co2 + (1.0f - A_INERCIA) * C_EXT + G_PESSOA * pessoas + extra - B_GANHO * u;
  if (co2 < C_EXT) co2 = C_EXT;   // não fica abaixo do ar externo
}

// Publicação: estado em JSON no MQTT e linha CSV no Serial
void publicar(float c, float sp, float e, float de, float u) {
  char json[160];
  snprintf(json, sizeof(json),
           "{\"k\":%lu,\"co2\":%.1f,\"sp\":%.0f,\"e\":%.1f,\"de\":%.1f,\"u\":%.1f,\"n\":%d,\"m\":%d,\"d\":%.1f}",
           passo, c, sp, e, de, u, pessoas, modoManual ? 1 : 0, extra);
  if (mqtt.connected()) mqtt.publish(TOPICO_ESTADO, json);

  Serial.printf("%lu,%.1f,%.0f,%.1f,%.1f,%.1f,%d,%d,%.1f\n", passo, c, sp, e, de, u, pessoas, modoManual ? 1 : 0, extra);
}

// =============================================================================
// MQTT: recebe comandos do dashboard
// =============================================================================
void callbackMqtt(char* topico, byte* payload, unsigned int tamanho) {
  char msg[32];
  unsigned int n = min(tamanho, (unsigned int)(sizeof(msg) - 1));
  memcpy(msg, payload, n);
  msg[n] = '\0';
  String t(topico);

  if (t == TOPICO_SP1)          setpoints[0] = atof(msg);
  else if (t == TOPICO_SP2)     setpoints[1] = atof(msg);
  else if (t == TOPICO_SP3)     setpoints[2] = atof(msg);
  else if (t == TOPICO_ATIVO)   spAtivo = constrain(atoi(msg), 1, 3) - 1;
  else if (t == TOPICO_PESSOAS) pessoas = constrain(atoi(msg), 0, 60);
  else if (t == TOPICO_MANUAL) {
    float v = atof(msg);
    if (v < 0) {
      modoManual = false;                  // volta para malha fechada (fuzzy)
    } else {
      modoManual = true;                   // malha aberta: exaustor fixo
      uManual = constrain(v, 0.0f, 100.0f);
    }
  }
  else if (t == TOPICO_RESET) {
    co2 = C_EXT;
    co2Anterior = C_EXT;
    passo = 0;
  }
  Serial.printf("# MQTT %s = %s\n", topico, msg);   // linhas com # não entram no CSV
}

void conectarMqtt() {
  if (mqtt.connected() || millis() - ultimaTentativaMqtt < 5000) return;
  ultimaTentativaMqtt = millis();

  String id = "esp32-co2-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  if (mqtt.connect(id.c_str())) {
    mqtt.subscribe(TOPICO_SP1);
    mqtt.subscribe(TOPICO_SP2);
    mqtt.subscribe(TOPICO_SP3);
    mqtt.subscribe(TOPICO_ATIVO);
    mqtt.subscribe(TOPICO_PESSOAS);
    mqtt.subscribe(TOPICO_RESET);
    mqtt.subscribe(TOPICO_MANUAL);
    Serial.println("# MQTT conectado");
  } else {
    Serial.printf("# MQTT falhou (estado %d), tentando de novo em 5 s\n", mqtt.state());
  }
}

// =============================================================================
// SETUP E LOOP
// =============================================================================
void setup() {
  Serial.begin(115200);

  pinMode(PINO_VERDE, OUTPUT);
  pinMode(PINO_AMARELO, OUTPUT);
  pinMode(PINO_VERMELHO, OUTPUT);
  pinMode(PINO_POT, INPUT);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PINO_EXAUSTOR, 5000, 8);
#else
  ledcSetup(0, 5000, 8);
  ledcAttachPin(PINO_EXAUSTOR, 0);
#endif

  Serial.print("# Conectando ao Wi-Fi");
  WiFi.begin(WIFI_SSID, WIFI_SENHA, 6);
  while (WiFi.status() != WL_CONNECTED) {
    delay(250);
    Serial.print(".");
  }
  Serial.println(" ok");

  mqtt.setServer(MQTT_BROKER, MQTT_PORTA);
  mqtt.setCallback(callbackMqtt);

  Serial.println("passo,co2,sp,e,de,u,pessoas,modo,extra");   // cabeçalho do CSV (modo: 0 = fuzzy, 1 = malha aberta)
}

void loop() {
  conectarMqtt();
  mqtt.loop();   // mantém o MQTT vivo: nada de delay() no loop

  if (millis() - ultimoPasso < PASSO_MS) return;
  ultimoPasso = millis();

  // 1. Leituras: CO2 da sala e perturbação analógica
  float c  = lerSensor();
  extra    = lerPerturbacao();
  float sp = setpoints[spAtivo];

  // 2. Erro e variação do erro (Δe pela medição: sem pico na troca de SP)
  erro  = c - sp;
  dErro = c - co2Anterior;
  co2Anterior = c;

  // 3. Controlador fuzzy (malha fechada) ou exaustor fixo (malha aberta)
  if (modoManual) {
    saida = uManual;
  } else {
    float muE[5], muDE[5], agregado[N_PONTOS];
    fuzzificar(erro, dErro, muE, muDE);
    inferir(muE, muDE, agregado);
    saida = defuzzificar(agregado);
  }

  // 4. Publicação do estado deste passo
  publicar(c, sp, erro, dErro, saida);

  // 5. Atuação: exaustor + avanço da planta
  atuar(saida);
  passo++;
}
