/*
 * =====================================================================
 *  ROBÔ SUMÔ 500g — ESP32 | FreeRTOS dual-core | Duplo PID (Visão + Inércia)
 * =====================================================================
 *  Core 0: ToF x3, receptor IR (start/stop), chave de modo, OLED, LED
 *  Core 1: QRE, giroscópio Z, máquina de estados, PWM (tempo real)
 *  loop(): modo Bluepad (controle de videogame) quando a chave GPIO 14 estiver ativa
 *
 *  Controle IR (mesma lógica do código do Nano):
 *    Botão 1 = READY (calibra QRE/giro; LED pisca 500 ms)
 *    Botão 2 = EXECUTANDO (conta 5 s e luta; LED aceso)
 *    Botão 3 = STOP (para tudo; LED pisca 250 ms)
 *  LED: PARADO apagado | READY 500 ms | EXECUTANDO fixo | STOP 250 ms | FALHA 100 ms
 *
 *  Convenções: velocidade +255 = frente; yaw + = horário; erro de visão -1 = esq, +1 = dir;
 *  PID aplicado como esq = base + c ; dir = base - c.
 *
 *  Bluepad32: exige o pacote de placas "esp32_bluepad32". Se compilar no core
 *  oficial da Espressif, ponha USAR_BLUEPAD em 0.
 */

#define USAR_BLUEPAD 1

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <IRremote.hpp>
#if USAR_BLUEPAD
#include <Bluepad32.h>
#endif

// =====================================================================
// 1. PINAGEM E ENDEREÇOS
// =====================================================================
constexpr uint8_t PIN_SDA = 21, PIN_SCL = 22;
constexpr uint8_t PIN_XSHUT_ESQ = 23, PIN_XSHUT_CEN = 19, PIN_XSHUT_DIR = 18;
constexpr uint8_t ADDR_TOF_ESQ = 0x30, ADDR_TOF_DIR = 0x31, ADDR_TOF_CEN = 0x29;
constexpr uint8_t ADDR_MPU = 0x68, ADDR_OLED = 0x3C;

// DRV8833: IN1, IN2 (OUT1/OUT2 = motor ESQUERDO) | IN3, IN4 (OUT3/OUT4 = motor DIREITO)
constexpr uint8_t PIN_MOTOR[4] = {26, 25, 33, 32};

constexpr uint8_t PIN_QRE_ESQ = 39, PIN_QRE_DIR = 34;   // ADC1, só entrada
constexpr uint8_t PIN_SWITCH_MODO = 14;                 // switch ao 3V3: fechado (HIGH) = Bluepad; aberto (LOW) = autônomo
constexpr uint8_t PIN_IR = 36, PIN_LED = 27;
#define NIVEL_BLUEPAD HIGH

// =====================================================================
// 2. PARÂMETROS DE AJUSTE
// =====================================================================
constexpr uint32_t FREQ_PWM = 20000;
constexpr uint8_t  RES_PWM_BITS = 10;
constexpr uint32_t PWM_MAX_DUTY = (1u << RES_PWM_BITS) - 1;
#define MOTOR_SLOW_DECAY 1
#define INVERTE_MOTOR_ESQ false
#define INVERTE_MOTOR_DIR false

constexpr int VEL_BUSCA = 110, VEL_TRACKING = 180, VEL_ATAQUE = 255;
// Busca: 1 = anda em linha reta até a borda (a borda faz recuar e girar), 0 = gira parado procurando.
#define BUSCA_EM_LINHA 1
constexpr int VEL_RECUPERA = 190;            // PWM do giro de recuperação (era o VEL_BUSCA=110, lento)
#define BUSCA_RECUPERA 1                 // perdeu o alvo: gira no lugar para o último lado antes de voltar a patrulhar
constexpr float    RECUPERA_GRAUS  = 270;     // máximo de giro na recuperação (360 deixava ele rodando muito)
constexpr uint32_t RECUPERA_MAX_MS = 1400;    // tempo máximo da recuperação
constexpr uint32_t LUNGE_MS = 220;            // perdeu o alvo à frente: arranca reto a 255 antes de girar (alvo fugindo)
constexpr uint32_t LUNGE_JANELA_MS = 400;     // só vale se o centro viu o alvo há menos que isso
constexpr int VEL_BUSCA_FRENTE = 150;
constexpr int VEL_RECUO = 200, VEL_GIRO_FUGA = 200;

// ToF em disparo único (rangingTest): só vale leitura com RangeStatus 0.
// O piso volta com st2 (sinal fraco) e o oponente com st0. (No modo contínuo o status vinha sempre 0.)
// ---- FILTRO DE CADA ToF (independentes: ajuste um sem mexer nos outros) ----
// sinal mínimo (Mcps) | exige RangeStatus 0? | distância mínima | distância máxima (mm)
// Piso medido (sig): ESQ 2,4-2,7 | CEN 0,7-0,9 | DIR 1,0-1,3. Corte logo acima do piso de cada um.
struct FiltroToF {
  float sigMin; bool exigeSt0; int distMinMm; int distMaxMm;
  bool passa(uint8_t st, int mm, float sig) const {   // método (não função livre): evita protótipo antes dos enums
    return mm > 0 && mm < 8190 && mm >= distMinMm && mm <= distMaxMm && sig >= sigMin && (!exigeSt0 || st == 0);
  }
};
constexpr FiltroToF FILTRO_ESQ = {3.5f, false, 0, 600};
constexpr FiltroToF FILTRO_CEN = {1.5f, false, 0, 600};
constexpr FiltroToF FILTRO_DIR = {2.0f, false, 0, 600};
// ToF: 1 = modo contínuo (3 sensores em paralelo, ~50 Hz, barramento livre p/ o giroscópio), com o sinal lido do
// registrador de resultado. 0 = disparo único (rangingTest, ~12 Hz, segura o I2C ~75 ms por ciclo).
#define TOF_CONTINUO 1
constexpr uint16_t TOF_PERIODO_MS = 20;
constexpr int  DIST_INVALIDA = 8190;
constexpr int  DIST_MAX_VALIDA_MM = 600;
constexpr int  DIST_ATAQUE_ENTRA_MM = 250, DIST_ATAQUE_SAI_MM = 350;
constexpr float ERRO_MAX_ATAQUE = 0.35f;
constexpr uint32_t TOF_TIMEOUT_MS = 250;   // ciclo dos 3 sensores ~80 ms
constexpr uint32_t TEMPO_PERDA_MS = 100, TEMPO_PERDA_ATAQUE_MS = 80;
constexpr float ANGULO_MAX_ATAQUE = 40.0f;

// 1 = liga a máscara (o fantasma vem da abertura do chassi, que não pode ser alterada). 0 = desliga.
#define USAR_MASCARA_FANTASMA 0   // piso agora é descartado pelo status (st != 0); máscara por distância não é mais necessária
// "Fantasma" do ToF: leitura fixa com o campo livre.
// Meça com o teste 9 (espaço livre) e ajuste. Leituras dentro da faixa são ignoradas.
constexpr int FANTASMA_ESQ_MM = 48, FANTASMA_CEN_MM = 61, FANTASMA_DIR_MM = 52;
constexpr int FANTASMA_TOL_MM = 10;
// Em ATTACK, leitura do centro na faixa do fantasma = provável contato com o oponente:
// segue empurrando por até este tempo desde a última leitura clara.
constexpr uint32_t TEMPO_CONTATO_MS = 600;

// Offset por sensor (mm): corrige diferença constante de leitura por altura/recuo diferentes.
// leitura_corrigida = leitura - OFFSET. Calibre com parede plana a 100/200/300 mm.
constexpr int OFFSET_ESQ_MM = 0, OFFSET_CEN_MM = 0, OFFSET_DIR_MM = 0;

constexpr uint32_t CALIB_MS = 3000;          // calibração dentro do estado READY
constexpr uint32_t TEMPO_START_MS = 5;       // TESTE: 5 ms. Regra oficial = 5000 (5 s) -> voltar antes da competição
constexpr int QRE_MARGEM_MIN = 1000;
constexpr int QRE_LIMIAR_MIN_VALIDO = 300;
constexpr int QRE_MEDIA_MIN = 250;             // média abaixo disso = sensor solto/sem leitura
constexpr uint8_t QRE_CONFIRMACOES = 2;
constexpr uint32_t TEMPO_RECUO_MS = 120;
constexpr float ANGULO_FUGA = 135.0f;            // (reserva, sem giroscópio)
// Modo guiado pelo MPU: o ToF só diz o LADO; o ângulo e a parada vêm do giroscópio (PID de yaw).
#define MODO_GUIA_MPU 1
constexpr float ANGULO_LATERAL = 45.0f;          // alvo visto só por um lateral: gira 45° para esse lado
constexpr float ANGULO_FUGA_UM = 135.0f;         // borda em 1 sensor: gira 135° (aponta para o centro; 90° deixava ele rente à borda)
constexpr float ANGULO_FUGA_DOIS = 90.0f;        // borda nos 2 sensores: gira 90°
constexpr float TOL_GUIA_GRAUS = 4.0f;           // chegou: |erro de yaw| <= 4°
constexpr uint32_t TEMPO_GUIA_MAX_MS = 450;      // trava de segurança do giro lateral (45°)
constexpr uint32_t TEMPO_GIRO_GUIA_MAX_MS = 600; // idem, giro de fuga da borda (90°)
constexpr uint32_t TEMPO_GIRO_90_MS = 220;       // sem giroscópio: tempo p/ girar ~90° a VEL_GIRO_FUGA (meça e ajuste)
constexpr int PWM_MIN_GIRO = 110;                // mínimo que gira o robô (medido no teste de motores)
constexpr uint32_t TEMPO_GIRO_MAX_MS = 600;

constexpr float GYRO_LSB_POR_DPS = 32.8f;    // ±1000 °/s
constexpr float GYRO_SINAL = 1.0f;
constexpr uint8_t GYRO_FALHAS_MAX = 20;

// Bluepad
constexpr int BP_DEADZONE = 50;
constexpr float BP_PASSO_RAMPA = 8.0f;

#define OLED_DURANTE_COMBATE false
#define DEBUG_SERIAL true

// =====================================================================
// 3. TIPOS E VARIÁVEIS GLOBAIS
// =====================================================================
enum EstadoRobo : uint8_t {
  ST_PARADO, ST_READY, ST_START, ST_SEARCH, ST_TRACKING, ST_ATTACK, ST_EDGE, ST_STOP, ST_FALHA
};
enum FaseBorda : uint8_t { FB_RECUO, FB_GIRO };
enum EventoSistema : uint8_t { EV_NENHUM = 0, EV_READY = 1, EV_GO = 2, EV_STOP = 3 };

// ---- Compartilhadas entre núcleos ----
volatile int      distEsq = DIST_INVALIDA, distCen = DIST_INVALIDA, distDir = DIST_INVALIDA;
volatile uint8_t  stDbg[3] = {9, 9, 9};            // diagnóstico: status e sinal bruto (0=ESQ 1=CEN 2=DIR)
volatile float    sigDbg[3] = {0, 0, 0};
volatile uint32_t tofUltimaMs = 0, tofSeq = 0;
volatile uint32_t seqSens[3] = {0, 0, 0};          // nº de leituras concluídas por sensor (0=ESQ 1=CEN 2=DIR)
volatile bool     modoBluepad = false;
volatile bool     bluepadConectado = false;
volatile uint8_t  evtSistema = EV_NENHUM;      // Core 0 -> Core 1 (IR)
volatile EstadoRobo estadoAtual = ST_PARADO;
volatile float    yawDebug = 0;
volatile int      qreDebugEsq = 0, qreDebugDir = 0;

Adafruit_VL53L0X sensorEsq, sensorDir, sensorCen;
bool tofOkEsq = false, tofOkDir = false, tofOkCen = false;
Adafruit_SSD1306 display(128, 64, &Wire, -1);
bool oledOK = false, mpuOK = false;
SemaphoreHandle_t mutexI2C;
TaskHandle_t hCore0, hCore1;

// =====================================================================
// 4. FUNÇÕES AUXILIARES
// =====================================================================
static inline float limitar(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline bool  distValida(int d) { return d < DIST_MAX_VALIDA_MM; }
static inline int   corrigirDist(int d, int off) { return (d >= DIST_INVALIDA) ? d : max(0, d - off); }

struct PID {
  float kp, ki, kd, limI, limOut, zonaMorta, atenuacao, alfaD;
  float iTerm = 0, erroAnt = 0, dFilt = 0;
  bool primeiro = true;
  PID(float kp_, float ki_, float kd_, float limI_, float limOut_, float zona_, float aten_, float alfa_)
      : kp(kp_), ki(ki_), kd(kd_), limI(limI_), limOut(limOut_), zonaMorta(zona_), atenuacao(aten_), alfaD(alfa_) {}
  void reset() { iTerm = 0; erroAnt = 0; dFilt = 0; primeiro = true; }
  float calcular(float erro, float dt) {
    if (dt < 1e-4f) dt = 1e-4f;
    iTerm = limitar(iTerm + ki * erro * dt, -limI, limI);          // anti-windup
    float dBruta = primeiro ? 0.0f : (erro - erroAnt) / dt;
    primeiro = false; erroAnt = erro;
    dFilt += alfaD * (dBruta - dFilt);
    float saida = kp * erro + iTerm + kd * dFilt;
    if (fabsf(erro) < zonaMorta) saida *= atenuacao;               // anti-trepidação
    return limitar(saida, -limOut, limOut);
  }
};

//            Kp     Ki    Kd    limI  limOut zona  aten  alfaD
PID pidVisao   (110.0f, 0.0f, 1.5f, 40.0f, 120.0f, 0.05f, 0.67f, 0.3f);
PID pidInercial(  6.0f, 0.5f, 0.15f, 50.0f, 120.0f, 1.5f,  0.67f, 0.2f);
PID pidGiro    (  8.0f, 0.0f, 0.3f,  0.0f, 200.0f, 2.0f,  1.0f,  0.2f);   // yaw: erro em graus -> PWM de giro

float calcularErroVisao(int dE, int dC, int dD, bool &alvoVisivel) {
  float wE = distValida(dE) ? (DIST_MAX_VALIDA_MM - dE) : 0.0f;
  float wC = distValida(dC) ? (DIST_MAX_VALIDA_MM - dC) : 0.0f;
  float wD = distValida(dD) ? (DIST_MAX_VALIDA_MM - dD) : 0.0f;
  float soma = wE + wC + wD;
  alvoVisivel = soma > 0.0f;
  return alvoVisivel ? (wD - wE) / soma : 0.0f;
}

// ---- LEDC (core 2.x e 3.x) ----
void configurarPWM() {
  for (uint8_t i = 0; i < 4; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_MOTOR[i], FREQ_PWM, RES_PWM_BITS);
#else
    ledcSetup(i, FREQ_PWM, RES_PWM_BITS);
    ledcAttachPin(PIN_MOTOR[i], i);
#endif
  }
}
static inline void pwmEscrever(uint8_t idx, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_MOTOR[idx], duty);
#else
  ledcWrite(idx, duty);
#endif
}

// Canal de ponte H; idxA = pino que recebe PWM para "frente"
static void motorCanal(uint8_t idxA, uint8_t idxB, int vel) {
  vel = constrain(vel, -255, 255);
  uint32_t mag = ((uint32_t)abs(vel) * PWM_MAX_DUTY) / 255;
#if MOTOR_SLOW_DECAY
  if (vel >= 0) { pwmEscrever(idxA, PWM_MAX_DUTY);       pwmEscrever(idxB, PWM_MAX_DUTY - mag); }
  else          { pwmEscrever(idxA, PWM_MAX_DUTY - mag); pwmEscrever(idxB, PWM_MAX_DUTY); }
#else
  if (vel >= 0) { pwmEscrever(idxA, mag); pwmEscrever(idxB, 0); }
  else          { pwmEscrever(idxA, 0);   pwmEscrever(idxB, mag); }
#endif
}

// Esquerdo = OUT1/OUT2 (IN1/IN2), frente = IN1. Direito = OUT3/OUT4 (IN3/IN4), frente = IN4.
void moverMotores(int velEsq, int velDir) {
  if (INVERTE_MOTOR_ESQ) velEsq = -velEsq;
  if (INVERTE_MOTOR_DIR) velDir = -velDir;
  motorCanal(0, 1, velEsq);
  motorCanal(3, 2, velDir);
}

void aplicarDiferencial(float base, float corr) {
  float e = base + corr, d = base - corr;
  if (e > 255)  { d -= (e - 255);  e = 255; }
  if (d > 255)  { e -= (d - 255);  d = 255; }
  if (e < -255) { d += (-255 - e); e = -255; }
  if (d < -255) { e += (-255 - d); d = -255; }
  moverMotores((int)e, (int)d);
}

// ---- MPU6050 ----
static bool mpuEscrever(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(ADDR_MPU); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool mpuIniciar() {
  bool ok = mpuEscrever(0x6B, 0x01);
  ok &= mpuEscrever(0x19, 0x00);
  ok &= mpuEscrever(0x1A, 0x03);
  ok &= mpuEscrever(0x1B, 0x10);
  return ok;
}
bool mpuLerGiroZ(int16_t &bruto) {
  Wire.beginTransmission(ADDR_MPU); Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)ADDR_MPU, (uint8_t)2) != 2) return false;
  uint8_t h = Wire.read(), l = Wire.read();
  bruto = (int16_t)((h << 8) | l);
  return true;
}

// ---- ToF ----
bool iniciarToF(Adafruit_VL53L0X &s, uint8_t addr, uint8_t pinX) {
  digitalWrite(pinX, HIGH);
  delay(15);
  bool ok = s.begin(addr, false, &Wire, Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED);
#if TOF_CONTINUO
  ok = ok && s.startRangeContinuous(TOF_PERIODO_MS);
#endif
  if (!ok) digitalWrite(pinX, LOW);
  return ok;
}
// Proteção: se o sinal lido do registrador nunca passar de 0,5 enquanto o sensor reporta distâncias plausíveis (o piso
// sempre devolve >0,7), a leitura do sinal está errada -> o corte por intensidade é desligado em vez de cegar o robô.
static bool sigConfiavel = true, sigJaVisto = false;
static uint16_t nPlausivel = 0;
// Resultado do ToF: 12 bytes a partir de 0x14. Sinal de retorno (9.7 em [6..7]) em Mcps; status bruto em [0].
static bool lerRegsToF(uint8_t addr, float &sig, uint8_t &raw) {
  Wire.beginTransmission(addr); Wire.write(0x14);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)12) != 12) return false;
  uint8_t b[12];
  for (uint8_t i = 0; i < 12; i++) b[i] = Wire.read();
  raw = (b[0] & 0x78) >> 3;
  sig = (float)(((uint16_t)b[6] << 8) | b[7]) / 128.0f;
  return true;
}
static bool lerUmToF(Adafruit_VL53L0X &s, bool ok, volatile int &destino, uint8_t idx) {
  if (!ok) return false;
  const FiltroToF &f = (idx == 0) ? FILTRO_ESQ : (idx == 1) ? FILTRO_CEN : FILTRO_DIR;
  uint16_t mm = 0; float sig = 0; uint8_t st = 0;
#if TOF_CONTINUO
  const uint8_t addr = (idx == 0) ? ADDR_TOF_ESQ : (idx == 1) ? ADDR_TOF_CEN : ADDR_TOF_DIR;
  if (xSemaphoreTake(mutexI2C, pdMS_TO_TICKS(5)) != pdTRUE) return false;
  const bool pronto = s.isRangeComplete();
  bool lido = false;
  if (pronto) { lido = lerRegsToF(addr, sig, st); mm = s.readRangeResult(); }   // readRangeResult limpa a interrupção
  xSemaphoreGive(mutexI2C);
  if (!pronto || !lido) return false;
  stDbg[idx] = st; st = 0;                         // st bruto só p/ diagnóstico; o filtro usa o sinal
#else
  VL53L0X_RangingMeasurementData_t m;
  if (xSemaphoreTake(mutexI2C, pdMS_TO_TICKS(40)) != pdTRUE) return false;
  s.rangingTest(&m, false);                       // bloqueia ~25 ms
  xSemaphoreGive(mutexI2C);
  mm = m.RangeMilliMeter; sig = m.SignalRateRtnMegaCps / 65536.0f; st = m.RangeStatus; stDbg[idx] = st;
#endif
  sigDbg[idx] = sig;
  seqSens[idx] = seqSens[idx] + 1;
#if TOF_CONTINUO
  if (mm > 0 && mm < 1500) {
    if (sig >= 0.5f) sigJaVisto = true;
    else if (++nPlausivel > 60 && !sigJaVisto) sigConfiavel = false;
  }
#endif
  destino = f.passa(st, mm, sigConfiavel ? sig : 99.0f) ? (int)mm : DIST_INVALIDA;   // sinal fraco (piso) = sem alvo
  return true;
}

const char *nomeEstado(EstadoRobo e) {
  switch (e) {
    case ST_PARADO: return "PARADO";  case ST_READY: return "READY";
    case ST_START: return "START";    case ST_SEARCH: return "SEARCH";
    case ST_TRACKING: return "TRACK"; case ST_ATTACK: return "ATTACK";
    case ST_EDGE: return "BORDA!";    case ST_STOP: return "STOP";
    default: return "FALHA";
  }
}

// =====================================================================
// 5. BLUEPAD (modo controle de videogame) — roda no loop() do Arduino
// =====================================================================
#if USAR_BLUEPAD
ControllerPtr controle = nullptr;
static float rampaEsq = 0, rampaDir = 0;

void onConnectedController(ControllerPtr ctl) {
  Serial.println("Controle conectado!");
  controle = ctl; bluepadConectado = true;
}
void onDisconnectedController(ControllerPtr ctl) {
  Serial.println("Controle desconectado!");
  controle = nullptr; bluepadConectado = false;
  rampaEsq = rampaDir = 0;
  moverMotores(0, 0);
}

static float rampa(float atual, float alvo, float passo) {
  if (atual < alvo) { atual += passo; if (atual > alvo) atual = alvo; }
  else if (atual > alvo) { atual -= passo; if (atual < alvo) atual = alvo; }
  return atual;
}

// Gatilhos = acelera/ré; analógico X = direção (só com gatilho pressionado).
static void controlarBluepad() {
  if (controle == nullptr || !controle->isConnected()) {
    rampaEsq = rampaDir = 0; moverMotores(0, 0); return;
  }
  int rawF = controle->throttle(), rawR = controle->brake();
  bool gatilho = (rawF > 30 || rawR > 30);
  float acel = ((float)rawF - (float)rawR) / 1023.0f * 255.0f;
  float dir = 0;
  if (gatilho) {
    int ax = controle->axisX();
    if (abs(ax) < BP_DEADZONE) ax = 0;
    dir = (float)ax / 512.0f * 255.0f;
  }
  float e = gatilho ? limitar(acel + dir, -255, 255) : 0;
  float d = gatilho ? limitar(acel - dir, -255, 255) : 0;
  rampaEsq = rampa(rampaEsq, e, BP_PASSO_RAMPA);
  rampaDir = rampa(rampaDir, d, BP_PASSO_RAMPA);
  moverMotores((int)rampaEsq, (int)rampaDir);
}
#endif

// =====================================================================
// 6. SETUP / LOOP
// =====================================================================
void taskComunicacao(void *);
void taskControle(void *);

void setup() {
  Serial.begin(115200);
  mutexI2C = xSemaphoreCreateMutex();

  configurarPWM();
  moverMotores(0, 0);

  pinMode(PIN_LED, OUTPUT); digitalWrite(PIN_LED, LOW);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_QRE_ESQ, ADC_11db);
  analogSetPinAttenuation(PIN_QRE_DIR, ADC_11db);
  pinMode(PIN_SWITCH_MODO, INPUT_PULLDOWN);   // switch liga o pino ao 3V3

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(10);

  pinMode(PIN_XSHUT_ESQ, OUTPUT); pinMode(PIN_XSHUT_DIR, OUTPUT); pinMode(PIN_XSHUT_CEN, OUTPUT);
  digitalWrite(PIN_XSHUT_ESQ, LOW); digitalWrite(PIN_XSHUT_DIR, LOW); digitalWrite(PIN_XSHUT_CEN, LOW);
  delay(20);
  tofOkEsq = iniciarToF(sensorEsq, ADDR_TOF_ESQ, PIN_XSHUT_ESQ);
  tofOkDir = iniciarToF(sensorDir, ADDR_TOF_DIR, PIN_XSHUT_DIR);
  tofOkCen = iniciarToF(sensorCen, ADDR_TOF_CEN, PIN_XSHUT_CEN);
  mpuOK = mpuIniciar();
  Serial.printf("ToF E:%d D:%d C:%d | MPU:%d | leitura: %s\n", tofOkEsq, tofOkDir, tofOkCen, mpuOK, TOF_CONTINUO ? "continuo+sinal" : "disparo unico");

#if USAR_BLUEPAD
  BP32.setup(&onConnectedController, &onDisconnectedController);
#endif

  xTaskCreatePinnedToCore(taskComunicacao, "Com",  8192, NULL, 1, &hCore0, 0);
  xTaskCreatePinnedToCore(taskControle,    "Ctrl", 8192, NULL, 5, &hCore1, 1);
}

// loop() (Core 1, prioridade baixa): só serve ao Bluepad.
void loop() {
#if USAR_BLUEPAD
  BP32.update();
  if (modoBluepad) controlarBluepad();
#endif
  vTaskDelay(pdMS_TO_TICKS(10));
}

// =====================================================================
// 7. CORE 0 — COMUNICAÇÃO (ToF, IR, chave, LED, OLED)
// =====================================================================
static void lerToFs() {
  bool novo = false;
  novo |= lerUmToF(sensorEsq, tofOkEsq, distEsq, 0);
  novo |= lerUmToF(sensorDir, tofOkDir, distDir, 2);
  novo |= lerUmToF(sensorCen, tofOkCen, distCen, 1);
  if (novo) { tofUltimaMs = millis(); tofSeq = tofSeq + 1; }
}

// IR vira EVENTO para o Core 1 (mesmos códigos do código do Nano)
static void lerIR() {
  if (!IrReceiver.decode()) return;
  if (IrReceiver.decodedIRData.protocol != UNKNOWN &&
      !(IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT)) {
    uint8_t cmd = IrReceiver.decodedIRData.command;
    if (cmd == 0x0 || cmd == 0x45 || cmd == 0x16)      evtSistema = EV_READY;
    else if (cmd == 0x1 || cmd == 0x46 || cmd == 0x19) evtSistema = EV_GO;
    else if (cmd == 0x2 || cmd == 0x47 || cmd == 0xD)  evtSistema = EV_STOP;
#if DEBUG_SERIAL
    Serial.printf("IR cmd=0x%02X\n", cmd);
#endif
  }
  IrReceiver.resume();
}

// LED não bloqueante (lógica do código do Nano)
static void atualizarLED(uint32_t agora) {
  static uint32_t t = 0; static bool nivel = false;
  if (modoBluepad) {                                   // Bluepad: aceso = conectado, pisca 1 s = esperando
    if (bluepadConectado) { digitalWrite(PIN_LED, HIGH); return; }
    if (agora - t >= 1000) { nivel = !nivel; digitalWrite(PIN_LED, nivel); t = agora; }
    return;
  }
  uint16_t periodo = 0;
  switch (estadoAtual) {
    case ST_PARADO: digitalWrite(PIN_LED, LOW); return;
    case ST_START: case ST_SEARCH: case ST_TRACKING: case ST_ATTACK: case ST_EDGE:
      digitalWrite(PIN_LED, HIGH); return;               // EXECUTANDO
    case ST_READY: periodo = 500; break;
    case ST_STOP:  periodo = 250; break;
    default:       periodo = 100; break;                 // FALHA
  }
  if (agora - t >= periodo) { nivel = !nivel; digitalWrite(PIN_LED, nivel); t = agora; }
}

static void desenharOLED() {
  display.clearDisplay();

  display.fillRect(0, 0, 128, 11, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
  display.setCursor(2, 2);
  display.print("BAD BOTS | ");
  display.print(modoBluepad ? "BLUEPAD" : "AUTONOMO");

  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 15);
  display.print("STATUS: ");
  display.print(modoBluepad ? (bluepadConectado ? "CONECTADO" : "AGUARDA") : nomeEstado(estadoAtual));
  display.drawLine(0, 25, 128, 25, SSD1306_WHITE);

  display.setCursor(0, 30);
  display.printf("E:%-4d C:%-4d D:%-4d", (int)distEsq, (int)distCen, (int)distDir);
  display.setCursor(0, 42);
  display.printf("QRE E:%-4d D:%-4d", (int)qreDebugEsq, (int)qreDebugDir);
  display.setCursor(0, 54);
  display.printf("YAW: %-6.1f", (float)yawDebug);

  if (xSemaphoreTake(mutexI2C, pdMS_TO_TICKS(30)) == pdTRUE) {
    display.display();
    xSemaphoreGive(mutexI2C);
  }
}

void taskComunicacao(void *) {
  if (xSemaphoreTake(mutexI2C, portMAX_DELAY) == pdTRUE) {
    oledOK = display.begin(SSD1306_SWITCHCAPVCC, ADDR_OLED);
    xSemaphoreGive(mutexI2C);
  }
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  IrReceiver.begin(PIN_IR, DISABLE_LED_FEEDBACK);

  TickType_t tick = xTaskGetTickCount();
  uint32_t tOled = 0, tSerial = 0;
  uint8_t votosBP = 0, votosAuto = 0;

  for (;;) {
    lerToFs();
    lerIR();

    // Chave com debounce (3 leituras iguais)
    if (digitalRead(PIN_SWITCH_MODO) == NIVEL_BLUEPAD) { votosBP++; votosAuto = 0; }
    else                                               { votosAuto++; votosBP = 0; }
    if (votosBP >= 3)   { modoBluepad = true;  votosBP = 3; }
    if (votosAuto >= 3) { modoBluepad = false; votosAuto = 3; }

    uint32_t agora = millis();
    atualizarLED(agora);

    EstadoRobo est = estadoAtual;
    bool oledPermitido = OLED_DURANTE_COMBATE || modoBluepad || est == ST_PARADO || est == ST_READY ||
                         est == ST_STOP || est == ST_FALHA;
    if (oledOK && oledPermitido && agora - tOled >= 250) { desenharOLED(); tOled = agora; }

#if DEBUG_SERIAL
    if (agora - tSerial >= 200) {
      tSerial = agora;
      Serial.printf("%s%s E%d(r%u s%.1f) C%d(r%u s%.1f) D%d(r%u s%.1f) yaw%.1f qre %d/%d\n",
                    modoBluepad ? "[BP] " : "", nomeEstado(est),
                    (int)distEsq, (unsigned)stDbg[0], (float)sigDbg[0],
                    (int)distCen, (unsigned)stDbg[1], (float)sigDbg[1],
                    (int)distDir, (unsigned)stDbg[2], (float)sigDbg[2],
                    (float)yawDebug, (int)qreDebugEsq, (int)qreDebugDir);
    }
#endif
    vTaskDelayUntil(&tick, pdMS_TO_TICKS(5));
  }
}

// =====================================================================
// 8. CORE 1 — TEMPO REAL (variáveis abaixo são exclusivas deste núcleo)
// =====================================================================
static float yaw = 0, taxaZ = 0, gyroBias = 0, setpointYaw = 0, yawInicioGiro = 0;
static bool  giroOK = true, rawNovo = false, calibrado = false;
static float gyroSinalRt = GYRO_SINAL;           // sinal do giroscópio em uso (se inverter sozinho, vem para cá)
static int16_t ultimoRaw = 0;
static uint8_t falhasGiro = 0, contBorda = 0;
static int   limiarEsq = 0, limiarDir = 0;
static int8_t ultimoLado = 1, ladoFuga = 1;
static bool goPendente = false;               // START apertado antes de a calibração terminar: larga sozinho ao fim dela
static bool lungeRecupera = false;
static bool buscaRecupera = false; static float yawRecupera = 0; static uint32_t tRecupera = 0;
static FaseBorda faseBorda = FB_RECUO;
static uint32_t tRecuoMs = 0, tGiroMs = 0, tEstadoMs = 0;
static uint32_t tUltimoAlvoMs = 0, tUltimoCentroMs = 0, tPidVisaoMs = 0, seqVisao = 0;
static float saidaVisao = 0;
static bool guiaGirando = false, fugaAmbos = false;
static float yawInicioGuia = 0;
static uint32_t tGuiaMs = 0, tFimGuiaMs = 0, seqFim[3] = {0, 0, 0};
static bool esperaFresco = false;
static float guiaGiro(float erroGraus, float dtl) {      // PID do MPU, com PWM mínimo que vence o atrito
  float s = pidGiro.calcular(erroGraus, dtl);
  if (fabsf(s) < PWM_MIN_GIRO) s = (s >= 0) ? PWM_MIN_GIRO : -PWM_MIN_GIRO;
  return s;
}
// Giro comandado para 'lado' (+1 direita, -1 esquerda) a partir de yawIni. Protege contra giroscópio com sinal trocado
// ou parado, que faria o PID girar até o tempo máximo (~360°):
//  - 120 ms depois, yaw andou >15° para o lado ERRADO -> inverte o sinal do giro e espelha o yaw;
//  - 250 ms depois, yaw quase não saiu do lugar -> giroscópio descartado (cai no giro por tempo).
static void conferirSinalGiro(float yawIni, int8_t lado, uint32_t decorridoMs) {
  const float andou = (yaw - yawIni) * lado;
  if (decorridoMs >= 120 && andou < -15.0f) {
    gyroSinalRt = -gyroSinalRt;
    yaw = yawIni - (yaw - yawIni); taxaZ = -taxaZ;
#if DEBUG_SERIAL
    Serial.println("# GYRO_SINAL invertido automaticamente: ponha GYRO_SINAL = -1 no codigo");
#endif
  } else if (decorridoMs >= 250 && fabsf(yaw - yawIni) < 5.0f) {
    giroOK = false;
#if DEBUG_SERIAL
    Serial.println("# Giroscopio sem resposta no giro: usando giro por tempo");
#endif
  }
}
// Acumuladores da calibração (estado READY)
static int32_t somaE = 0, somaD = 0, minE = 4095, maxE = 0, minD = 4095, maxD = 0, nAmostras = 0, nRaw = 0;
static int64_t somaRaw = 0;

static void mudarEstado(EstadoRobo novo) {
  uint32_t agora = millis();
  const EstadoRobo ant = estadoAtual;
  estadoAtual = novo;
  tEstadoMs = agora;
  if (novo == ST_TRACKING) { pidVisao.reset(); saidaVisao = 0; tPidVisaoMs = agora; seqVisao = tofSeq;
                             guiaGirando = false; esperaFresco = false; pidGiro.reset(); }
  if (novo == ST_ATTACK)   { pidInercial.reset(); tUltimoCentroMs = agora; }
  if (novo == ST_SEARCH)   { pidInercial.reset(); setpointYaw = yaw;
#if BUSCA_RECUPERA
                             buscaRecupera = (ant == ST_TRACKING || ant == ST_ATTACK);
                             yawRecupera = yaw; tRecupera = agora;
                             lungeRecupera = buscaRecupera && (agora - tUltimoCentroMs) < LUNGE_JANELA_MS;
#endif
                           }   // busca em linha reta: mantém o rumo de agora
  if (novo == ST_READY) {                              // reinicia a calibração
    calibrado = false; giroOK = mpuOK;
    somaE = somaD = nAmostras = nRaw = 0; somaRaw = 0;
    minE = minD = 4095; maxE = maxD = 0;
  }
}

static void atualizarYaw(float dt) {
  rawNovo = false;
  if (giroOK && mpuOK && xSemaphoreTake(mutexI2C, 0) == pdTRUE) {
    int16_t raw;
    bool ok = mpuLerGiroZ(raw);
    xSemaphoreGive(mutexI2C);
    if (ok) {
      ultimoRaw = raw; rawNovo = true; falhasGiro = 0;
      float dps = ((float)raw - gyroBias) / GYRO_LSB_POR_DPS * gyroSinalRt;
      taxaZ = (fabsf(dps) < 0.15f) ? 0.0f : dps;
    } else if (++falhasGiro >= GYRO_FALHAS_MAX) {
      giroOK = false; taxaZ = 0;
    }
  }
  if (giroOK && mpuOK && calibrado) yaw += taxaZ * dt;   // sem bias calibrado, não integra (evita deriva)
  yawDebug = yaw;
}

// Comandos do IR (botões 1, 2, 3)
static void tratarEvento(uint8_t ev) {
  EstadoRobo e = estadoAtual;
  if (ev == EV_STOP) {
    goPendente = false;
    moverMotores(0, 0);
    mudarEstado(ST_STOP);
  } else if (ev == EV_READY) {
    goPendente = false;
    if (e == ST_PARADO || e == ST_STOP || e == ST_FALHA) mudarEstado(ST_READY);
  } else if (ev == EV_GO) {
    if (e == ST_READY && calibrado) mudarEstado(ST_START);   // só larga depois de calibrar
    else if (e == ST_READY) goPendente = true;               // calibrando: guarda o pedido (antes era ignorado)
    else if (e == ST_PARADO || e == ST_STOP) { goPendente = true; mudarEstado(ST_READY); }   // sem READY: calibra e larga
  }
}

void taskControle(void *) {
  TickType_t tick = xTaskGetTickCount();
  uint32_t tAntUs = micros();
  bool bluepadAnt = modoBluepad;

  for (;;) {
    uint32_t agoraUs = micros();
    float dt = (agoraUs - tAntUs) * 1e-6f;
    tAntUs = agoraUs;
    if (dt <= 0.0f || dt > 0.05f) dt = 0.001f;
    const uint32_t agora = millis();

    // ---- Troca de modo: o Core 1 solta os motores para o loop() (Bluepad) ----
    const bool bp = modoBluepad;
    if (bp != bluepadAnt) {
      bluepadAnt = bp;
      moverMotores(0, 0);
      mudarEstado(ST_PARADO);
    }
    if (bp) {                                          // modo Bluepad: Core 1 não toca nos motores
      evtSistema = EV_NENHUM;
      vTaskDelayUntil(&tick, pdMS_TO_TICKS(5));
      continue;
    }

    // ---- 1. Sensores rápidos ----
    atualizarYaw(dt);
    const int qreE = analogRead(PIN_QRE_ESQ);
    const int qreD = analogRead(PIN_QRE_DIR);
    qreDebugEsq = qreE; qreDebugDir = qreD;

    uint8_t ev = evtSistema;
    if (ev != EV_NENHUM) { evtSistema = EV_NENHUM; tratarEvento(ev); }

    const bool tofFresco = (int32_t)(agora - tofUltimaMs) < (int32_t)TOF_TIMEOUT_MS;   // com sinal: o Core 0 pode gravar 1 ms depois de 'agora'
    const int rE = tofFresco ? (int)distEsq : DIST_INVALIDA;   // leituras brutas
    const int rC = tofFresco ? (int)distCen : DIST_INVALIDA;
    const int rD = tofFresco ? (int)distDir : DIST_INVALIDA;
    const bool fantE = USAR_MASCARA_FANTASMA && abs(rE - FANTASMA_ESQ_MM) <= FANTASMA_TOL_MM;
    const bool fantC = USAR_MASCARA_FANTASMA && abs(rC - FANTASMA_CEN_MM) <= FANTASMA_TOL_MM;
    const bool fantD = USAR_MASCARA_FANTASMA && abs(rD - FANTASMA_DIR_MM) <= FANTASMA_TOL_MM;
    const int dE = fantE ? DIST_INVALIDA : corrigirDist(rE, OFFSET_ESQ_MM);   // sem fantasma, com offset
    const int dC = fantC ? DIST_INVALIDA : corrigirDist(rC, OFFSET_CEN_MM);
    const int dD = fantD ? DIST_INVALIDA : corrigirDist(rD, OFFSET_DIR_MM);
    bool alvo;
    const float erroVisao = calcularErroVisao(dE, dC, dD, alvo);
    if (alvo) tUltimoAlvoMs = agora;
    if (distValida(dC)) tUltimoCentroMs = agora;

    // ---- 2. OVERRIDE DE BORDA (prioridade absoluta em combate) ----
    const bool bordaE = calibrado && qreE < limiarEsq;
    const bool bordaD = calibrado && qreD < limiarDir;
    contBorda = (bordaE || bordaD) ? (contBorda < 255 ? contBorda + 1 : 255) : 0;
    const EstadoRobo est = estadoAtual;
    const bool emCombate = (est == ST_SEARCH || est == ST_TRACKING || est == ST_ATTACK || est == ST_EDGE);
    if (emCombate && contBorda >= QRE_CONFIRMACOES) {
      if (bordaE && !bordaD)      ladoFuga = +1;
      else if (bordaD && !bordaE) ladoFuga = -1;
      else                        ladoFuga = ultimoLado;
      faseBorda = FB_RECUO;
      fugaAmbos = bordaE && bordaD;
      tRecuoMs = agora;
      if (est != ST_EDGE) mudarEstado(ST_EDGE);
    }

    // ---- 3. MÁQUINA DE ESTADOS ----
    switch (estadoAtual) {

      case ST_PARADO:
      case ST_STOP:
      case ST_FALHA:
        moverMotores(0, 0);
        break;

      case ST_READY: {                                 // robô parado sobre o dohyo: calibra
        moverMotores(0, 0);
        if (calibrado) break;
        if (agora - tEstadoMs < CALIB_MS) {
          somaE += qreE; somaD += qreD; nAmostras++;
          minE = min<int32_t>(minE, qreE); maxE = max<int32_t>(maxE, qreE);
          minD = min<int32_t>(minD, qreD); maxD = max<int32_t>(maxD, qreD);
          if (rawNovo) { somaRaw += ultimoRaw; nRaw++; }
        } else {
          float mE = (float)somaE / max<int32_t>(nAmostras, 1);
          float mD = (float)somaD / max<int32_t>(nAmostras, 1);
          // margem = 3x o ruído, mas no máx. metade da média: um pico isolado do ADC (ou mexer no robô) não derruba a calibração
          // margem mínima proporcional à média (preto com leitura baixa não gera limiar negativo)
          int margE = max<int32_t>(min<int32_t>(QRE_MARGEM_MIN, (int32_t)(mE * 0.4f)), min<int32_t>(3 * (maxE - minE), (int32_t)(mE * 0.5f)));
          int margD = max<int32_t>(min<int32_t>(QRE_MARGEM_MIN, (int32_t)(mD * 0.4f)), min<int32_t>(3 * (maxD - minD), (int32_t)(mD * 0.5f)));
          limiarEsq = (int)mE - margE;
          limiarDir = (int)mD - margD;
          if (nAmostras < 100 || mE < QRE_MEDIA_MIN || mD < QRE_MEDIA_MIN) {   // só falha se o QRE lê ~0 (solto/desligado)
            goPendente = false;
            Serial.printf("FALHA calib: n=%d | E media%.0f min%d max%d lim%d | D media%.0f min%d max%d lim%d\n",
                          (int)nAmostras, mE, (int)minE, (int)maxE, limiarEsq, mD, (int)minD, (int)maxD, limiarDir);
            mudarEstado(ST_FALHA);                     // sensor solto/sobre branco: não larga
            break;
          }
          if (nRaw >= 100) {
            gyroBias = (float)(somaRaw / nRaw);
            if (fabsf(gyroBias) / GYRO_LSB_POR_DPS > 20.0f) giroOK = false;
          } else giroOK = false;
          yaw = 0; calibrado = true;
          if (goPendente) { goPendente = false; mudarEstado(ST_START); }
        }
        break;
      }

      case ST_START:                                   // regra dos 5 s: parado
        moverMotores(0, 0);
        if (agora - tEstadoMs >= TEMPO_START_MS) mudarEstado(ST_SEARCH);
        break;

      case ST_SEARCH:
#if BUSCA_RECUPERA
        if (buscaRecupera) {                            // acabou de perder o alvo: gira para o último lado
          const bool volta = giroOK && fabsf(yaw - yawRecupera) >= RECUPERA_GRAUS;
          if (alvo) { buscaRecupera = false; mudarEstado(ST_TRACKING); break; }
          if (lungeRecupera && (agora - tRecupera) < LUNGE_MS) {   // alvo fugindo à frente: acelera reto no mesmo rumo
            const float c = giroOK ? pidInercial.calcular(setpointYaw - yaw, dt) : 0.0f;
            aplicarDiferencial(VEL_ATAQUE, c);
            break;
          }
          if (volta || (agora - tRecupera) > RECUPERA_MAX_MS + (lungeRecupera ? LUNGE_MS : 0)) {
            buscaRecupera = false; pidInercial.reset(); setpointYaw = yaw;   // segue reto com o rumo atual
          } else {
            moverMotores(ultimoLado * VEL_RECUPERA, -ultimoLado * VEL_RECUPERA);
            break;
          }
        }
#endif
#if BUSCA_EM_LINHA
        {                                               // reto, segurando o rumo pelo giroscópio
          const float corr = giroOK ? pidInercial.calcular(setpointYaw - yaw, dt) : 0.0f;
          aplicarDiferencial(VEL_BUSCA_FRENTE, corr);
        }
#else
        moverMotores(ultimoLado * VEL_BUSCA, -ultimoLado * VEL_BUSCA);
#endif
        if (alvo) mudarEstado(ST_TRACKING);
        break;

      case ST_TRACKING: {
#if MODO_GUIA_MPU
        if (giroOK) {                                   // ToF decide o lado; o giroscópio decide o ângulo
          const bool vE = distValida(dE), vC = distValida(dC), vD = distValida(dD);
          if (vC && dC < DIST_ATAQUE_ENTRA_MM && fabsf(erroVisao) < ERRO_MAX_ATAQUE) {
            setpointYaw = yaw; guiaGirando = false;
            mudarEstado(ST_ATTACK);
            break;
          }
          if (guiaGirando) {                            // girando até o yaw-alvo
            conferirSinalGiro(yawInicioGuia, (setpointYaw >= yawInicioGuia) ? 1 : -1, agora - tGuiaMs);
            const float eY = setpointYaw - yaw;
            if (fabsf(eY) <= TOL_GUIA_GRAUS || (agora - tGuiaMs) >= TEMPO_GUIA_MAX_MS) {
              guiaGirando = false;
              for (int i = 0; i < 3; i++) seqFim[i] = seqSens[i];   // só vale leitura concluída depois daqui
              esperaFresco = true; tFimGuiaMs = agora;
            } else {
              const float c = guiaGiro(eY, dt);
              moverMotores((int)c, -(int)c);
            }
            tUltimoAlvoMs = agora;                      // girando não conta como "perdeu o alvo"
            break;
          }
          if (esperaFresco) {                           // dado ainda é do giro: segue reto em vez de parar
            const bool fresco = seqSens[0] > seqFim[0] && seqSens[1] > seqFim[1] && seqSens[2] > seqFim[2];
            if (!fresco && (agora - tFimGuiaMs) < 200) {
              setpointYaw = yaw;
              aplicarDiferencial(VEL_TRACKING, 0);
              tUltimoAlvoMs = agora;
              break;
            }
            esperaFresco = false;
          }
          if (!alvo && (agora - tUltimoAlvoMs) > TEMPO_PERDA_MS) { mudarEstado(ST_SEARCH); break; }
          if (vC) {                                     // centro vê: segue reto
            setpointYaw = yaw;
            aplicarDiferencial(VEL_TRACKING, 0);
          } else if (vE || vD) {                        // só lateral (visto entre 32,5° e 57,5°): gira 45°
            const int8_t lado = (vD && (!vE || dD < dE)) ? 1 : -1;
            ultimoLado = lado;
            yawInicioGuia = yaw;
            setpointYaw = yaw + lado * ANGULO_LATERAL;
            guiaGirando = true; tGuiaMs = agora; pidGiro.reset();
          } else {
            aplicarDiferencial(VEL_TRACKING, 0);        // perda curta: segue reto
          }
          break;
        }
#endif
        if (!alvo && (agora - tUltimoAlvoMs) > TEMPO_PERDA_MS) { mudarEstado(ST_SEARCH); break; }
        if (alvo && erroVisao != 0.0f) ultimoLado = (erroVisao > 0) ? 1 : -1;
        if (tofSeq != seqVisao) {
          seqVisao = tofSeq;
          float dtV = (agora - tPidVisaoMs) * 1e-3f;
          tPidVisaoMs = agora;
          saidaVisao = alvo ? pidVisao.calcular(erroVisao, max(dtV, 0.005f)) : saidaVisao;
        }
        if (distValida(dC) && dC < DIST_ATAQUE_ENTRA_MM && fabsf(erroVisao) < ERRO_MAX_ATAQUE) {
          setpointYaw = yaw;
          mudarEstado(ST_ATTACK);
          break;
        }
        aplicarDiferencial(VEL_TRACKING, saidaVisao);
        break;
      }

      case ST_ATTACK: {
        bool contatoProvavel = fantC && (agora - tUltimoCentroMs) < TEMPO_CONTATO_MS;
        bool centroOk = (distValida(dC) && dC < DIST_ATAQUE_SAI_MM) || contatoProvavel;
        float erroYaw = setpointYaw - yaw;
        if ((!centroOk && (agora - tUltimoCentroMs) > TEMPO_PERDA_ATAQUE_MS) ||
            fabsf(erroYaw) > ANGULO_MAX_ATAQUE) {
          mudarEstado(ST_TRACKING);
          break;
        }
        float corr = giroOK ? pidInercial.calcular(erroYaw, dt) : 0.0f;
        aplicarDiferencial(VEL_ATAQUE, corr);
        break;
      }

      case ST_EDGE: {
        if (faseBorda == FB_RECUO) {
          moverMotores(-VEL_RECUO, -VEL_RECUO);
          if (agora - tRecuoMs >= TEMPO_RECUO_MS) {
            faseBorda = FB_GIRO; yawInicioGiro = yaw; tGiroMs = agora;
            setpointYaw = yaw + ladoFuga * (fugaAmbos ? ANGULO_FUGA_DOIS : ANGULO_FUGA_UM); pidGiro.reset();
          }
        } else if (MODO_GUIA_MPU && giroOK) {            // gira até o yaw-alvo (90°) e para
          conferirSinalGiro(yawInicioGiro, ladoFuga, agora - tGiroMs);
          const float eY = setpointYaw - yaw;
          if (fabsf(eY) <= TOL_GUIA_GRAUS || (agora - tGiroMs) >= TEMPO_GIRO_GUIA_MAX_MS) {
            moverMotores(0, 0); mudarEstado(ST_SEARCH);
          } else {
            const float c = guiaGiro(eY, dt);
            moverMotores((int)c, -(int)c);
          }
        } else {
          moverMotores(ladoFuga * VEL_GIRO_FUGA, -ladoFuga * VEL_GIRO_FUGA);   // sem giroscópio: giro por tempo
          const uint32_t durMs = (uint32_t)(TEMPO_GIRO_90_MS * (fugaAmbos ? ANGULO_FUGA_DOIS : ANGULO_FUGA_UM) / 90.0f);
          if ((agora - tGiroMs) >= durMs) { moverMotores(0, 0); mudarEstado(ST_SEARCH); }
        }
        break;
      }
    }

    vTaskDelayUntil(&tick, pdMS_TO_TICKS(1));
  }
}