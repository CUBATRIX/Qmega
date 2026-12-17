/*
 * ALINHAMENTO SIMPLES COM CONTROLE IR — ESP32
 *
 * O robô gira NO LUGAR e aponta o sensor do meio para o objeto. Sem PC, sem giroscópio, sem QRE.
 * Só PD de visão: erro dos 3 ToF -> giro das rodas.
 *
 * Controle IR (mesmos botões do código do Nano):
 *   Botão 1 = READY  (LED pisca devagar; motores parados)
 *   Botão 2 = GO     (LED pisca rápido por 2 s: tire a mão; depois alinha ao objeto)
 *   Botão 3 = STOP   (para tudo, LED apagado)
 * LED durante o alinhamento: pisca = ainda alinhando | aceso fixo = alinhado (lock).
 *
 * SEM proteção de borda: teste no centro do dohyo ou numa mesa grande e plana.
 * Bibliotecas: Adafruit VL53L0X, IRremote >= 4.x
 */
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#define DECODE_NEC
#include <IRremote.hpp>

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

// ---------------- Pinagem ----------------
constexpr uint8_t PIN_SDA = 21, PIN_SCL = 22;
constexpr uint8_t PIN_XSHUT_ESQ = 23, PIN_XSHUT_CEN = 19, PIN_XSHUT_DIR = 18;
constexpr uint8_t ADDR_ESQ = 0x30, ADDR_CEN = 0x29, ADDR_DIR = 0x31;
constexpr uint8_t PIN_MOTOR[4] = {26, 25, 33, 32};   // IN1, IN2 (motor esquerdo) | IN3, IN4 (motor direito)
constexpr uint8_t PIN_IR = 36, PIN_LED = 27;
#define INVERTE_MOTOR_ESQ false                      // troque se a roda girar ao contrário
#define INVERTE_MOTOR_DIR false

// ---------------- Ajustes ----------------
// 1 = só aceita ToF com RangeStatus 0 (descarta alvo fantasma de sinal fraco). Se não compilar, ponha 0.
#define DEBUG_SERIAL true

constexpr int      DIST_MAX_MM = 600;        // acima disso = sem alvo
constexpr uint32_t TOF_TIMEOUT_MS = 150;     // dado mais velho que isso = descartado
constexpr uint32_t TEMPO_SEGURA_MS = 200;    // perdeu o alvo: segue a última ação (cruza o buraco entre os cones)
constexpr uint32_t ATRASO_GO_MS = 2000;      // aviso entre o GO e o robô começar a girar
constexpr float    ERRO_ALINHADO = 0.08f;    // |erro| abaixo disso = alinhado
constexpr uint32_t TEMPO_LOCK_MS = 300;      // alinhado por este tempo = lock (LED fixo)
constexpr float    PWM_MAX_GIRO = 150;       // limite de saída (segurança)
constexpr float    PWM_MIN_GIRO = 110;       // mínimo que gira o robô (medido no teste de motores)

// PD de visão: erro em [-1, 1] -> PWM de giro. Ajuste o KP primeiro, depois o KD.
constexpr float KP = 110.0f, KD = 1.5f;

// ---------------- Estado ----------------
enum Estado : uint8_t { ST_PARADO, ST_READY, ST_CONTAGEM, ST_ALINHANDO };
Estado estado = ST_PARADO;
uint32_t tEstado = 0;

Adafruit_VL53L0X sEsq, sCen, sDir;
bool okE = false, okC = false, okD = false;
int dE = 8190, dC = 8190, dD = 8190;
uint32_t tToF = 0, tAmostraAnt = 0, tUltimoAlvo = 0, tAlinIni = 0;
float saida = 0, erroAnt = 0, dFilt = 0;
bool primeiroPID = true;

// ---------------- Motores (LEDC 20 kHz, decaimento lento) ----------------
constexpr uint32_t PWM_BITS = 10, PWM_DUTY_MAX = (1u << PWM_BITS) - 1;
void pwmIniciar() {
  for (uint8_t i = 0; i < 4; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_MOTOR[i], 20000, PWM_BITS);
#else
    ledcSetup(i, 20000, PWM_BITS); ledcAttachPin(PIN_MOTOR[i], i);
#endif
  }
}
void pwmEsc(uint8_t i, uint32_t d) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_MOTOR[i], d);
#else
  ledcWrite(i, d);
#endif
}
void canal(uint8_t a, uint8_t b, int v) {
  v = constrain(v, -255, 255);
  uint32_t m = ((uint32_t)abs(v) * PWM_DUTY_MAX) / 255;
  if (v >= 0) { pwmEsc(a, PWM_DUTY_MAX); pwmEsc(b, PWM_DUTY_MAX - m); }
  else        { pwmEsc(a, PWM_DUTY_MAX - m); pwmEsc(b, PWM_DUTY_MAX); }
}
void moverMotores(int e, int d) {              // esquerdo = OUT1/2 (frente = IN1) | direito = OUT3/4 (frente = IN4)
  if (INVERTE_MOTOR_ESQ) e = -e;
  if (INVERTE_MOTOR_DIR) d = -d;
  canal(0, 1, e); canal(3, 2, d);
}
// Giro no lugar: s > 0 (alvo à direita) -> esquerda frente, direita ré
void girar(float s) {
  if (fabsf(s) < 3) s = 0;
  else if (fabsf(s) < PWM_MIN_GIRO) s = (s > 0) ? PWM_MIN_GIRO : -PWM_MIN_GIRO;
  moverMotores((int)s, -(int)s);
}

// ---------------- ToF ----------------
bool iniciarToF(Adafruit_VL53L0X &s, uint8_t addr, uint8_t pinX) {
  digitalWrite(pinX, HIGH); delay(15);
  bool ok = s.begin(addr, false, &Wire, Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED);
#if TOF_CONTINUO
  ok = ok && s.startRangeContinuous(TOF_PERIODO_MS);
#endif
  if (!ok) digitalWrite(pinX, LOW);
  return ok;
}
// ToF: 1 = modo contínuo + sinal lido do registrador (3 sensores em paralelo, ~50 Hz); 0 = disparo único (~12 Hz).
#define TOF_CONTINUO 1
constexpr uint16_t TOF_PERIODO_MS = 20;
// Resultado do ToF: 12 bytes a partir de 0x14. Sinal de retorno (9.7 em [6..7]) em Mcps.
bool lerRegsToF(uint8_t addr, float &sig) {
  Wire.beginTransmission(addr); Wire.write(0x14);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)12) != 12) return false;
  uint8_t b[12];
  for (uint8_t i = 0; i < 12; i++) b[i] = Wire.read();
  sig = (float)(((uint16_t)b[6] << 8) | b[7]) / 128.0f;
  return true;
}
// Disparo contínuo: só lê quando há resultado novo (não bloqueia). O sinal fraco do piso vira "sem alvo".
bool lerUm(Adafruit_VL53L0X &s, bool ok, int &d, const FiltroToF &f, uint8_t addr) {
  if (!ok) return false;
  uint16_t mm = 0; float sig = 0; uint8_t st = 0;
#if TOF_CONTINUO
  if (!s.isRangeComplete()) return false;
  const bool lido = lerRegsToF(addr, sig);
  mm = s.readRangeResult();                       // limpa a interrupção
  if (!lido) return false;
#else
  VL53L0X_RangingMeasurementData_t m;
  s.rangingTest(&m, false);
  mm = m.RangeMilliMeter; sig = m.SignalRateRtnMegaCps / 65536.0f; st = m.RangeStatus;
#endif
  d = f.passa(st, mm, sig) ? (int)mm : 8190;
  return true;
}
// true = chegou amostra nova de algum sensor
bool lerToFs(uint32_t agora) {
  bool novo = false;
  novo |= lerUm(sEsq, okE, dE, FILTRO_ESQ, ADDR_ESQ);
  novo |= lerUm(sCen, okC, dC, FILTRO_CEN, ADDR_CEN);
  novo |= lerUm(sDir, okD, dD, FILTRO_DIR, ADDR_DIR);
  if (novo) tToF = agora;
  return novo;
}
// Centroide ponderado pela proximidade: ESQ=-1, CEN=0, DIR=+1
float erroVisao(bool &alvo) {
  auto w = [](int d) { return d < DIST_MAX_MM ? (float)(DIST_MAX_MM - d) : 0.0f; };
  float wE = w(dE), wC = w(dC), wD = w(dD), s = wE + wC + wD;
  alvo = s > 0;
  return alvo ? (wD - wE) / s : 0.0f;
}

// ---------------- PD de visão ----------------
void pidReset() { erroAnt = 0; dFilt = 0; primeiroPID = true; saida = 0; }
float pidVisao(float erro, float dt) {
  float d = primeiroPID ? 0.0f : (erro - erroAnt) / dt;      // sem "chute" inicial
  primeiroPID = false; erroAnt = erro;
  dFilt += 0.3f * (d - dFilt);                               // derivada filtrada
  float s = KP * erro + KD * dFilt;
  if (fabsf(erro) < 0.05f) s *= 0.67f;                       // zona morta: reduz trepidação
  return constrain(s, -PWM_MAX_GIRO, PWM_MAX_GIRO);
}

// ---------------- Estados, IR e LED ----------------
void mudar(Estado novo, uint32_t agora) {
  estado = novo; tEstado = agora;
  pidReset(); moverMotores(0, 0);
}

void lerIR(uint32_t agora) {
  if (!IrReceiver.decode()) return;
  if (IrReceiver.decodedIRData.protocol != UNKNOWN &&
      !(IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT)) {
    uint8_t cmd = IrReceiver.decodedIRData.command;
    if (cmd == 0x0 || cmd == 0x45 || cmd == 0x16)        mudar(ST_READY, agora);
    else if (cmd == 0x1 || cmd == 0x46 || cmd == 0x19) { if (okC && estado != ST_ALINHANDO) mudar(ST_CONTAGEM, agora); }
    else if (cmd == 0x2 || cmd == 0x47 || cmd == 0xD)    mudar(ST_PARADO, agora);
#if DEBUG_SERIAL
    Serial.printf("IR cmd=0x%02X\n", cmd);
#endif
  }
  IrReceiver.resume();
}

void atualizarLED(uint32_t agora, bool lock) {
  static uint32_t t = 0; static bool nivel = false;
  uint32_t periodo = 0;
  switch (estado) {
    case ST_PARADO:    digitalWrite(PIN_LED, LOW); return;
    case ST_READY:     periodo = 500; break;
    case ST_CONTAGEM:  periodo = 100; break;
    case ST_ALINHANDO: if (lock) { digitalWrite(PIN_LED, HIGH); return; } periodo = 150; break;
  }
  if (agora - t >= periodo) { t = agora; nivel = !nivel; digitalWrite(PIN_LED, nivel); }
}

// ---------------- Setup / loop ----------------
void setup() {
  Serial.begin(115200);
  pwmIniciar(); moverMotores(0, 0);
  pinMode(PIN_LED, OUTPUT); digitalWrite(PIN_LED, LOW);
  Wire.begin(PIN_SDA, PIN_SCL); Wire.setClock(400000); Wire.setTimeOut(10);
  pinMode(PIN_XSHUT_ESQ, OUTPUT); pinMode(PIN_XSHUT_CEN, OUTPUT); pinMode(PIN_XSHUT_DIR, OUTPUT);
  digitalWrite(PIN_XSHUT_ESQ, LOW); digitalWrite(PIN_XSHUT_CEN, LOW); digitalWrite(PIN_XSHUT_DIR, LOW);
  delay(20);
  okE = iniciarToF(sEsq, ADDR_ESQ, PIN_XSHUT_ESQ);
  okD = iniciarToF(sDir, ADDR_DIR, PIN_XSHUT_DIR);
  okC = iniciarToF(sCen, ADDR_CEN, PIN_XSHUT_CEN);
  Serial.printf("ToF E:%d C:%d D:%d\n", okE, okC, okD);
  if (!okC) Serial.println("ERRO: ToF do centro nao iniciou; o botao GO fica desativado");
  IrReceiver.begin(PIN_IR, DISABLE_LED_FEEDBACK);
  Serial.println("Controle: 1=READY 2=GO 3=STOP");
}

void loop() {
  const uint32_t agora = millis();
  lerIR(agora);
  const bool novaAmostra = lerToFs(agora);
  float dtAmostra = 0.02f;
  if (novaAmostra) { dtAmostra = max((agora - tAmostraAnt) * 1e-3f, 0.005f); tAmostraAnt = agora; }

  bool alvo; const float erro = erroVisao(alvo);
  alvo = alvo && (agora - tToF) < TOF_TIMEOUT_MS;
  if (alvo) tUltimoAlvo = agora;
  const bool perto = alvo && dC < DIST_MAX_MM && fabsf(erro) < ERRO_ALINHADO;
  if (!perto) tAlinIni = 0; else if (!tAlinIni) tAlinIni = agora;
  const bool lock = perto && (agora - tAlinIni) >= TEMPO_LOCK_MS;

  switch (estado) {
    case ST_PARADO:
    case ST_READY:
      moverMotores(0, 0);
      break;
    case ST_CONTAGEM:                                    // aviso: tire a mão antes de girar
      moverMotores(0, 0);
      if (agora - tEstado >= ATRASO_GO_MS) mudar(ST_ALINHANDO, agora);
      break;
    case ST_ALINHANDO:
      if (alvo) {
        if (novaAmostra) saida = pidVisao(erro, dtAmostra);
      } else if (agora - tUltimoAlvo >= TEMPO_SEGURA_MS) {   // perdeu de vez: para
        pidReset();
      }                                                      // perda curta: mantém a última saída
      girar(saida);
      break;
  }
  atualizarLED(agora, lock);

#if DEBUG_SERIAL
  static uint32_t tSerial = 0;
  if (agora - tSerial >= 200) {
    tSerial = agora;
    Serial.printf("est%d E%d C%d D%d erro%.2f saida%.0f %s\n", (int)estado, dE, dC, dD, erro, saida, lock ? "LOCK" : "");
  }
#endif
}
