/*
 * TESTE DE ALINHAMENTO AO OPONENTE (PID + GIROSCÓPIO) — registra CSV para gráfico
 *
 * O robô gira NO LUGAR até o sensor do centro ficar alinhado com o objeto.
 * Dois modos (tecla 'm'):
 *   V = PID de visão direto: erro dos ToF -> PWM de giro.
 *   C = cascata: erro dos ToF define um yaw alvo (yaw + erro*K_ANG_GRAUS) e o
 *       PID inercial (giroscópio) leva o robô até ele. É a combinação do dossiê.
 *
 * Serial 115200 (envie com "Nova linha"):
 *   s = liga/desliga os motores (começa DESLIGADO: dá para testar só os sensores)
 *   m = alterna modo V/C      z = zera yaw e PIDs      x = para os motores
 *   a = TESTE AUTOMATICO: com o objeto parado, o robo se desvia sozinho (degrau de
 *       AUTO_KICK_GRAUS), solta o PID e mede o realinhamento; repete nos dois lados.
 * Linhas que começam com '#' são mensagens; as demais são CSV para o script Python.
 *
 * Segurança: robô sobre superfície plana, com espaço para girar. PWM limitado.
 */
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>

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

// ---------------- Saída dos dados: USB e Bluetooth ao mesmo tempo ----------------
// Tudo que o sketch imprime (CSV e mensagens) vai para a USB e, se houver um PC pareado, também
// por Bluetooth; os comandos (s, m, z, x, a) são aceitos pelos dois. Assim o robô roda na bateria, sem cabo.
// No Windows: pareie "SumoTeste" e use a porta COM de SAÍDA no script. Se não compilar, ponha 0.
#define USAR_BLUETOOTH 1
#if USAR_BLUETOOTH && __has_include(<BluetoothSerial.h>)
  #include <BluetoothSerial.h>
  BluetoothSerial SerialBT;
  #define BT_ATIVO 1
#else
  #define BT_ATIVO 0
#endif

struct Saida : public Print {
  size_t write(uint8_t c) override {
    Serial.write(c);
#if BT_ATIVO
    if (SerialBT.hasClient()) SerialBT.write(c);      // sem cliente: não escreve (evita bloquear o loop)
#endif
    return 1;
  }
  size_t write(const uint8_t *b, size_t n) override {
    Serial.write(b, n);
#if BT_ATIVO
    if (SerialBT.hasClient()) SerialBT.write(b, n);
#endif
    return n;
  }
  int available() {
    int n = Serial.available();
#if BT_ATIVO
    n += SerialBT.available();
#endif
    return n;
  }
  int read() {
    if (Serial.available()) return Serial.read();
#if BT_ATIVO
    if (SerialBT.available()) return SerialBT.read();
#endif
    return -1;
  }
} Dados;

// ---------------- Pinagem ----------------
constexpr uint8_t PIN_SDA = 21, PIN_SCL = 22;
constexpr uint8_t PIN_XSHUT_ESQ = 23, PIN_XSHUT_CEN = 19, PIN_XSHUT_DIR = 18;
constexpr uint8_t ADDR_ESQ = 0x30, ADDR_CEN = 0x29, ADDR_DIR = 0x31, ADDR_MPU = 0x68;
constexpr uint8_t PIN_MOTOR[4] = {26, 25, 33, 32};   // IN1, IN2, IN3, IN4
#define INVERTE_MOTOR_ESQ false
#define INVERTE_MOTOR_DIR false

// ---------------- Ajustes ----------------
// 1 = só aceita ToF com RangeStatus 0 (descarta alvo fantasma de sinal fraco). Se não compilar, ponha 0.
constexpr int   DIST_MAX_MM = 600;          // acima disso = sem alvo
constexpr uint32_t TOF_TIMEOUT_MS = 150;
constexpr float K_ANG_GRAUS = 45.0f;        // yaw alvo por unidade de erro (modo C) = ângulo real dos laterais (45°)
constexpr uint32_t TEMPO_SEGURA_MS = 200;   // ao perder o alvo, mantém a última ação (cruza o buraco entre os cones)
constexpr float ERRO_ALINHADO = 0.08f;      // |erro| abaixo disso = alinhado
constexpr uint32_t TEMPO_LOCK_MS = 300;     // alinhado por este tempo = "lock"
constexpr float PWM_MAX_GIRO = 150;         // limite de saída (segurança)
constexpr float PWM_MIN_GIRO = 110;         // mínimo que gira o robô (medido no teste de motores)
constexpr float GYRO_LSB_POR_DPS = 32.8f;   // ±1000 °/s
constexpr float GYRO_SINAL = 1.0f;          // yaw + = horário. Se sair invertido, ponha -1.0
constexpr uint32_t PERIODO_LOG_MS = 20;     // 50 Hz (mesma taxa do ToF)

// ---- Teste automático (comando 'a') ----
constexpr float    AUTO_KICK_GRAUS = 40.0f;   // desvio imposto: o alvo deve cair no cone de um lateral (32,5° a 57,5°)
constexpr float    AUTO_KICK_PWM = 120;       // giro em malha aberta do degrau
constexpr uint8_t  AUTO_PASSOS = 8;           // nº de degraus (alterna esquerda/direita)
constexpr uint32_t AUTO_KICK_MAX_MS = 1000, AUTO_FREIO_MS = 250;
constexpr uint32_t AUTO_ESTAVEL_MS = 800;     // alinhado e quieto antes do próximo degrau
constexpr uint32_t AUTO_ALINHAR_MAX_MS = 8000, AUTO_RESPOSTA_MAX_MS = 3000;

// ---------------- PID ----------------
struct PID {
  float kp, ki, kd, limI, limOut, zona, aten, alfaD;
  float iTerm = 0, erroAnt = 0, dFilt = 0; bool primeiro = true;
  PID(float kp_, float ki_, float kd_, float limI_, float limOut_, float zona_, float aten_, float alfa_)
      : kp(kp_), ki(ki_), kd(kd_), limI(limI_), limOut(limOut_), zona(zona_), aten(aten_), alfaD(alfa_) {}
  void reset() { iTerm = 0; erroAnt = 0; dFilt = 0; primeiro = true; }
  float calcular(float erro, float dt) {
    if (dt < 1e-4f) dt = 1e-4f;
    iTerm = constrain(iTerm + ki * erro * dt, -limI, limI);          // anti-windup
    float dB = primeiro ? 0.0f : (erro - erroAnt) / dt;
    primeiro = false; erroAnt = erro;
    dFilt += alfaD * (dB - dFilt);
    float s = kp * erro + iTerm + kd * dFilt;
    if (fabsf(erro) < zona) s *= aten;                               // anti-trepidação
    return constrain(s, -limOut, limOut);
  }
};
//          Kp     Ki    Kd    limI  limOut zona  aten  alfaD
PID pidVisao(110.0f, 0.0f, 1.5f, 40.0f, 150.0f, 0.05f, 0.67f, 0.3f);   // erro em [-1, 1]
PID pidGiro (  6.0f, 0.5f, 0.15f, 50.0f, 150.0f, 1.5f,  0.67f, 0.2f);  // erro em graus

// ---------------- Estado ----------------
Adafruit_VL53L0X sEsq, sCen, sDir;
bool okE = false, okC = false, okD = false;
int dE = 8190, dC = 8190, dD = 8190;
uint32_t tToF = 0, seqToF = 0, seqUsada = 0, tAmostraAnt = 0;
float yaw = 0, bias = 0, setpoint = 0, erroYaw = 0, saidaVisao = 0;
bool rodando = false, modoCascata = false, mpuOK = false;
uint32_t tLoopUs = 0, tLog = 0, tToFPoll = 0, tAlinhadoIni = 0, tUltimoAlvo = 0, tStatus = 0;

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

// ---------------- MPU6050 ----------------
bool mpuEsc(uint8_t r, uint8_t v) {
  Wire.beginTransmission(ADDR_MPU); Wire.write(r); Wire.write(v);
  return Wire.endTransmission() == 0;
}
bool mpuGiroZ(int16_t &raw) {
  Wire.beginTransmission(ADDR_MPU); Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)ADDR_MPU, (uint8_t)2) != 2) return false;
  uint8_t h = Wire.read(), l = Wire.read();
  raw = (int16_t)((h << 8) | l);
  return true;
}
void calibrarBias() {
  Dados.println("# Calibrando bias do giroscopio: mantenha o robo PARADO (1 s)...");
  double soma = 0; int n = 0; int16_t r;
  for (int i = 0; i < 200; i++) { if (mpuGiroZ(r)) { soma += r; n++; } delay(5); }
  bias = n ? soma / n : 0;
  yaw = 0;
  Dados.printf("# Bias Z = %.1f LSB (%d amostras)\n", bias, n);
}
void atualizarYaw(float dt) {
  int16_t r;
  if (!mpuOK || !mpuGiroZ(r)) return;
  float dps = ((float)r - bias) / GYRO_LSB_POR_DPS * GYRO_SINAL;
  if (fabsf(dps) < 0.15f) dps = 0;
  yaw += dps * dt;
}

// ---------------- ToF ----------------
bool iniciarToF(Adafruit_VL53L0X &s, uint8_t addr, uint8_t pinX) {
  digitalWrite(pinX, HIGH); delay(15);
  bool ok = s.begin(addr, false, &Wire, Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED);
  if (!ok) digitalWrite(pinX, LOW);
  return ok;
}
// Disparo único (~25 ms). Só vale st0: o piso volta com st2 e vira "sem alvo".
bool lerUm(Adafruit_VL53L0X &s, bool ok, int &d, const FiltroToF &f) {
  if (!ok) return false;
  VL53L0X_RangingMeasurementData_t m;
  s.rangingTest(&m, false);
  const bool valido = f.passa(m.RangeStatus, m.RangeMilliMeter, m.SignalRateRtnMegaCps / 65536.0f);
  d = valido ? (int)m.RangeMilliMeter : 8190;
  return true;
}
void lerToFs() {
  static uint8_t k = 0;                           // 1 sensor por chamada: loop de controle não trava ~80 ms
  bool novo = false;
  if (k == 0) novo = lerUm(sEsq, okE, dE, FILTRO_ESQ);
  else if (k == 1) novo = lerUm(sCen, okC, dC, FILTRO_CEN);
  else novo = lerUm(sDir, okD, dD, FILTRO_DIR);
  k = (k + 1) % 3;
  if (novo) { tToF = millis(); seqToF++; }
}
// Centroide ponderado pela proximidade: ESQ=-1, CEN=0, DIR=+1
float erroVisao(bool &alvo) {
  auto w = [](int d) { return d < DIST_MAX_MM ? (float)(DIST_MAX_MM - d) : 0.0f; };
  float wE = w(dE), wC = w(dC), wD = w(dD), s = wE + wC + wD;
  alvo = s > 0;
  return alvo ? (wD - wE) / s : 0.0f;
}

// ---------------- Teste automático ----------------
// ALINHAR (PID) -> KICK (gira AUTO_KICK_GRAUS em malha aberta) -> FREIO -> RESPOSTA (PID solto;
// o tempo até o lock é a resposta ao degrau) -> repete do lado oposto, AUTO_PASSOS vezes.
enum AutoFase : uint8_t { AF_ALINHAR, AF_KICK, AF_FREIO, AF_RESPOSTA };
bool autoMode = false;
AutoFase autoFase = AF_ALINHAR;
int8_t autoLado = 1;                          // +1 = desvia para a direita (yaw +)
uint8_t autoN = 0;
uint32_t tAuto = 0;
float yawBaseAuto = 0;
uint16_t passo = 0;                           // nº do degrau durante a RESPOSTA, 0 fora dela (vai no CSV)

void autoParar(const char *msg) {
  autoMode = false; rodando = false; moverMotores(0, 0);
  Dados.printf("# %s\n", msg);
}

// kick = PWM de giro em malha aberta (0 = nenhum); freio = true => motores parados neste ciclo.
void autoPasso(uint32_t agora, bool alvo, bool lock, int &kick, bool &freio) {
  switch (autoFase) {
    case AF_ALINHAR:
      if (lock && (agora - tAlinhadoIni) >= TEMPO_LOCK_MS + AUTO_ESTAVEL_MS) {
        yawBaseAuto = yaw; tAuto = agora; autoFase = AF_KICK;
      } else if (agora - tAuto > AUTO_ALINHAR_MAX_MS) {
        autoParar("AUTO abortado: nao estabilizou o alinhamento (sem alvo ou PID oscilando)");
      }
      break;
    case AF_KICK:
      kick = autoLado * (int)AUTO_KICK_PWM;
      if (fabsf(yaw - yawBaseAuto) >= AUTO_KICK_GRAUS || (agora - tAuto) > AUTO_KICK_MAX_MS) {
        tAuto = agora; autoFase = AF_FREIO;
      }
      break;
    case AF_FREIO:
      freio = true;
      if (agora - tAuto >= AUTO_FREIO_MS) {
        pidVisao.reset(); pidGiro.reset(); saidaVisao = 0;
        autoN++; passo = autoN; tAuto = agora; autoFase = AF_RESPOSTA;
      }
      break;
    case AF_RESPOSTA:
      passo = autoN;
      if (lock) {
        Dados.printf("# passo %u/%u: lock em %.2f s\n", (unsigned)autoN, (unsigned)AUTO_PASSOS, (agora - tAuto) * 1e-3f);
      } else if ((agora - tAuto) > AUTO_RESPOSTA_MAX_MS) {
        if (!alvo) { autoParar("AUTO abortado: alvo fora dos cones. Ajuste AUTO_KICK_GRAUS (alvo deve cair num cone lateral)"); break; }
        Dados.printf("# passo %u/%u: sem lock em %lu ms\n", (unsigned)autoN, (unsigned)AUTO_PASSOS, (unsigned long)AUTO_RESPOSTA_MAX_MS);
      } else break;
      if (autoN >= AUTO_PASSOS) { autoParar("AUTO concluido: feche a janela do grafico para salvar CSV/PNG"); break; }
      autoLado = -autoLado; tAuto = agora; autoFase = AF_ALINHAR;
      break;
  }
}

// ---------------- Setup / comandos ----------------
void setup() {
  Serial.begin(115200);                       // USB continua disponível para depuração
#if BT_ATIVO
  SerialBT.begin("SumoTeste");                // nome que aparece no pareamento do PC
#endif
  pwmIniciar(); moverMotores(0, 0);
  Wire.begin(PIN_SDA, PIN_SCL); Wire.setClock(400000); Wire.setTimeOut(10);
  pinMode(PIN_XSHUT_ESQ, OUTPUT); pinMode(PIN_XSHUT_CEN, OUTPUT); pinMode(PIN_XSHUT_DIR, OUTPUT);
  digitalWrite(PIN_XSHUT_ESQ, LOW); digitalWrite(PIN_XSHUT_CEN, LOW); digitalWrite(PIN_XSHUT_DIR, LOW);
  delay(20);
  okE = iniciarToF(sEsq, ADDR_ESQ, PIN_XSHUT_ESQ);
  okD = iniciarToF(sDir, ADDR_DIR, PIN_XSHUT_DIR);
  okC = iniciarToF(sCen, ADDR_CEN, PIN_XSHUT_CEN);
  Dados.printf("# ToF E:%d C:%d D:%d\n", okE, okC, okD);
  Wire.beginTransmission(ADDR_MPU);
  mpuOK = (Wire.endTransmission() == 0) && mpuEsc(0x6B, 0x01) && mpuEsc(0x1A, 0x03) && mpuEsc(0x1B, 0x10);
  Dados.printf("# MPU: %d\n", mpuOK);
  if (mpuOK) { delay(100); calibrarBias(); }
  Dados.println("# Comandos: s=liga/desliga motores | m=modo V/C | z=zera | x=para | a=teste automatico");
  Dados.println("t_ms,erro,yaw,setpoint,erro_yaw,saida,dE,dC,dD,alvo,lock,rodando,modo,passo");
  tLoopUs = micros();
}

void comandos() {
  while (Dados.available()) {
    char c = Dados.read();
    if (c == 's') { rodando = !rodando; if (!rodando) { moverMotores(0, 0); autoMode = false; } pidVisao.reset(); pidGiro.reset();
                    Dados.printf("# Motores %s\n", rodando ? "LIGADOS" : "DESLIGADOS"); }
    else if (c == 'm') { modoCascata = !modoCascata; pidVisao.reset(); pidGiro.reset();
                         Dados.printf("# Modo %s\n", modoCascata ? "C (cascata ToF->yaw->PID giro)" : "V (PID de visao direto)"); }
    else if (c == 'z') { yaw = 0; setpoint = 0; pidVisao.reset(); pidGiro.reset(); Dados.println("# Yaw e PIDs zerados"); }
    else if (c == 'x') { rodando = false; autoMode = false; moverMotores(0, 0); Dados.println("# Motores DESLIGADOS"); }
    else if (c == 'a') {
      if (autoMode) autoParar("AUTO cancelado");
      else if (!okC || !mpuOK) Dados.println("# AUTO precisa do ToF do centro e do giroscopio");
      else {
        autoMode = true; rodando = true; autoFase = AF_ALINHAR; autoLado = 1; autoN = 0; tAuto = millis();
        pidVisao.reset(); pidGiro.reset();
        Dados.printf("# AUTO ligado: %u passos, degrau de %.0f graus. Objeto parado a 15-30 cm, de frente.\n",
                      (unsigned)AUTO_PASSOS, AUTO_KICK_GRAUS);
      }
    }
  }
}

// ---------------- Loop (1 kHz) ----------------
void loop() {
  comandos();
  uint32_t us = micros();
  if (us - tLoopUs < 1000) return;
  float dt = (us - tLoopUs) * 1e-6f; tLoopUs = us;
  if (dt > 0.05f) dt = 0.001f;
  uint32_t agora = millis();

  atualizarYaw(dt);
  if (agora - tToFPoll >= 4) { tToFPoll = agora; lerToFs(); }

  bool alvo; float erro = erroVisao(alvo);
  bool fresco = (int32_t)(agora - tToF) < (int32_t)TOF_TIMEOUT_MS;   // com sinal: tToF pode ser 1 ms "do futuro"
  alvo = alvo && fresco;
  bool novaAmostra = (seqToF != seqUsada);
  float dtAmostra = 0.02f;
  if (novaAmostra) { seqUsada = seqToF; dtAmostra = max((agora - tAmostraAnt) * 1e-3f, 0.005f); tAmostraAnt = agora; }

  // Lock: centro válido e erro pequeno por TEMPO_LOCK_MS
  bool perto = alvo && dC < DIST_MAX_MM && fabsf(erro) < ERRO_ALINHADO;
  if (!perto) tAlinhadoIni = 0; else if (!tAlinhadoIni) tAlinhadoIni = agora;
  bool lock = perto && (agora - tAlinhadoIni) >= TEMPO_LOCK_MS;

  int kick = 0; bool freio = false; passo = 0;
  if (autoMode && rodando) autoPasso(agora, alvo, lock, kick, freio);

  // ---- Controle ----
  if (alvo) tUltimoAlvo = agora;
  float saida = 0;
  if (alvo) {
    if (!modoCascata) {                                   // V: erro ToF -> PWM de giro
      if (novaAmostra) saidaVisao = pidVisao.calcular(erro, dtAmostra);
      saida = saidaVisao; setpoint = yaw; erroYaw = 0;
    } else {                                              // C: erro ToF -> yaw alvo -> PID do giro
      if (novaAmostra) setpoint = yaw + erro * K_ANG_GRAUS;
      erroYaw = setpoint - yaw;
      saida = pidGiro.calcular(erroYaw, dt);
    }
    saida = constrain(saida, -PWM_MAX_GIRO, PWM_MAX_GIRO);
    if (fabsf(saida) < 3) saida = 0;                      // zona morta de saída
    else if (fabsf(saida) < PWM_MIN_GIRO) saida = (saida > 0) ? PWM_MIN_GIRO : -PWM_MIN_GIRO;
  } else if (tUltimoAlvo != 0 && (agora - tUltimoAlvo) < TEMPO_SEGURA_MS) {
    // Perda curta: com laterais a 45° há ~20° cegos entre os cones; segue a última ação até reencontrar.
    if (!modoCascata) saida = saidaVisao;
    else { erroYaw = setpoint - yaw; saida = pidGiro.calcular(erroYaw, dt); }
    saida = constrain(saida, -PWM_MAX_GIRO, PWM_MAX_GIRO);
    if (fabsf(saida) < 3) saida = 0;
    else if (fabsf(saida) < PWM_MIN_GIRO) saida = (saida > 0) ? PWM_MIN_GIRO : -PWM_MIN_GIRO;
  } else {                                                // sem alvo: para e reinicia PIDs
    setpoint = yaw; erroYaw = 0; saidaVisao = 0;
    pidVisao.reset(); pidGiro.reset();
  }
  if (freio) { saida = 0; pidVisao.reset(); pidGiro.reset(); saidaVisao = 0; setpoint = yaw; erroYaw = 0; }
  else if (kick != 0) saida = kick;                       // degrau em malha aberta (teste automático)
  // Giro no lugar: erro > 0 (alvo à direita) -> esquerda frente, direita ré
  if (rodando) moverMotores((int)saida, -(int)saida);
  else moverMotores(0, 0);

  // Status periódico com os motores desligados (por Bluetooth as mensagens de boot já se perderam)
  if (!rodando && agora - tStatus >= 3000) {
    tStatus = agora;
    Dados.printf("# status: ToF E:%d C:%d D:%d | MPU:%d | motores OFF (s liga, a = teste automatico)\n", okE, okC, okD, mpuOK);
  }

  // ---- Log CSV ----
  if (agora - tLog >= PERIODO_LOG_MS) {
    tLog = agora;
    Dados.printf("%lu,%.3f,%.2f,%.2f,%.2f,%.1f,%d,%d,%d,%d,%d,%d,%d,%u\n",
                  (unsigned long)agora, erro, yaw, setpoint, erroYaw, saida,
                  dE, dC, dD, alvo, lock, rodando, modoCascata, (unsigned)passo);
  }
}