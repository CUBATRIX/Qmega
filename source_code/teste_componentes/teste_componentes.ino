/*
 * TESTE INDIVIDUAL DE COMPONENTES — Sumô 500g (ESP32)
 * Abra o Serial Monitor em 115200 baud (envie com "Nova linha").
 * Cada teste inicializa SOMENTE o seu hardware. Envie o número para trocar de teste.
 *
 *  1 = Scan I2C (lista endereços presentes)
 *  2 = ToF VL53L0X x3 (troca de endereço via XSHUT + leitura contínua)
 *  3 = OLED
 *  4 = Receptor IR -> LED (mostra o código de cada tecla e aplica a lógica do LED)
 *  5 = Giroscópio MPU6050 (WHO_AM_I, aceleração, taxa Z e yaw)
 *  6 = Sensores de refletância (QRE) analógicos
 *  7 = Chave do GPIO 14 (autônomo / Bluepad)
 *  8 = Motores DRV8833 (RODAS FORA DO CHÃO!)
 *  0 = Para tudo
 */
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <IRremote.hpp>

// ---------------- Pinagem ----------------
constexpr uint8_t PIN_SDA = 21, PIN_SCL = 22;
constexpr uint8_t PIN_XSHUT_ESQ = 23, PIN_XSHUT_CEN = 19, PIN_XSHUT_DIR = 18;
constexpr uint8_t ADDR_ESQ = 0x30, ADDR_CEN = 0x29, ADDR_DIR = 0x31;
constexpr uint8_t PIN_IR = 36, PIN_LED = 27;
constexpr uint8_t PIN_QRE_ESQ = 39, PIN_QRE_DIR = 34;
constexpr uint8_t PIN_SWITCH = 14;
constexpr uint8_t PIN_MOTOR[4] = {26, 25, 33, 32};   // IN1, IN2, IN3, IN4
constexpr uint32_t I2C_HZ = 100000;                  // 100 kHz: mais tolerante p/ depurar

// ---------------- Objetos ----------------
Adafruit_VL53L0X tofEsq, tofCen, tofDir;
bool okEsq = false, okCen = false, okDir = false;
int mmEsq = 8190, mmCen = 8190, mmDir = 8190;
uint32_t tAmostraEsq = 0, tAmostraCen = 0, tAmostraDir = 0;
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
uint8_t addrMPU = 0x68;

char teste = 0;
uint32_t tAux = 0;

// ---------------- Utilidades ----------------
void i2cIniciar() {
  Wire.end();
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(20);
}

void i2cScan() {
  uint8_t n = 0;
  Serial.print(F("Dispositivos I2C: "));
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf("0x%02X ", a); n++; }
  }
  if (!n) Serial.print(F("NENHUM (cheque SDA=21, SCL=22, GND e 3V3)"));
  Serial.println();
}

bool responde(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

void pwmIniciarMotores() {
  for (uint8_t i = 0; i < 4; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_MOTOR[i], 20000, 8);
#else
    ledcSetup(i, 20000, 8); ledcAttachPin(PIN_MOTOR[i], i);
#endif
  }
}
void pwmMotor(uint8_t i, uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_MOTOR[i], duty);
#else
  ledcWrite(i, duty);
#endif
}
void pararMotores() { for (uint8_t i = 0; i < 4; i++) pwmMotor(i, 0); }

// ---------------- Menu ----------------
void menu() {
  Serial.println(F("\n=== TESTE DE COMPONENTES ==="));
  Serial.println(F("1 Scan I2C | 2 ToF | 3 OLED | 4 IR+LED | 5 Giro | 6 QRE | 7 Chave | 8 Motores | 9 ToF diagnostico | 0 Para"));
}

// ---------------- Teste 2: ToF ----------------
bool iniciarUmToF(Adafruit_VL53L0X &s, uint8_t pinX, uint8_t addr, const char *nome) {
  digitalWrite(pinX, HIGH);
  delay(15);
  bool ok = s.begin(addr, false, &Wire, Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED);
  Serial.printf("  %-8s XSHUT ligado, begin(0x%02X): %s", nome, addr, ok ? "OK" : "FALHOU");
  if (ok) {
    ok = s.startRangeContinuous(20);
    Serial.printf(" | modo continuo: %s", ok ? "OK" : "FALHOU");
    Serial.printf(" | responde em 0x%02X: %s", addr, responde(addr) ? "SIM" : "NAO");
  } else {
    digitalWrite(pinX, LOW);   // desliga p/ não atrapalhar o próximo no 0x29
  }
  Serial.println();
  return ok;
}

void iniciarToF() {
  i2cIniciar();
  pinMode(PIN_XSHUT_ESQ, OUTPUT); pinMode(PIN_XSHUT_CEN, OUTPUT); pinMode(PIN_XSHUT_DIR, OUTPUT);
  digitalWrite(PIN_XSHUT_ESQ, LOW); digitalWrite(PIN_XSHUT_CEN, LOW); digitalWrite(PIN_XSHUT_DIR, LOW);
  delay(20);
  Serial.println(F("Todos em reset. Scan (deve estar vazio, ou so OLED/MPU):"));
  i2cScan();
  Serial.println(F("Acordando um por vez e trocando o endereco:"));
  okEsq = iniciarUmToF(tofEsq, PIN_XSHUT_ESQ, ADDR_ESQ, "ESQUERDO");
  okDir = iniciarUmToF(tofDir, PIN_XSHUT_DIR, ADDR_DIR, "DIREITO");
  okCen = iniciarUmToF(tofCen, PIN_XSHUT_CEN, ADDR_CEN, "CENTRO");
  Serial.println(F("Scan final (esperado 0x29 0x30 0x31 + OLED 0x3C + MPU 0x68):"));
  i2cScan();
  mmEsq = mmCen = mmDir = 8190;
  tAmostraEsq = tAmostraCen = tAmostraDir = 0;
}

void lerUmToF(Adafruit_VL53L0X &s, bool ok, int &mm, uint32_t &t) {
  if (!ok || !s.isRangeComplete()) return;
  uint16_t v = s.readRangeResult();
  mm = (v == 0 || v >= 8190) ? 8190 : v;
  t = millis();
}

void rodarToF() {
  lerUmToF(tofEsq, okEsq, mmEsq, tAmostraEsq);
  lerUmToF(tofCen, okCen, mmCen, tAmostraCen);
  lerUmToF(tofDir, okDir, mmDir, tAmostraDir);
  if (millis() - tAux < 150) return;
  tAux = millis();
  uint32_t agora = millis();
  auto txt = [&](bool ok, int mm, uint32_t t, char *buf) {
    if (!ok) strcpy(buf, " FALHA");
    else if (agora - t > 300) strcpy(buf, "  s/dado");
    else if (mm >= 8190) strcpy(buf, "   fora");
    else sprintf(buf, "%4d mm", mm);
  };
  char e[12], c[12], d[12];
  txt(okEsq, mmEsq, tAmostraEsq, e); txt(okCen, mmCen, tAmostraCen, c); txt(okDir, mmDir, tAmostraDir, d);
  Serial.printf("ESQ:%s | CEN:%s | DIR:%s\n", e, c, d);
}

// ---------------- Teste 9: ToF diagnóstico (disparo único, mostra RangeStatus) ----------------
// Usa config DEFAULT (não HIGH_SPEED) e rangingTest(): se aqui der "fora de alcance" e no
// teste 2 não, o culpado é o modo HIGH_SPEED. Se continuar ~50 mm com status 0, é obstáculo real.
Adafruit_VL53L0X::VL53L0X_Sense_config_t cfgToF = Adafruit_VL53L0X::VL53L0X_SENSE_DEFAULT;
const char *nomeCfgToF() {
  switch (cfgToF) {
    case Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE: return "LONG_RANGE (d=alcance)";
    case Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED: return "HIGH_SPEED (rapido)";
    case Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_ACCURACY: return "HIGH_ACCURACY (precisao)";
    default: return "DEFAULT";
  }
}
void iniciarToFDiag() {
  i2cIniciar();
  pinMode(PIN_XSHUT_ESQ, OUTPUT); pinMode(PIN_XSHUT_CEN, OUTPUT); pinMode(PIN_XSHUT_DIR, OUTPUT);
  digitalWrite(PIN_XSHUT_ESQ, LOW); digitalWrite(PIN_XSHUT_CEN, LOW); digitalWrite(PIN_XSHUT_DIR, LOW);
  delay(20);
  auto sobe = [&](Adafruit_VL53L0X &s, uint8_t px, uint8_t addr, bool &ok, const char *nome) {
    digitalWrite(px, HIGH); delay(15);
    ok = s.begin(addr, false, &Wire, cfgToF);
    Serial.printf("  %-8s begin(0x%02X): %s\n", nome, addr, ok ? "OK" : "FALHOU");
    if (!ok) digitalWrite(px, LOW);
  };
  sobe(tofEsq, PIN_XSHUT_ESQ, ADDR_ESQ, okEsq, "ESQUERDO");
  sobe(tofDir, PIN_XSHUT_DIR, ADDR_DIR, okDir, "DIREITO");
  sobe(tofCen, PIN_XSHUT_CEN, ADDR_CEN, okCen, "CENTRO");
  Serial.printf("Config: %s | troque com d=padrao l=long range h=high speed p=precisao\n", nomeCfgToF());
  Serial.println(F("status 0 = leitura valida | 4 = fora de alcance (mm vira ~8190). Aponte para espaco livre."));
  Serial.println(F("Tecle m = medir o sinal por 10 s (min/media/max por sensor + corte sugerido)."));
}

// Medição de sinal (tecla 'm' no teste 9): 10 s, mostra min/média/máx de cada sensor e sugere o corte.
bool medindo = false; uint32_t tMed = 0;
float sigMin_[3], sigMax_[3], sigSoma_[3]; uint16_t nMed_[3];
void iniciarMedicao() {
  medindo = true; tMed = millis();
  for (int i = 0; i < 3; i++) { sigMin_[i] = 1e9f; sigMax_[i] = 0; sigSoma_[i] = 0; nMed_[i] = 0; }
  Serial.println(F("# Medindo o sinal por 10 s. Nao mexa o robo nem o alvo..."));
}
void fimMedicao() {
  medindo = false;
  const char *nome[3] = {"ESQ", "CEN", "DIR"};
  Serial.println(F("# Resultado (sig em Mcps). Com campo livre: sigMin do FILTRO_xxx = max x 1,4. Com alvo: o min tem de ficar ACIMA do corte."));
  for (int i = 0; i < 3; i++) {
    if (!nMed_[i]) { Serial.printf("# %s: sem amostras\n", nome[i]); continue; }
    Serial.printf("# %s: min %.2f | media %.2f | max %.2f | n=%u | corte sugerido (campo livre) %.1f\n",
                  nome[i], sigMin_[i], sigSoma_[i] / nMed_[i], sigMax_[i], (unsigned)nMed_[i], sigMax_[i] * 1.4f);
  }
}
// Sinal (Mcps) lido direto do registrador de resultado (9.7 em 0x1A-0x1B): deve bater com o "sig" da biblioteca.
float sigRegistrador(uint8_t addr) {
  Wire.beginTransmission(addr); Wire.write(0x14);
  if (Wire.endTransmission() != 0) return -1;
  if (Wire.requestFrom(addr, (uint8_t)12) != 12) return -1;
  uint8_t b[12];
  for (uint8_t i = 0; i < 12; i++) b[i] = Wire.read();
  return (float)(((uint16_t)b[6] << 8) | b[7]) / 128.0f;
}
void rodarToFDiag() {
  if (millis() - tAux < (medindo ? 100 : 250)) return;
  tAux = millis();
  if (medindo && millis() - tMed >= 10000) fimMedicao();
  VL53L0X_RangingMeasurementData_t m;
  char e[48], c[48], d[48];
  uint8_t idx = 0;
  const uint8_t enderecos[3] = {ADDR_ESQ, ADDR_CEN, ADDR_DIR};
  auto le = [&](Adafruit_VL53L0X &s, bool ok, char *buf) {
    const uint8_t i = idx++;                       // 0=ESQ 1=CEN 2=DIR (ordem das chamadas abaixo)
    if (!ok) { strcpy(buf, "FALHA"); return; }
    s.rangingTest(&m, false);
    if (medindo) {
      const float sg = m.SignalRateRtnMegaCps / 65536.0f;
      sigMin_[i] = min(sigMin_[i], sg); sigMax_[i] = max(sigMax_[i], sg); sigSoma_[i] += sg; nMed_[i]++;
    }
    // sig = forca do sinal de retorno (Mcps): o fantasma costuma ser fraco; alvo real, forte
    sprintf(buf, "st%u %4u mm sig%.2f reg%.2f", (unsigned)m.RangeStatus, (unsigned)m.RangeMilliMeter,
            m.SignalRateRtnMegaCps / 65536.0f, sigRegistrador(enderecos[i]));
  };
  le(tofEsq, okEsq, e); le(tofCen, okCen, c); le(tofDir, okDir, d);   // ordem = ESQ, CEN, DIR
  Serial.printf("ESQ[%s] CEN[%s] DIR[%s]\n", e, c, d);
}

// ---------------- Teste 3: OLED ----------------
bool oledOK = false;
void iniciarOLED() {
  i2cIniciar();
  i2cScan();
  oledOK = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!oledOK) oledOK = oled.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  Serial.println(oledOK ? F("OLED inicializou. Veja o HUD no display.")
                        : F("OLED NAO respondeu em 0x3C/0x3D. Cheque fios e alimentacao 3V3."));
  oled.setTextSize(1);
}

void rodarOLED() {
  if (!oledOK || millis() - tAux < 250) return;
  tAux = millis();
  oled.clearDisplay();
  oled.fillRect(0, 0, 128, 11, SSD1306_WHITE);
  oled.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
  oled.setCursor(2, 2);
  oled.print("BAD BOTS | TESTE");
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 15);
  oled.print("STATUS: OLED OK");
  oled.drawLine(0, 25, 128, 25, SSD1306_WHITE);
  oled.setCursor(0, 30); oled.printf("E:%-4d C:%-4d D:%-4d", 123, 45, 6789);
  oled.setCursor(0, 42); oled.printf("QRE E:%-4d D:%-4d", 4095, 12);
  oled.setCursor(0, 54); oled.printf("CONT: %-8lu", (unsigned long)(millis() / 250));
  oled.display();
}

// ---------------- Teste 4: IR -> LED ----------------
enum EstIR { IR_PARADO, IR_READY, IR_EXEC, IR_STOP };
EstIR estIR = IR_PARADO;
uint32_t tLed = 0; bool nivelLed = false;

void iniciarIR() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  IrReceiver.begin(PIN_IR, DISABLE_LED_FEEDBACK);
  estIR = IR_PARADO;
  Serial.println(F("Aponte o controle. Botao 1 = READY (pisca 500ms) | 2 = EXECUTANDO (aceso) | 3 = STOP (pisca 250ms)"));
  Serial.println(F("Qualquer tecla imprime o codigo para voce mapear."));
}

void rodarIR() {
  if (IrReceiver.decode()) {
    if (IrReceiver.decodedIRData.protocol == UNKNOWN) {
      Serial.println(F("IR: sinal recebido, protocolo desconhecido (ruido ou remoto nao suportado)"));
    } else if (!(IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT)) {
      uint8_t cmd = IrReceiver.decodedIRData.command;
      Serial.printf("IR: protocolo=%s endereco=0x%X comando=0x%02X\n",
                    getProtocolString(IrReceiver.decodedIRData.protocol),
                    (unsigned)IrReceiver.decodedIRData.address, cmd);
      if (cmd == 0x0 || cmd == 0x45 || cmd == 0x16) estIR = IR_READY;
      else if (cmd == 0x1 || cmd == 0x46 || cmd == 0x19) estIR = IR_EXEC;
      else if (cmd == 0x2 || cmd == 0x47 || cmd == 0xD) estIR = IR_STOP;
    }
    IrReceiver.resume();
  }
  uint32_t agora = millis();
  switch (estIR) {
    case IR_PARADO: digitalWrite(PIN_LED, LOW); break;
    case IR_EXEC:   digitalWrite(PIN_LED, HIGH); break;
    case IR_READY:
    case IR_STOP: {
      uint16_t per = (estIR == IR_READY) ? 500 : 250;
      if (agora - tLed >= per) { nivelLed = !nivelLed; digitalWrite(PIN_LED, nivelLed); tLed = agora; }
      break;
    }
  }
}

// ---------------- Teste 5: Giroscópio ----------------
float yawT = 0, biasT = 0; uint32_t tUltGyro = 0; bool mpuOK = false;

bool mpuEscrever(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(addrMPU); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
bool mpuLer(int16_t *v) {   // ax ay az temp gx gy gz
  Wire.beginTransmission(addrMPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addrMPU, 14) != 14) return false;
  for (int i = 0; i < 7; i++) { uint8_t h = Wire.read(), l = Wire.read(); v[i] = (int16_t)((h << 8) | l); }
  return true;
}

void iniciarGiro() {
  i2cIniciar();
  i2cScan();
  mpuOK = false;
  for (uint8_t a : {(uint8_t)0x68, (uint8_t)0x69}) { if (responde(a)) { addrMPU = a; mpuOK = true; break; } }
  if (!mpuOK) { Serial.println(F("MPU6050 NAO responde em 0x68/0x69. Cheque SDA/SCL/VCC/GND.")); return; }
  Wire.beginTransmission(addrMPU); Wire.write(0x75); Wire.endTransmission(false);
  Wire.requestFrom((int)addrMPU, 1);
  uint8_t who = Wire.read();
  Serial.printf("MPU em 0x%02X | WHO_AM_I=0x%02X (0x68 = MPU6050; 0x70/0x71/0x72 = clone/MPU6500, costuma funcionar)\n", addrMPU, who);
  mpuEscrever(0x6B, 0x01); mpuEscrever(0x1A, 0x03); mpuEscrever(0x1B, 0x10);
  delay(100);
  Serial.println(F("Calibrando bias: mantenha o robo PARADO por 1 s..."));
  int16_t v[7]; double soma = 0; int n = 0;
  for (int i = 0; i < 200; i++) { if (mpuLer(v)) { soma += v[6]; n++; } delay(5); }
  biasT = n ? soma / n : 0;
  yawT = 0; tUltGyro = micros();
  Serial.printf("Bias Z = %.1f LSB (%d amostras). Gire o robo sobre o eixo vertical e veja o YAW.\n", biasT, n);
}

void rodarGiro() {
  if (!mpuOK) return;
  int16_t v[7];
  if (!mpuLer(v)) { if (millis() - tAux > 500) { Serial.println(F("Falha de leitura I2C do MPU")); tAux = millis(); } return; }
  uint32_t us = micros(); float dt = (us - tUltGyro) * 1e-6f; tUltGyro = us;
  float dps = (v[6] - biasT) / 32.8f;
  if (fabsf(dps) < 0.15f) dps = 0;
  yawT += dps * dt;
  if (millis() - tAux < 200) return;
  tAux = millis();
  Serial.printf("Az=%5.2f g | Temp=%4.1f C | Gz=%7.1f dps | YAW=%8.1f graus\n",
                v[2] / 16384.0f, v[3] / 340.0f + 36.53f, dps, yawT);
}

// ---------------- Teste 6/7: QRE e chave ----------------
void rodarQRE() {
  if (millis() - tAux < 200) return;
  tAux = millis();
  Serial.printf("QRE ESQ(39)=%4d | QRE DIR(34)=%4d  (0..4095)\n", analogRead(PIN_QRE_ESQ), analogRead(PIN_QRE_DIR));
}
int ultChave = -1;
void rodarChave() {
  int n = digitalRead(PIN_SWITCH);
  if (n != ultChave) { ultChave = n; Serial.printf("GPIO14 = %s\n", n ? "HIGH (3V3 = Bluepad)" : "LOW (aberto = autonomo)"); }
}

// ---------------- Teste 8: Motores ----------------
// Passo: 0 ESQ frente, 2 ESQ re, 4 DIR frente, 6 DIR re (1 s cada, 0,6 s de pausa)
int passoMot = -1; uint32_t tMot = 0;
constexpr uint8_t PWM_TESTE = 110;   // ~43%: seguro p/ teste

void rodarMotores() {
  uint32_t agora = millis();
  if (passoMot == -1) {                       // contagem de seguranca
    if (agora - tMot < 3000) return;
    passoMot = 0; tMot = agora - 99999;
  }
  uint32_t dur = (passoMot % 2 == 1) ? 1000 : 600;   // ímpar = motor girando
  if (agora - tMot < dur) return;
  pararMotores();
  tMot = agora;
  if (passoMot > 7) { Serial.println(F("Fim do teste de motores.")); passoMot = 99; teste = 0; return; }
  switch (passoMot) {
    case 0: Serial.println(F("ESQUERDO frente (OUT1, IN1=26)")); pwmMotor(0, PWM_TESTE); break;
    case 2: Serial.println(F("ESQUERDO re (OUT2, IN2=25)"));     pwmMotor(1, PWM_TESTE); break;
    case 4: Serial.println(F("DIREITO frente (OUT4, IN4=32)")); pwmMotor(3, PWM_TESTE); break;  // frente = IN4 (igual ao codigo Bluepad)
    case 6: Serial.println(F("DIREITO re (OUT3, IN3=33)"));     pwmMotor(2, PWM_TESTE); break;
    default: break;
  }
  passoMot++;
}

// ---------------- Troca de teste ----------------
void encerrarTesteAtual() {
  pararMotores();
  digitalWrite(PIN_LED, LOW);
  if (teste == '4') IrReceiver.stop();
  if (teste == '2' || teste == '9') { digitalWrite(PIN_XSHUT_ESQ, LOW); digitalWrite(PIN_XSHUT_CEN, LOW); digitalWrite(PIN_XSHUT_DIR, LOW); }
}

void trocarTeste(char c) {
  if (c < '0' || c > '9') return;
  encerrarTesteAtual();
  teste = (c == '0') ? 0 : c;
  tAux = millis();
  Serial.printf("\n--- Teste %c ---\n", c);
  switch (c) {
    case '0': menu(); break;
    case '1': i2cIniciar(); break;
    case '2': iniciarToF(); break;
    case '9': iniciarToFDiag(); break;
    case '3': iniciarOLED(); break;
    case '4': iniciarIR(); break;
    case '5': iniciarGiro(); break;
    case '6': analogReadResolution(12); analogSetPinAttenuation(PIN_QRE_ESQ, ADC_11db); analogSetPinAttenuation(PIN_QRE_DIR, ADC_11db); break;
    case '7': pinMode(PIN_SWITCH, INPUT_PULLDOWN); ultChave = -1; break;   // switch ao 3V3
    case '8':
      pwmIniciarMotores(); pararMotores();
      Serial.println(F("ATENCAO: tire as rodas do chao. Comeca em 3 s. Envie 0 para abortar."));
      passoMot = -1; tMot = millis();
      break;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  delay(500);
  menu();
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (teste == '9' && c == 'm') {
      iniciarMedicao();
    } else if (teste == '9' && (c == 'd' || c == 'l' || c == 'h' || c == 'p')) {   // troca a config do ToF no teste 9
      cfgToF = (c == 'l') ? Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE
             : (c == 'h') ? Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED
             : (c == 'p') ? Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_ACCURACY
                          : Adafruit_VL53L0X::VL53L0X_SENSE_DEFAULT;
      iniciarToFDiag();
    } else {
      trocarTeste(c);
    }
  }
  switch (teste) {
    case '1': if (millis() - tAux > 2000) { tAux = millis(); i2cScan(); } break;
    case '2': rodarToF(); break;
    case '9': rodarToFDiag(); break;
    case '3': rodarOLED(); break;
    case '4': rodarIR(); break;
    case '5': rodarGiro(); break;
    case '6': rodarQRE(); break;
    case '7': rodarChave(); break;
    case '8': rodarMotores(); break;
  }
  delay(2);
}
