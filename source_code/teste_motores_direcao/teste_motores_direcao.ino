/*
 * TESTE DE DIREÇÃO DOS MOTORES — ESP32 + DRV8833
 *
 * Monitor Serial 115200, "Nova linha". Digite uma letra + Enter; o robô se move por 1 s e para sozinho.
 *   F = FRENTE    (esquerdo e direito para frente)
 *   D = DIREITA   (gira no lugar para a direita: esquerdo frente, direito ré)
 *   E = ESQUERDA  (gira no lugar para a esquerda: direito frente, esquerdo ré)
 * Extras para achar a causa de um problema:
 *   T = TRÁS      (os dois para trás)
 *   1 = só o motor ESQUERDO para frente      2 = só o motor DIREITO para frente
 *   X = para tudo
 *
 * "Direita/esquerda" é a do próprio robô, olhando de trás para a frente.
 * Para o primeiro teste, apoie o robô num bloco com as rodas no ar. Depois teste no chão.
 *
 * Como ler o resultado:
 *   F anda para trás nos dois        -> INVERTE_MOTOR_ESQ e INVERTE_MOTOR_DIR = true
 *   F anda certo, mas D gira à esquerda -> lados trocados: ponha TROCA_LADOS = true
 *   1 mexe a roda direita / 2 a esquerda -> lados trocados (TROCA_LADOS = true)
 *   só uma roda sai ao contrário     -> inverta só o flag daquele motor
 */
#include <Arduino.h>

// ---------------- Pinagem (a mesma dos outros sketches) ----------------
constexpr uint8_t PIN_MOTOR[4] = {26, 25, 33, 32};   // IN1, IN2 (OUT1/2 = esquerdo) | IN3, IN4 (OUT3/4 = direito)
#define INVERTE_MOTOR_ESQ false
#define INVERTE_MOTOR_DIR false
#define TROCA_LADOS false                            // true = troca qual canal do driver é "esquerdo" e "direito"

// ---------------- Ajustes ----------------
constexpr int      VEL = 110;                        // 0..255 (110 ≈ 43%)
constexpr uint32_t DURACAO_MS = 1000;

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
// esquerdo = OUT1/2 (frente = IN1) | direito = OUT3/4 (frente = IN4)
void moverMotores(int e, int d) {
  if (INVERTE_MOTOR_ESQ) e = -e;
  if (INVERTE_MOTOR_DIR) d = -d;
  if (TROCA_LADOS) { int t = e; e = d; d = t; }
  canal(0, 1, e); canal(3, 2, d);
}

// ---------------- Comandos ----------------
bool rodando = false;
uint32_t tIni = 0;

void comando(int e, int d, const char *texto) {
  moverMotores(e, d);
  rodando = true; tIni = millis();
  Serial.printf("%s  (esq=%d dir=%d, %lu ms)\n", texto, e, d, (unsigned long)DURACAO_MS);
}

void parar() { moverMotores(0, 0); rodando = false; }

void setup() {
  Serial.begin(115200);
  pwmIniciar(); parar();
  Serial.println("Teste de direcao dos motores. Digite F (frente), D (direita), E (esquerda), T (tras), 1 (so esq), 2 (so dir), X (para).");
  Serial.printf("INVERTE_ESQ=%d INVERTE_DIR=%d TROCA_LADOS=%d VEL=%d\n", INVERTE_MOTOR_ESQ, INVERTE_MOTOR_DIR, TROCA_LADOS, VEL);
}

void loop() {
  while (Serial.available()) {
    char c = toupper(Serial.read());
    if      (c == 'F') comando(+VEL, +VEL, "FRENTE: esquerdo e direito para frente");
    else if (c == 'T') comando(-VEL, -VEL, "TRAS: esquerdo e direito para tras");
    else if (c == 'D') comando(+VEL, -VEL, "DIREITA: esquerdo frente, direito re -> deve girar para a DIREITA");
    else if (c == 'E') comando(-VEL, +VEL, "ESQUERDA: direito frente, esquerdo re -> deve girar para a ESQUERDA");
    else if (c == '1') comando(+VEL, 0,   "So o motor ESQUERDO para frente");
    else if (c == '2') comando(0, +VEL,   "So o motor DIREITO para frente");
    else if (c == 'X') { parar(); Serial.println("PARADO"); }
  }
  if (rodando && millis() - tIni >= DURACAO_MS) { parar(); Serial.println("(parou)"); }
}
