// ===== HEXABOT v14 - 6 pernas (A-F) x 2 motores - ESP32-S3 - DOIS NUCLEOS + IA + JOYSTICK + SONAR =====
// NOVO NA v14: slider RITMO (0,8x a 1,6x) = mais velocidade na marcha com IA. Acelera o ciclo das pernas
//  (a rede foi treinada em 1,0x; acima de ~1,3x os servos podem nao acompanhar e o robo escorregar. Va subindo
//  de 0,1 em 0,1 e compare a distancia em 30 s). Junto, o GANHO maior (70-100%) ajuda a levantar mais o pe.
// NOVO NA v13: SONAR HC-SR04 (TRIG = GPIO 10, ECHO = GPIO 11, ECHO com divisor de tensao 1k+2k para 3,3 V).
//  1) ANTI-COLISAO: com a IA ligada, se houver obstaculo a menos de DESVIAR cm a frente, o comando "frente" do
//     joystick e bloqueado (girar e dar re continuam livres).
//  2) EXPLORAR: o robo anda sozinho para frente; ao achar barreira para, gira um angulo aleatorio (70 a 140 graus,
//     medido pelo giroscopio), confere se esta livre e segue. Se continuar bloqueado, gira mais; depois de 4
//     tentativas da re e tenta outro lado. Mexer no joystick cancela a exploracao.
//  3) ATOLADO: se os motores estao andando ha mais de N s e os sensores nao mostram progresso (distancia do
//     sonar nao muda 4 cm, ou giro menor que 20 graus, ou inclinacao > 20 graus por 3 s) o robo PARA (pose neutra)
//     e so volta com o botao "Liberar atolado". Sem eco do sonar por 4 s a exploracao tambem para.
// NOVO NA v12: POSICAO NEUTRA AUTOMATICA. Com a IA ligada, se o joystick esta solto (robo parado), os 12 servos
//  vao suavemente (0,7 s) para 90 graus, a mesma pose de quando liga, sem pernas no ar. Ao mexer o joystick
//  a marcha recomeca do inicio (0,35 s). Ao apertar IA LIGAR o robo tambem vai primeiro para a pose neutra.
// NOVO NA v11: a rede (treino de eficiencia) tem mais liberdade para LEVANTAR o pe: correcao de ate
//  +-25 graus no motor 1 (levanta/abaixa) e +-10 no motor 2 (balanco), para nao arrastar. Os limites e o
//  ritmo vem do hexabot_policy.h (POL_ACT_LIFT, POL_ACT_SWING, POL_RATE). GANHO 50% = metade disso.
//  Use o hexabot_policy.h gerado pelo NOVO treino.
// NOVO NA v10: JOYSTICK na pagina (celular). Para cima = frente, para baixo = tras, esquerda/direita = giro
//  (em cima ou embaixo = curva; so para os lados = giro no proprio eixo). Soltar = parar.
//  Precisa do hexabot_policy.h gerado pelo NOVO treino (hexabot_export.py), com comandos v,w.
//  Se o sinal de parar de chegar por 1,5 s (celular desconectou), o robo para sozinho.
// NOVO NA v9: modo IA. Uma rede neural pequena (22-128-128-12, treinada no Genesis) soma correcoes
// de ate +-10 graus em cima da marcha base, 50 vezes por segundo, no nucleo 1.
//  - Precisa do arquivo hexabot_policy.h na mesma pasta do sketch (gerado por hexabot_export.py).
//  - Na pagina: botao IA LIGAR/DESLIGAR, sliders VELOCIDADE, GIRO e GANHO (limite da correcao).
//  - Comece com GANHO 50 (= +-5 graus) e o robo no chao. Se inclinar mais de 40 graus, a IA desliga.
//  - Usa a marcha base do arquivo (POL_KEYS), nao as poses gravadas.
// Core Arduino-ESP32 3.x. Wi-Fi AP "Hexabot" / "12345678" -> http://192.168.4.1
// Servos LEDC : 1, 2, 4, 5, 6, 7, 15, 16 (idx 0..7) | MCPWM: 17, 18, 12, 13 (idx 8..11)
// MPU6050: SDA=8, SCL=9. Perna A = servos 0,1 | B = 2,3 | C = 4,5 | D = 6,7 | E = 8,9 | F = 10,11
// Motor 1 de cada perna = levanta/abaixa o pe | Motor 2 = balanca a perna frente/tras.
//
// NOVIDADES DA v8
//  1) IMU com fusao giroscopio + acelerometro (filtro complementar com confianca adaptativa),
//     filtro digital do proprio MPU (20 Hz), vies do giroscopio calibrado e saidas pitch/roll
//     + velocidade angular (gx, gy, gz) no log. Tenta os enderecos 0x68 e 0x69.
//  2) Movimento FLUIDO: a sequencia vira uma trajetoria continua (interpolacao cubica que nao
//     ultrapassa os angulos das poses). O slider FLUIDEZ vai de 0 (para em cada pose, como antes)
//     a 100 (continuo). Em ciclo (LOOP) o final liga no comeco sem parar.
//
// ORIENTACAO DO MPU (robo: x = frente, y = esquerda, z = cima; esquerda = lado das pernas A-B-C)
//  Montagem atual: plano, chips para cima, na frente entre D e A, pinos virados para o interior.
//  Teste: levante a FRENTE (lado A/D) com a mao -> pitch fica POSITIVO.
//         levante o lado ESQUERDO (A-B-C)       -> roll fica POSITIVO.
//  Se o sinal sair errado, ajuste os 3 defines IMU_* abaixo (troque os sinais de DOIS em DOIS,
//  ou troque os eixos; o mapeamento tem que continuar sendo uma rotacao).
//
// POSES: cada perna tem 10 movimentos (A1..A10 ... F1..F10), salvos na flash.
// SEQUENCIA: A1+C1+E1 B1+D1+F1  (+ = juntos) | A1@300 = tempo do passo | # comentario
//   Cada passo = keyframe. Pernas que nao aparecem no passo mantem o angulo anterior.
// LOG: ate 30 s a 50 Hz (angulos, pitch, roll, gx, gy, gz) em CSV. POSES: CSV de todas as poses.
// Dica: para movimento fluido use PAUSA = 0.

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Wire.h>
#include <math.h>
#include "driver/mcpwm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "hexabot_policy.h"

#define N 12
#define NL 6
#define NPOSE 10
#define MAXST 80
#define MAXK (MAXST * 2 + 2)
#define SCRIPT_MAX 1500
#define US_MIN 500
#define US_MAX 2500
#define PERIOD_MS 20
#define LOGN 1500

// ---- Mapeamento do sensor para o robo (0 = eixo X, 1 = Y, 2 = Z do chip) ----
#define IMU_FWD_AX 0    // eixo do sensor que aponta para a FRENTE
#define IMU_FWD_SG 1
#define IMU_LFT_AX 1    // eixo do sensor que aponta para a ESQUERDA
#define IMU_LFT_SG 1
#define IMU_UP_AX 2     // eixo do sensor que aponta para CIMA
#define IMU_UP_SG 1
#define TRIG_PIN 10         // sonar HC-SR04
#define ECHO_PIN 11         // use divisor de tensao 1k (ECHO->pino) + 2k (pino->GND)
#define IMU_I2C_HZ 100000   // 100 kHz = mais robusto. Pode subir para 400000 se estiver estavel.

const uint8_t lpin[8] = {1, 2, 4, 5, 6, 7, 15, 16};
const uint8_t mpin[4] = {17, 18, 12, 13};

WebServer server(80);
Preferences prefs;
SemaphoreHandle_t mtx;     // protege LG, steps e snap
QueueHandle_t cmdQ;        // web -> controle

// ---------- Dados compartilhados ----------
struct Legs { uint8_t used[NL][NPOSE]; uint8_t a[NL][NPOSE][2]; } LG;
struct Step { int8_t pose[NL]; uint16_t ms; };
Step steps[MAXST];
volatile int nSteps = 0;

volatile int tempoMs = 600;   // tempo padrao de cada passo
volatile int suav = 60;       // FLUIDEZ: 0 = para em cada pose ... 100 = continuo
volatile int pausaMs = 0;     // pausa entre passos (0 = movimento continuo)

String script = "";           // so o nucleo 0 mexe
String lastErr = "";          // so o nucleo 0 mexe
volatile bool legsDirty = false, cfgDirty = false, scriptDirty = false, offDirty = false;

volatile bool gRun = false;   // sequencia rodando
volatile bool gBusy = false;  // sequencia ou movimento em andamento

struct LogS { uint32_t t; int16_t ang[N]; int16_t p, r, gx, gy, gz; uint8_t step; };
LogS logbuf[LOGN];
volatile int logN = 0;
volatile bool logOn = false;

struct Snap {
  float a[N]; int ix, n; bool run, mpu; float p, r, avg, mx; uint32_t ov, mf; bool lg; int ln; int cal; bool pol; float pa; float sd; uint8_t ms; bool ex;
} snap;

// ---------- Comandos web -> controle ----------
enum : uint8_t { C_SET, C_CENTER, C_MOVE, C_RUN, C_STOP, C_LOG, C_CALIB, C_POL, C_EXPL };
struct Cmd { uint8_t t; uint8_t i; float a; uint16_t ms; uint8_t flag; uint8_t loop; int8_t pose[NL]; };

void sendCmd(const Cmd& c) { xQueueSend(cmdQ, &c, 0); }

// ---------- Estado do controle (so o nucleo 1 mexe) ----------
float cur[N], st[N], tgt[N];
bool moving = false;
uint32_t t0 = 0, dur = 1;
int runState = 0;             // 0 parado, 1 indo para o inicio, 2 trajetoria, 3 IA
// ---- IA ----
volatile float polRate = 1.0f;
volatile float polV = 0.0f, polW = 0.0f, polGain = 50.0f;    // joystick: v frente/tras -1..1, w giro -1..1 (+ = esquerda), ganho 0..100 %
volatile uint32_t polCmdMs = 0;
float polRest = 1.0f;                                       // 1 = pose neutra, 0 = marcha normal
float polCv = 0, polCw = 0;                                  // comando suavizado (igual ao treino)
volatile bool polOn = false;
bool pendingPol = false;
float polPhase = 0, polAct[12], polMean = 0;

// ---------- Sonar / exploracao / atolado ----------
volatile float sonCm = 999.0f;                 // distancia filtrada (999 = sem eco)
volatile uint32_t echoRise = 0, echoFall = 0; volatile bool echoDone = false;
bool sonWait = false; uint8_t sonPh = 0; float sonH[3] = {999, 999, 999}; uint8_t sonI = 0;
uint32_t sonLastValidMs = 0, sonWarnMs = 0;
volatile bool avoidOn = true, stuckOn = true, exOn = false, stuckFlag = false;
volatile float avoidCm = 25.0f, exSpeed = 0.7f, stuckS = 8.0f;
volatile uint8_t statusCode = 0;               // 0 manual, 1 explorando, 2 desviando, 3 frente bloqueada, 4 atolado, 5 sonar sem eco
enum : uint8_t { EX_FWD, EX_STOP, EX_TURN, EX_CHECK, EX_BACK };
uint8_t exSt = EX_FWD, exTries = 0; int8_t exDir = 1; uint32_t exT0 = 0; float exTarget = 90;
float yawDeg = 0, exYaw0 = 0;
uint32_t stkT0 = 0, tiltMs = 0; float stkD0 = 0, stkYaw0 = 0, stkV = 0, stkW = 0;
bool logAuto = false;
uint32_t logT0 = 0;

// trajetoria (keyframes)
float kf[N][MAXK];            // angulos
float km[N][MAXK];            // tangentes (graus/s)
float kt[MAXK];               // tempos (s)
uint8_t kStep[MAXK];          // passo (1..n) de cada keyframe
int nk = 0, seg = 0;
float trajPeriod = 0;
bool trajLoop = false;
uint32_t flowT0 = 0;

// ---------- IMU ----------
uint8_t mpuAddr = 0x68;
bool mpuOk = false;
uint32_t mpuFail = 0;
float ux = 0, uy = 0, uz = 1;                 // direcao "para cima" no referencial do robo
bool imuInit = false;
uint32_t lastImuUs = 0;
float gRx = 0, gRy = 0, gRz = 0;              // giroscopio bruto (graus/s, referencial do robo)
float gbx = 0, gby = 0, gbz = 0;              // vies do giroscopio
float wx = 0, wy = 0, wz = 0;                 // giroscopio sem vies
float pitchRaw = 0, rollRaw = 0;              // angulos do filtro, sem zero
float pitch = 0, roll = 0;                    // com zero aplicado
float pitchOff = 0, rollOff = 0;
bool calActive = false;
int calWait = 0, calCycles = 0, calN = 0;
double calSp = 0, calSr = 0, calSp2 = 0, calSr2 = 0;
double calGx = 0, calGy = 0, calGz = 0, calGx2 = 0, calGy2 = 0, calGz2 = 0;
volatile int calStatus = 0;                   // 0 nunca, 1 ok, 2 falhou (robo mexendo), 3 medindo

// ---------- Servos ----------
void writeUs(int i, uint32_t us) {
  if (i < 8) {
    ledcWrite(lpin[i], (us * 16383UL) / 20000UL);
  } else {
    int k = i - 8;
    mcpwm_timer_t t = (k < 2) ? MCPWM_TIMER_0 : MCPWM_TIMER_1;
    mcpwm_operator_t o = (k % 2) ? MCPWM_OPR_B : MCPWM_OPR_A;
    mcpwm_set_duty_in_us(MCPWM_UNIT_0, t, o, us);
  }
}

void apply(int i) {
  float a = constrain(cur[i], 0, 180);
  writeUs(i, US_MIN + (uint32_t)(a * (US_MAX - US_MIN) / 180.0f));
}

void initServoHW() {
  mcpwm_config_t c;
  c.frequency = 50;
  c.cmpr_a = 0;
  c.cmpr_b = 0;
  c.duty_mode = MCPWM_DUTY_MODE_0;
  c.counter_mode = MCPWM_UP_COUNTER;
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, mpin[0]);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, mpin[1]);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1A, mpin[2]);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1B, mpin[3]);
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &c);
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_1, &c);
  for (int i = 0; i < N; i++) {   // um servo por vez (evita brownout)
    cur[i] = 90; st[i] = 90; tgt[i] = 90;
    if (i < 8) ledcAttach(lpin[i], 50, 14);
    apply(i);
    delay(150);
  }
}

// ---------- Movimentos simples (uma pose / centro) ----------
void moveLegs(const int8_t pose[NL], uint32_t ms) {
  bool any = false;
  for (int i = 0; i < N; i++) { st[i] = cur[i]; tgt[i] = cur[i]; }
  xSemaphoreTake(mtx, portMAX_DELAY);
  for (int l = 0; l < NL; l++)
    if (pose[l] >= 0) {
      any = true;
      for (int j = 0; j < 2; j++) tgt[l * 2 + j] = LG.a[l][pose[l]][j];
    }
  xSemaphoreGive(mtx);
  if (any) { dur = max<uint32_t>(ms, 50); t0 = millis(); moving = true; }
  else moving = false;
}

void moveCenter() {
  for (int i = 0; i < N; i++) { st[i] = cur[i]; tgt[i] = 90; }
  dur = 600; t0 = millis(); moving = true;
}

void stopRun() {
  runState = 0; moving = false; pendingPol = false; polOn = false; exOn = false;
  if (logAuto) { logOn = false; logAuto = false; }
}

// ---------- Trajetoria fluida ----------
// tangente que nao ultrapassa os angulos das poses (media harmonica ponderada)
float tang(int j, int ip, int i, int in_) {
  float hp = kt[i] - kt[ip]; if (hp <= 0) hp += trajPeriod;
  float hn = kt[in_] - kt[i]; if (hn <= 0) hn += trajPeriod;
  float dp = (kf[j][i] - kf[j][ip]) / hp;
  float dn = (kf[j][in_] - kf[j][i]) / hn;
  if (dp * dn <= 0) return 0;
  float w1 = 2 * hn + hp, w2 = hn + 2 * hp;
  return (w1 + w2) / (w1 / dp + w2 / dn);
}

bool buildTraj(bool loop) {
  Step ls[MAXST];
  Legs lg;
  int n;
  xSemaphoreTake(mtx, portMAX_DELAY);
  n = nSteps; if (n > MAXST) n = MAXST;
  memcpy(ls, steps, sizeof(Step) * n);
  memcpy(&lg, &LG, sizeof(lg));
  xSemaphoreGive(mtx);
  if (n <= 0) return false;

  float base[N], val[N];
  for (int j = 0; j < N; j++) base[j] = cur[j];
  if (loop) {   // em ciclo, o inicio = ultimo valor citado de cada junta
    for (int k = 0; k < n; k++)
      for (int l = 0; l < NL; l++) {
        int p = ls[k].pose[l];
        if (p >= 0 && lg.used[l][p])
          for (int m = 0; m < 2; m++) base[l * 2 + m] = lg.a[l][p][m];
      }
  }
  for (int j = 0; j < N; j++) { val[j] = base[j]; kf[j][0] = base[j]; }
  kt[0] = 0; kStep[0] = 0; nk = 1;
  float T = 0;
  for (int k = 0; k < n; k++) {
    for (int l = 0; l < NL; l++) {
      int p = ls[k].pose[l];
      if (p >= 0 && lg.used[l][p])
        for (int m = 0; m < 2; m++) val[l * 2 + m] = lg.a[l][p][m];
    }
    T += (ls[k].ms ? ls[k].ms : tempoMs) / 1000.0f;
    kt[nk] = T; kStep[nk] = k + 1;
    for (int j = 0; j < N; j++) kf[j][nk] = val[j];
    nk++;
    if (pausaMs > 0) {
      T += pausaMs / 1000.0f;
      kt[nk] = T; kStep[nk] = k + 1;
      for (int j = 0; j < N; j++) kf[j][nk] = val[j];
      nk++;
    }
  }
  trajPeriod = T;
  trajLoop = loop;

  float fl = constrain((int)suav, 0, 100) / 100.0f;   // fluidez
  for (int j = 0; j < N; j++) {
    for (int i = 0; i < nk; i++) km[j][i] = 0;
    for (int i = 1; i < nk - 1; i++) km[j][i] = fl * tang(j, i - 1, i, i + 1);
    if (loop) {
      float m0 = fl * tang(j, nk - 2, 0, 1);
      km[j][0] = m0; km[j][nk - 1] = m0;
    }
  }
  return true;
}

void startTraj() {
  seg = 0; flowT0 = millis(); runState = 2; moving = false;
}

void trajTick(uint32_t now) {
  float t = (now - flowT0) / 1000.0f;
  if (trajLoop) {
    t = fmodf(t, trajPeriod);
  } else if (t >= trajPeriod) {
    for (int j = 0; j < N; j++) { cur[j] = kf[j][nk - 1]; apply(j); }
    stopRun();
    return;
  }
  if (seg >= nk - 1 || t < kt[seg]) seg = 0;
  while (seg < nk - 2 && t >= kt[seg + 1]) seg++;
  float h = kt[seg + 1] - kt[seg];
  float s = (t - kt[seg]) / h;
  float s2 = s * s, s3 = s2 * s;
  float h00 = 2 * s3 - 3 * s2 + 1, h10 = s3 - 2 * s2 + s;
  float h01 = -2 * s3 + 3 * s2, h11 = s3 - s2;
  for (int j = 0; j < N; j++)
    cur[j] = h00 * kf[j][seg] + h10 * h * km[j][seg] + h01 * kf[j][seg + 1] + h11 * h * km[j][seg + 1];
  for (int j = 0; j < N; j++) apply(j);   // os 12 de uma vez
}

void startRun(bool loop) {
  stopRun();
  if (!buildTraj(loop)) return;
  float md = 0;
  for (int j = 0; j < N; j++) md = max(md, fabsf(kf[j][0] - cur[j]));
  if (md > 1.0f) {   // vai suavemente ate o ponto de partida
    for (int j = 0; j < N; j++) { st[j] = cur[j]; tgt[j] = kf[j][0]; }
    dur = (uint32_t)constrain(md * 14.0f, 300.0f, 2000.0f);
    t0 = millis(); moving = true; runState = 1;
  } else {
    startTraj();
  }
}

// ---------- IA: marcha base + rede neural ----------
void mixCmd(float v, float w, float& m, float& aL, float& aR) {   // comando -> ritmo e amplitude de cada lado
  float sL = constrain(v - w, -1.0f, 1.0f), sR = constrain(v + w, -1.0f, 1.0f);
  m = max(fabsf(sL), fabsf(sR));
  if (m > 1e-3f) { aL = sL / m; aR = sR / m; } else { aL = 1.0f; aR = 1.0f; }
}

void refDeg(float phase, float* out) {          // marcha base (graus de servo), igual ao treino
  float u = fmodf(phase, 1.0f) * 4.0f; int i = (int)u; if (i > 3) i = 3; if (i < 0) i = 0;
  float s = u - i; int j = (i + 1) & 3, p = (i + 3) & 3, q = j;
  float h = POL_STEP_T, s2 = s * s, s3 = s2 * s;
  float h00 = 2 * s3 - 3 * s2 + 1, h10 = s3 - 2 * s2 + s, h01 = -2 * s3 + 3 * s2, h11 = s3 - s2;
  for (int k = 0; k < 12; k++) {
    float ki = POL_KEYS[i * 12 + k], kj = POL_KEYS[j * 12 + k];
    float dp = ki - POL_KEYS[p * 12 + k], dn = POL_KEYS[q * 12 + k] - ki;
    float mi = (dp * dn <= 0) ? 0.0f : 2 * dp * dn / (dp + dn + 1e-9f) / h;
    int j2 = (j + 1) & 3;
    float dp2 = kj - ki, dn2 = POL_KEYS[j2 * 12 + k] - kj;
    float mj = (dp2 * dn2 <= 0) ? 0.0f : 2 * dp2 * dn2 / (dp2 + dn2 + 1e-9f) / h;
    out[k] = h00 * ki + h10 * h * mi + h01 * kj + h11 * h * mj;
  }
}

void refDegCmd(float phase, float aL, float aR, float* out) {   // marcha base com amplitude do balanco por lado
  refDeg(phase, out);
  for (int k = 1; k < 12; k += 2) {                              // juntas impares = balanco (motor 2)
    float ctr = 0.25f * (POL_KEYS[k] + POL_KEYS[12 + k] + POL_KEYS[24 + k] + POL_KEYS[36 + k]);
    float sc = (k < 6) ? aL : aR;                                // A,B,C = esquerda | D,E,F = direita
    out[k] = ctr + (out[k] - ctr) * sc;
  }
}

void polForward(const float* in, float* out) {   // 22 -> 128 -> 128 -> 12 (ELU)
  float x[POL_NIN], h1[POL_NH], h2[POL_NH];
  for (int i = 0; i < POL_NIN; i++) x[i] = (in[i] - POL_MEAN[i]) * POL_INV[i];
  for (int r = 0; r < POL_NH; r++) {
    float a = POL_B0[r]; const float* w = &POL_W0[r * POL_NIN];
    for (int i = 0; i < POL_NIN; i++) a += w[i] * x[i];
    h1[r] = a > 0 ? a : expm1f(a);
  }
  for (int r = 0; r < POL_NH; r++) {
    float a = POL_B1[r]; const float* w = &POL_W1[r * POL_NH];
    for (int i = 0; i < POL_NH; i++) a += w[i] * h1[i];
    h2[r] = a > 0 ? a : expm1f(a);
  }
  for (int r = 0; r < POL_NOUT; r++) {
    float a = POL_B2[r]; const float* w = &POL_W2[r * POL_NH];
    for (int i = 0; i < POL_NH; i++) a += w[i] * h2[i];
    out[r] = a;
  }
}

void IRAM_ATTR echoIsr() {
  if (gpio_get_level((gpio_num_t)ECHO_PIN)) { echoRise = micros(); echoFall = 0; }
  else { echoFall = micros(); echoDone = true; }
}

void sonarTick(uint32_t nowMs) {                 // chamado a cada 20 ms; mede a cada 60 ms
  if (sonWait) {
    sonWait = false;
    float d = 999.0f;
    if (echoDone && echoFall > echoRise) {
      float cm = (echoFall - echoRise) * 0.01715f;
      if (cm <= 350.0f) d = max(cm, 2.0f);
    }
    if (d < 400.0f) sonLastValidMs = nowMs;
    sonH[sonI] = d; sonI = (sonI + 1) % 3;
    float a = sonH[0], b = sonH[1], c = sonH[2];   // mediana de 3 (tira leituras falsas)
    sonCm = max(min(a, b), min(max(a, b), c));
  }
  if (++sonPh >= 3) {
    sonPh = 0; echoDone = false; echoRise = 0; echoFall = 0;
    digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10); digitalWrite(TRIG_PIN, LOW);
    sonWait = true;
  }
}

void startPol() {                                // vai suavemente ate a pose inicial da marcha, depois liga a IA
  stopRun();
  if (!mpuOk) { lastErr = "IA precisa do IMU funcionando"; return; }
  float r[12]; for (int i = 0; i < 12; i++) r[i] = 90.0f;        // a IA comeca na pose neutra
  float md = 0;
  for (int j = 0; j < N; j++) { md = max(md, fabsf(r[j] - cur[j])); st[j] = cur[j]; tgt[j] = r[j]; }
  dur = (uint32_t)constrain(md * 14.0f, 300.0f, 2000.0f);
  t0 = millis(); moving = true; runState = 1; pendingPol = true;
}

void beginPol() {
  polPhase = 0; polMean = 0; polCv = 0; polCw = 0; polV = 0; polW = 0; polRest = 1.0f;
  for (int i = 0; i < 12; i++) polAct[i] = 0;
  moving = false; runState = 3; polOn = true; pendingPol = false;
}

void polTick() {
  if (!mpuOk || fabsf(pitch) > 40.0f || fabsf(roll) > 40.0f) { stopRun(); return; }   // seguranca
  uint32_t nowMs = millis();
  if ((polV != 0.0f || polW != 0.0f) && nowMs - polCmdMs > 1500) { polV = 0.0f; polW = 0.0f; }   // perdeu o celular: para
  float vT = polV, wT = polW;                                      // comando efetivo (joystick ou exploracao)
  yawDeg += wz * (PERIOD_MS / 1000.0f);
  statusCode = 0;
  if (stuckFlag) { vT = 0; wT = 0; exOn = false; statusCode = 4; stkT0 = 0; }
  else if (exOn) {
    polCmdMs = nowMs;
    bool nearB = sonCm < avoidCm;
    switch (exSt) {
      case EX_FWD:
        vT = exSpeed; wT = 0;
        if (nearB) { exSt = EX_STOP; exT0 = nowMs; }
        else if (nowMs - sonLastValidMs > 4000) { exOn = false; sonWarnMs = nowMs; vT = 0; }   // sonar mudo: nao anda no escuro
        break;
      case EX_STOP:
        vT = 0; wT = 0;
        if (nowMs - exT0 > 500) {
          if (exTries == 0) exDir = random(2) ? 1 : -1;            // se ainda bloqueado, continua girando para o mesmo lado
          exTarget = random(70, 141); exYaw0 = yawDeg; exSt = EX_TURN; exT0 = nowMs;
        }
        break;
      case EX_TURN:
        vT = 0; wT = 0.8f * exDir;
        if (fabsf(yawDeg - exYaw0) >= exTarget || nowMs - exT0 > 6000) { exSt = EX_CHECK; exT0 = nowMs; }
        break;
      case EX_CHECK:
        vT = 0; wT = 0;
        if (nowMs - exT0 > 400) {
          if (nearB) { exTries++; if (exTries >= 4) { exSt = EX_BACK; exTries = 0; } else exSt = EX_STOP; exT0 = nowMs; }
          else { exTries = 0; exSt = EX_FWD; }
        }
        break;
      case EX_BACK:
        vT = -0.7f; wT = 0;
        if (nowMs - exT0 > 2500) { exDir = -exDir; exSt = EX_STOP; exT0 = nowMs; }
        break;
    }
    statusCode = (exSt == EX_FWD) ? 1 : 2;
  }
  else if (avoidOn && vT > 0.0f && sonCm < avoidCm) { vT = 0.0f; statusCode = 3; }   // anti-colisao no modo manual
  if (statusCode == 0 && nowMs - sonWarnMs < 6000 && sonWarnMs != 0) statusCode = 5;
  float g = polGain * 0.01f;
  const float D2R = 0.0174533f;
  float sp = sinf(pitch * D2R), cp = cosf(pitch * D2R), sr = sinf(roll * D2R), cr = cosf(roll * D2R);
  float o[POL_NIN];
  o[0] = wx * D2R * 0.25f; o[1] = wy * D2R * 0.25f; o[2] = wz * D2R * 0.25f;   // giroscopio (rad/s)
  o[3] = -sp; o[4] = -cp * sr; o[5] = -cp * cr;                                // gravidade no referencial do robo
  o[6] = polCv; o[7] = polCw;
  o[8] = sinf(polPhase * 6.2831853f); o[9] = cosf(polPhase * 6.2831853f);
  for (int i = 0; i < 12; i++) o[10 + i] = polAct[i];
  float a[POL_NOUT]; polForward(o, a);
  float dmax = 2.0f * (PERIOD_MS / 1000.0f);                      // comando muda no maximo 2/s (igual ao treino)
  polCv += constrain(vT - polCv, -dmax, dmax);
  polCw += constrain(wT - polCw, -dmax, dmax);
  if (stuckOn && !stuckFlag) {                                     // detector de atolado
    bool act = (polRest < 0.05f) && (fabsf(polCv) > 0.25f || fabsf(polCw) > 0.25f);
    bool turning = fabsf(polCw) > 0.25f && fabsf(polCv) < 0.25f;
    if (!act) { stkT0 = 0; tiltMs = 0; }
    else {
      if (fabsf(pitch) > 20.0f || fabsf(roll) > 20.0f) { if (!tiltMs) tiltMs = nowMs; if (nowMs - tiltMs > 3000) stuckFlag = true; }
      else tiltMs = 0;
      if (stkT0 == 0 || fabsf(polCv - stkV) > 0.3f || fabsf(polCw - stkW) > 0.3f) {
        stkT0 = nowMs; stkD0 = sonCm; stkYaw0 = yawDeg; stkV = polCv; stkW = polCw;
      } else if (nowMs - stkT0 > (uint32_t)(stuckS * (turning ? 750.0f : 1000.0f))) {
        bool bad = false;
        if (turning) bad = fabsf(yawDeg - stkYaw0) < 20.0f;                       // mandou girar e nao girou
        else if (sonCm < 250.0f && stkD0 < 250.0f) bad = fabsf(sonCm - stkD0) < 4.0f;   // mandou andar e a distancia nao mudou
        if (bad) stuckFlag = true;
        stkT0 = nowMs; stkD0 = sonCm; stkYaw0 = yawDeg;
      }
    }
  }
  float m, aL, aR; mixCmd(polCv, polCw, m, aL, aR);
  polPhase += m * POL_RATE * polRate * (PERIOD_MS / 1000.0f) / (4.0f * POL_STEP_T);
  if (polPhase >= 1.0f) polPhase -= 1.0f;
  float ref[12]; refDegCmd(polPhase, aL, aR, ref);
  float sum = 0;
  for (int j = 0; j < 12; j++) {
    a[j] = constrain(a[j], -1.0f, 1.0f); polAct[j] = a[j]; sum += fabsf(a[j]);
    cur[j] = ref[j] + a[j] * ((j & 1) ? POL_ACT_SWING : POL_ACT_LIFT) * g;
  }
  polMean = sum / 12.0f;
  bool still = (vT == 0.0f && wT == 0.0f && fabsf(polCv) < 0.03f && fabsf(polCw) < 0.03f);   // parado?
  float dtS = PERIOD_MS / 1000.0f;
  if (still) {
    polRest = min(1.0f, polRest + dtS / 0.7f);                    // vai para a pose neutra em 0,7 s
    if (polRest >= 1.0f) { polPhase = 0; for (int i = 0; i < 12; i++) polAct[i] = 0; }   // proxima marcha recomeca do inicio
  } else {
    polRest = max(0.0f, polRest - dtS / 0.35f);                   // volta para a marcha em 0,35 s
  }
  if (polRest > 0.0f) for (int j = 0; j < 12; j++) cur[j] = (1.0f - polRest) * cur[j] + polRest * 90.0f;
  for (int j = 0; j < N; j++) apply(j);
}

// ---------- MPU6050 ----------
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

void mpuInit() {
  Wire.begin(8, 9);
  Wire.setClock(IMU_I2C_HZ);
  Wire.setTimeOut(10);          // nunca bloquear o ciclo se o sensor falhar
  const uint8_t addrs[2] = {0x68, 0x69};
  for (int a = 0; a < 2 && !mpuOk; a++) {
    mpuAddr = addrs[a];
    mpuOk = mpuWrite(0x6B, 0x01)      // acorda, relogio do giroscopio
         && mpuWrite(0x19, 0x00)      // divisor de taxa
         && mpuWrite(0x1A, 0x04)      // filtro digital ~20 Hz (reduz ruido de vibracao)
         && mpuWrite(0x1B, 0x08)      // giroscopio +-500 graus/s
         && mpuWrite(0x1C, 0x00);     // acelerometro +-2 g
  }
  delay(50);
}

bool mpuRead() {
  if (!mpuOk) return false;
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) { mpuFail++; return false; }
  if (Wire.requestFrom((int)mpuAddr, 14) != 14) { mpuFail++; return false; }
  int16_t v[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);
  }
  float s[3] = { v[0] / 16384.0f, v[1] / 16384.0f, v[2] / 16384.0f };   // g
  float g[3] = { v[4] / 65.5f, v[5] / 65.5f, v[6] / 65.5f };            // graus/s
  float ax = IMU_FWD_SG * s[IMU_FWD_AX];
  float ay = IMU_LFT_SG * s[IMU_LFT_AX];
  float az = IMU_UP_SG * s[IMU_UP_AX];
  gRx = IMU_FWD_SG * g[IMU_FWD_AX];
  gRy = IMU_LFT_SG * g[IMU_LFT_AX];
  gRz = IMU_UP_SG * g[IMU_UP_AX];

  uint32_t nowUs = micros();
  float dt = (nowUs - lastImuUs) * 1e-6f;
  lastImuUs = nowUs;
  if (dt <= 0.0f || dt > 0.1f) dt = PERIOD_MS / 1000.0f;

  float am = sqrtf(ax * ax + ay * ay + az * az);
  if (!imuInit) {                 // primeira leitura: parte da direcao medida
    if (am > 0.5f) { ux = ax / am; uy = ay / am; uz = az / am; imuInit = true; }
    return true;
  }

  // 1) giroscopio: gira o vetor "para cima" (du/dt = -w x u)
  float wxd = gRx - gbx, wyd = gRy - gby, wzd = gRz - gbz;      // graus/s
  float rx = wxd * 0.0174533f, ry = wyd * 0.0174533f, rz = wzd * 0.0174533f;
  float nux = ux - (ry * uz - rz * uy) * dt;
  float nuy = uy - (rz * ux - rx * uz) * dt;
  float nuz = uz - (rx * uy - ry * ux) * dt;
  ux = nux; uy = nuy; uz = nuz;

  // 2) acelerometro corrige devagar, e so confia quando |a| ~ 1 g (sem aceleracao do movimento)
  if (am > 0.3f) {
    float trust = 1.0f - fabsf(am - 1.0f) / 0.3f;
    if (trust > 0.0f) {
      float k = 0.03f * trust;
      ux += k * (ax / am - ux);
      uy += k * (ay / am - uy);
      uz += k * (az / am - uz);
    }
  }
  float nn = sqrtf(ux * ux + uy * uy + uz * uz);
  if (nn < 0.1f) { imuInit = false; return true; }
  ux /= nn; uy /= nn; uz /= nn;

  wx = wxd; wy = wyd; wz = wzd;
  pitchRaw = asinf(constrain(ux, -1.0f, 1.0f)) * 57.2958f;     // + = frente para cima
  rollRaw = atan2f(uy, uz) * 57.2958f;                         // + = lado esquerdo para cima
  pitch = pitchRaw - pitchOff;
  roll = rollRaw - rollOff;
  return true;
}

// Calibracao sem bloquear: espera 0,5 s, mede 1 s (50 ciclos) e so aceita se estiver parado
void calTick(bool ok) {
  if (!calActive) return;
  if (calWait > 0) { calWait--; return; }
  if (ok && imuInit) {
    calSp += pitchRaw; calSr += rollRaw; calSp2 += pitchRaw * pitchRaw; calSr2 += rollRaw * rollRaw;
    calGx += gRx; calGy += gRy; calGz += gRz;
    calGx2 += gRx * gRx; calGy2 += gRy * gRy; calGz2 += gRz * gRz;
    calN++;
  }
  if (++calCycles < 50) return;
  calActive = false;
  if (calN < 25) { calStatus = 2; return; }
  double n = calN;
  double mp = calSp / n, mr = calSr / n;
  double mgx = calGx / n, mgy = calGy / n, mgz = calGz / n;
  double vp = calSp2 / n - mp * mp, vr = calSr2 / n - mr * mr;
  double vgx = calGx2 / n - mgx * mgx, vgy = calGy2 / n - mgy * mgy, vgz = calGz2 / n - mgz * mgz;
  if (vp > 1.0 || vr > 1.0 || vgx > 4.0 || vgy > 4.0 || vgz > 4.0) { calStatus = 2; return; }  // mexendo
  pitchOff = (float)mp; rollOff = (float)mr;
  gbx = (float)mgx; gby = (float)mgy; gbz = (float)mgz;
  calStatus = 1; offDirty = true;
}

// ---------- Comandos ----------
void handleCmd(const Cmd& c) {
  switch (c.t) {
    case C_SET:
      stopRun();
      cur[c.i] = c.a; apply(c.i);
      break;
    case C_CENTER:
      stopRun(); moveCenter();
      break;
    case C_MOVE:
      stopRun(); moveLegs(c.pose, c.ms ? c.ms : tempoMs);
      break;
    case C_RUN:
      startRun(c.loop);
      if (runState != 0 && c.flag) { logN = 0; logT0 = millis(); logOn = true; logAuto = true; }
      break;
    case C_STOP:
      stopRun();
      break;
    case C_POL:
      if (c.flag) startPol(); else stopRun();
      break;
    case C_EXPL:
      if (c.flag) {
        if (!polOn) { startPol(); if (!pendingPol) break; }       // vai para a pose neutra e liga a IA
        exOn = true; exSt = EX_FWD; exTries = 0; stuckFlag = false; sonLastValidMs = millis(); stkT0 = 0;
      } else { exOn = false; polV = 0; polW = 0; }
      break;
    case C_CALIB:
      stopRun();
      calActive = true; calWait = 25; calCycles = 0; calN = 0;
      calSp = calSr = calSp2 = calSr2 = 0;
      calGx = calGy = calGz = calGx2 = calGy2 = calGz2 = 0;
      calStatus = 3;
      break;
    case C_LOG:
      if (c.flag) { logN = 0; logT0 = millis(); logOn = true; logAuto = false; }
      else logOn = false;
      break;
  }
}

// ---------- TAREFA DE CONTROLE (nucleo 1, ciclo fixo de 20 ms) ----------
void controlTask(void*) {
  TickType_t last = xTaskGetTickCount();
  uint32_t cnt = 0, acc = 0, mxw = 0, ov = 0;
  float avg = 0, mx = 0;

  for (;;) {
    uint32_t tA = micros();

    Cmd c;
    while (xQueueReceive(cmdQ, &c, 0) == pdTRUE) handleCmd(c);

    bool rd = mpuRead();
    calTick(rd);
    uint32_t now = millis();

    if (moving) {                                   // movimento simples / ida ao ponto de partida
      float f = (float)(now - t0) / dur;
      if (f >= 1) f = 1;
      float e = f * f * (3 - 2 * f);
      for (int i = 0; i < N; i++) cur[i] = st[i] + (tgt[i] - st[i]) * e;
      for (int i = 0; i < N; i++) apply(i);
      if (f >= 1) { moving = false; if (runState == 1) { if (pendingPol) beginPol(); else startTraj(); } }
    }
    if (runState == 2) trajTick(now);
    if (runState == 3) polTick();
    sonarTick(now);
    if (runState != 3) statusCode = 0;
    gRun = (runState != 0);
    gBusy = gRun || moving;

    int curStep = (runState == 2 && nk > 1) ? kStep[seg + 1] : 0;   // 1..n

    if (logOn && logN < LOGN) {
      LogS& s = logbuf[logN];
      s.t = now - logT0;
      for (int i = 0; i < N; i++) s.ang[i] = (int16_t)lroundf(cur[i] * 10.0f);
      s.p = (int16_t)lroundf(pitch * 10.0f);
      s.r = (int16_t)lroundf(roll * 10.0f);
      s.gx = (int16_t)lroundf(wx * 10.0f);
      s.gy = (int16_t)lroundf(wy * 10.0f);
      s.gz = (int16_t)lroundf(wz * 10.0f);
      s.step = (uint8_t)curStep;
      logN++;
      if (logN >= LOGN) logOn = false;
    }

    uint32_t dt = micros() - tA;
    acc += dt; if (dt > mxw) mxw = dt;
    if (dt > PERIOD_MS * 1000UL) ov++;
    cnt++;
    if (cnt % 50 == 0) { avg = acc / 50.0f; mx = (float)mxw; acc = 0; mxw = 0; }

    if ((cnt & 1) == 0 && xSemaphoreTake(mtx, 0) == pdTRUE) {   // nunca espera a web
      for (int i = 0; i < N; i++) snap.a[i] = cur[i];
      snap.ix = curStep > 0 ? curStep - 1 : 0; snap.n = nSteps; snap.run = (runState != 0); snap.mpu = mpuOk;
      snap.p = pitch; snap.r = roll; snap.avg = avg; snap.mx = mx; snap.ov = ov; snap.mf = mpuFail;
      snap.lg = logOn; snap.ln = logN; snap.cal = calStatus; snap.pol = polOn; snap.pa = polMean; snap.sd = sonCm; snap.ms = statusCode; snap.ex = exOn;
      xSemaphoreGive(mtx);
    }

    vTaskDelayUntil(&last, pdMS_TO_TICKS(PERIOD_MS));
  }
}

// ---------- Memoria (nucleo 0) ----------
void loadAll() {
  memset(&LG, 0, sizeof(LG));
  if (prefs.getBytesLength("legs") == sizeof(LG)) prefs.getBytes("legs", &LG, sizeof(LG));
  script = prefs.getString("script", "");
  tempoMs = prefs.getInt("t", 600);
  suav = prefs.getInt("s", 60);
  pausaMs = prefs.getInt("p", 0);
  pitchOff = prefs.getFloat("po", 0);
  rollOff = prefs.getFloat("ro", 0);
  gbx = prefs.getFloat("gx", 0);
  gby = prefs.getFloat("gy", 0);
  gbz = prefs.getFloat("gz", 0);
}

void flushFlash() {   // so com o robo parado
  if (legsDirty) {
    Legs tmp;
    xSemaphoreTake(mtx, portMAX_DELAY); tmp = LG; xSemaphoreGive(mtx);
    legsDirty = false;
    prefs.putBytes("legs", &tmp, sizeof(tmp));
  }
  if (cfgDirty) {
    cfgDirty = false;
    prefs.putInt("t", tempoMs); prefs.putInt("s", suav); prefs.putInt("p", pausaMs);
  }
  if (scriptDirty) {
    scriptDirty = false;
    prefs.putString("script", script);
  }
  if (offDirty) {
    offDirty = false;
    prefs.putFloat("po", pitchOff); prefs.putFloat("ro", rollOff);
    prefs.putFloat("gx", gbx); prefs.putFloat("gy", gby); prefs.putFloat("gz", gbz);
  }
}

// ---------- Leitura da sequencia (nucleo 0) ----------
bool perr(int n, const String& m) { lastErr = "Passo " + String(n) + ": " + m; return false; }

bool parseScript(const String& txt, Step* out, int& cnt, uint8_t used[][NPOSE]) {
  cnt = 0; lastErr = "";
  String clean = "";
  int pos = 0, L = txt.length();
  while (pos <= L) {                       // tira comentarios (#)
    int e = txt.indexOf('\n', pos); if (e < 0) e = L;
    String line = txt.substring(pos, e); pos = e + 1;
    int h = line.indexOf('#'); if (h >= 0) line = line.substring(0, h);
    clean += line + " ";
  }
  clean.replace(",", " "); clean.replace(";", " ");
  clean.replace("\r", " "); clean.replace("\t", " ");
  clean.toUpperCase();

  int p = 0, C = clean.length();
  while (p < C) {
    int q = clean.indexOf(' ', p); if (q < 0) q = C;
    String t = clean.substring(p, q); p = q + 1;
    if (!t.length()) continue;
    int n = cnt + 1;
    if (cnt >= MAXST) return perr(n, "limite de 80 passos");

    Step s; for (int k = 0; k < NL; k++) s.pose[k] = -1;
    s.ms = 0;
    int at = t.indexOf('@');
    if (at >= 0) { s.ms = constrain(t.substring(at + 1).toInt(), 50, 20000); t = t.substring(0, at); }

    int a = 0, T = t.length();
    while (a <= T) {                       // separa por "+"
      int b = t.indexOf('+', a); if (b < 0) b = T;
      String m = t.substring(a, b); a = b + 1;
      if (m.length() < 2) return perr(n, "movimento invalido: " + t);
      int leg = m[0] - 'A';
      int num = m.substring(1).toInt();
      if (leg < 0 || leg >= NL || num < 1 || num > NPOSE) return perr(n, "use A1 ate F10 (" + m + ")");
      if (s.pose[leg] >= 0) return perr(n, "perna repetida no passo (" + m + ")");
      if (!used[leg][num - 1]) return perr(n, m + " nao esta gravado");
      s.pose[leg] = num - 1;
    }
    out[cnt++] = s;
  }
  if (cnt == 0) { lastErr = "Sequencia vazia"; return false; }
  return true;
}

// ---------- Web ----------
const char PAGE[] PROGMEM = R"rawliteral(
<!doctype html><html><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>Hexabot</title>
<style>
body{font-family:sans-serif;background:#111;color:#eee;margin:8px}
.c{background:#222;border-radius:8px;padding:8px;margin:8px auto;max-width:520px}
input[type=range]{width:100%}
button,select{padding:9px;margin:2px;border-radius:6px;border:0;background:#357;color:#fff}
.rec{background:#c0392b}.go{background:#27ae60}.lp{background:#7d5fd6}.sp{background:#e74c3c}
.r{display:flex;align-items:center;gap:6px}.r span{width:60px;font-size:13px}
.r b{width:34px;text-align:right}
textarea{width:100%;box-sizing:border-box;background:#000;color:#8f8;font-family:monospace;font-size:15px}
small{color:#aaa}
</style></head><body>
<h3>Hexabot 6x2</h3>
<div class=c><span id=imu>IMU: -</span><br><small id=cal></small><br>
<button onclick="g('/cal')">Zerar IMU</button> <small>(robo parado, no chao, pose Centro)</small><br>
<small>Teste: levante a frente (A/D) = pitch +. Levante o lado A-B-C = roll +.</small></div>
<div class=c id=cyc>Ciclo: -</div>
<div class=c><b>IA (rede neural)</b> <span id=iast>-</span><br>
<button class=go onclick="pc(1)">IA LIGAR</button><button class=sp onclick="pc(0)">IA DESLIGAR</button><br>
<div id=joy style="width:240px;height:240px;margin:10px auto;border-radius:50%;background:#333;border:2px solid #666;position:relative;touch-action:none;user-select:none">
<div id=kn style="width:70px;height:70px;border-radius:50%;background:#27ae60;position:absolute;left:85px;top:85px;pointer-events:none"></div></div>
<div style="text-align:center"><small id=jv>cima = frente | baixo = tras | lados = giro</small></div>
<div>GANHO <b id=pgl>50</b>% <small>(100% = levantar +-25, balanco +-10 graus)</small><input type=range id=pg min=0 max=100 step=5 value=50 onchange="pc()"></div>
<div>RITMO <b id=prl>1.0</b>x <small>(mais velocidade; 1.0 = treino)</small><input type=range id=pr min=0.8 max=1.6 step=0.1 value=1.0 onchange="pc()"></div></div>
<div class=c><b>Sonar HC-SR04 / Exploracao</b> <span id=sod>-</span><br>
<button class=go onclick="ex(1)">EXPLORAR</button><button class=sp onclick="ex(0)">PARAR EXPLORAR</button><button onclick="g('/ex?clr=1')">Liberar atolado</button><br>
<b id=exst>-</b><br>
<label><input type=checkbox id=ea checked onchange="exc()"> anti-colisao de frente</label><br>
<label><input type=checkbox id=es checked onchange="exc()"> parar se atolado</label><br>
<div>DESVIAR a <b id=edl>25</b> cm<input type=range id=ed min=10 max=60 step=5 value=25 onchange="exc()"></div>
<div>VELOCIDADE ao explorar <b id=evl>70</b>%<input type=range id=ev min=30 max=100 step=5 value=70 onchange="exc()"></div>
<div>ATOLADO apos <b id=etl>8</b> s sem progresso<input type=range id=et min=4 max=20 step=1 value=8 onchange="exc()"></div>
<small>Sonar na frente, entre A e D. Sem eco por 4 s a exploracao para.</small></div>
<div class=c>
<div>TEMPO <b id=tl>600</b> ms por passo<input type=range id=tm min=100 max=3000 step=50 value=600 oninput="cf()" onchange="cf(1)"></div>
<div>FLUIDEZ <b id=sl>60</b>% <small>(0 = para em cada pose, 100 = continuo)</small><input type=range id=su min=0 max=100 value=60 oninput="cf()" onchange="cf(1)"></div>
<div>PAUSA <b id=pl>0</b> ms <small>(0 = continuo)</small><input type=range id=pa min=0 max=1000 step=10 value=0 oninput="cf()" onchange="cf(1)"></div>
<small>Tempo, fluidez e pausa valem a partir do proximo PLAY.</small>
</div>
<div class=c><b>Todas as pernas</b> movimento <select id=qa></select>
<button class=rec onclick="g('/lsaveall?n='+$('qa').value)">Gravar todas</button>
<button class=go onclick="g('/lloadall?n='+$('qa').value)">Ir todas</button>
<button onclick="g('/center')">Centro</button></div>
<div id=legs></div>
<div class=c><b>Sequencia</b><br>
<small>A1 A2 B1 = um por vez | A1+C1+E1 = juntos | A1@300 = tempo do passo | # comentario</small>
<textarea id=tx rows=8></textarea>
<button onclick="run(0,0)">Validar/Salvar</button><button class=go onclick="run(0,1)">PLAY 1x</button><button class=lp onclick="run(1,1)">LOOP</button><button class=sp onclick="g('/stop')">PARAR</button>
<div id=st>-</div></div>
<div class=c><b>Log de angulos</b> <small>(ate 30 s a 50 Hz)</small><br>
<button class=rec onclick="g('/log?on=1')">Iniciar</button><button onclick="g('/log?on=0')">Parar</button>
<a href="/log.csv"><button class=go>Baixar log</button></a><a href="/poses.csv"><button class=go>Baixar poses</button></a><br>
<label><input type=checkbox id=al> gravar automatico no PLAY/LOOP</label>
<div id=lg>-</div></div>
<script>
const $=i=>document.getElementById(i);let drag=0,busy=0;
const LT='ABCDEF';
function g(p){return fetch(p).then(r=>r.json()).then(u).catch(()=>{})}
function opts(m){let o='';for(let j=0;j<10;j++)o+='<option value='+j+'>'+(j+1)+(m&&m[j]=='1'?' *':'')+'</option>';return o}
function u(s){if(!s||!s.a)return;
 if(!drag)for(let i=0;i<12;i++){$('s'+i).value=s.a[i];$('v'+i).textContent=Math.round(s.a[i])}
 for(let l=0;l<6;l++){const e=$('q'+l);if(e.dataset.k!=s.u[l]){const v=e.value||0;e.innerHTML=opts(s.u[l]);e.value=v;e.dataset.k=s.u[l]}}
 $('st').textContent=(s.run?'Rodando passo '+(s.ix+1)+'/'+s.n:'Parado')+(s.e?'  ERRO: '+s.e:'');
 $('imu').textContent=s.p===null?'IMU: nao encontrado':'IMU pitch '+s.p.toFixed(1)+'  roll '+s.r.toFixed(1)+'  | falhas de leitura: '+s.mf;
 $('cal').textContent=['Calibracao: nao feita','Calibracao: OK','Calibracao: FALHOU (robo mexendo, usando zero salvo)','Calibracao: medindo...'][s.cal||0];
 $('cyc').textContent='Ciclo: media '+(s.av/1000).toFixed(2)+' ms | max '+(s.mx/1000).toFixed(2)+' ms de 20 ms | atrasos: '+s.ov;
 $('lg').textContent=(s.lg?'Gravando ':'Parado ')+s.ln+'/'+s.lm+' amostras';$('iast').textContent=s.pol?('LIGADA | correcao media '+s.pa):'desligada';
 $('sod').textContent=s.sd===null?'distancia: sem eco (>3 m)':'distancia: '+s.sd+' cm';
 $('exst').textContent=['Manual','Explorando: andando','Explorando: desviando','Frente bloqueada (obstaculo)','ATOLADO: parado por seguranca (toque em Liberar atolado)','Sonar sem eco: exploracao parada'][s.ms||0]}
function ex(on){return g('/ex?on='+on+exq())}
function exq(){$('edl').textContent=$('ed').value;$('evl').textContent=$('ev').value;$('etl').textContent=$('et').value;
 return '&a='+($('ea').checked?1:0)+'&k='+($('es').checked?1:0)+'&d='+$('ed').value+'&v='+$('ev').value+'&t='+$('et').value}
function exc(){return g('/ex?'+exq().slice(1))}
function mv(i,v,f){$('v'+i).textContent=v;
 if(f||!busy){busy=1;fetch('/set?i='+i+'&a='+v).finally(()=>setTimeout(()=>busy=0,40))}}
function pc(on){$('pgl').textContent=$('pg').value;$('prl').textContent=$('pr').value;
 return g('/pol?g='+$('pg').value+'&r='+$('pr').value+(on===undefined?'':'&on='+on))}
let jx=0,jy=0,jd=0,jt=0;
function jsend(){fetch('/pol?v='+(-jy).toFixed(2)+'&w='+(-jx).toFixed(2)).catch(()=>{})}
function jmove(e){if(!jd)return;const r=$('joy').getBoundingClientRect(),R=r.width/2;
 let x=(e.clientX-r.left-R)/(R-35),y=(e.clientY-r.top-R)/(R-35);const l=Math.hypot(x,y);if(l>1){x/=l;y/=l}
 if(Math.hypot(x,y)<0.12){x=0;y=0}jx=x;jy=y;
 $('kn').style.left=(R-35+x*(R-35))+'px';$('kn').style.top=(R-35+y*(R-35))+'px';
 $('jv').textContent='frente '+(-y).toFixed(2)+' | giro '+(-x).toFixed(2)+' (+ = esquerda)'}
function jend(){jd=0;jx=0;jy=0;$('kn').style.left=(120-35)+'px';$('kn').style.top=(120-35)+'px';
 $('jv').textContent='parado';jsend();setTimeout(jsend,150)}
$('joy').addEventListener('pointerdown',e=>{jd=1;$('joy').setPointerCapture(e.pointerId);jmove(e)});
$('joy').addEventListener('pointermove',jmove);
$('joy').addEventListener('pointerup',jend);$('joy').addEventListener('pointercancel',jend);
setInterval(()=>{if(jd)jsend()},120);
function lc(op,l){g('/'+op+'?leg='+l+'&n='+$('q'+l).value)}
function cf(save){$('tl').textContent=$('tm').value;$('sl').textContent=$('su').value;$('pl').textContent=$('pa').value;
 fetch('/cfg?t='+$('tm').value+'&s='+$('su').value+'&p='+$('pa').value+(save?'&save=1':''))}
function run(loop,go){fetch('/run?loop='+loop+'&go='+go+'&lg='+($('al').checked?1:0),{method:'POST',headers:{'Content-Type':'text/plain'},body:$('tx').value}).then(r=>r.json()).then(u)}
let h='';
for(let l=0;l<6;l++){const L=LT[l];
 h+='<div class=c><b>Perna '+L+'</b> movimento <select id=q'+l+'></select><button class=rec onclick="lc(\'lsave\','+l+')">Gravar</button><button class=go onclick="lc(\'lload\','+l+')">Ir</button><button onclick="lc(\'ldel\','+l+')">Apagar</button>';
 const nm=['pe (sobe/desce)','perna (frente/tras)'];
 for(let j=0;j<2;j++){const i=l*2+j;h+='<div class=r><span>motor '+(j+1)+'</span><input type=range id=s'+i+' min=0 max=180 value=90 oninput="mv('+i+',this.value)" onchange="mv('+i+',this.value,1)" onpointerdown="drag=1" onpointerup="drag=0" onpointercancel="drag=0"><b id=v'+i+'>90</b></div>'}
 h+='</div>'}
$('legs').innerHTML=h;$('qa').innerHTML=opts('');
fetch('/cfg').then(r=>r.json()).then(c=>{$('tm').value=c.t;$('su').value=c.s;$('pa').value=c.p;cf()});
fetch('/script').then(r=>r.text()).then(t=>{$('tx').value=t||'# marcha tripe (D e F deslocados um passo)\nA1+B1+C1+D4+E1+F4\nA2+B2+C2+D1+E2+F1\nA3+B3+C3+D2+E3+F2\nA4+B4+C4+D3+E4+F3\n'});
g('/state');setInterval(()=>g('/state'),1000);
</script></body></html>
)rawliteral";

void sendState() {
  Snap s;
  uint8_t used[NL][NPOSE];
  xSemaphoreTake(mtx, portMAX_DELAY);
  s = snap;
  memcpy(used, LG.used, sizeof(used));
  xSemaphoreGive(mtx);

  String j = "{\"a\":[";
  for (int i = 0; i < N; i++) { j += String(s.a[i], 1); if (i < N - 1) j += ","; }
  j += "],\"u\":[";
  for (int l = 0; l < NL; l++) {
    j += "\"";
    for (int k = 0; k < NPOSE; k++) j += used[l][k] ? "1" : "0";
    j += "\""; if (l < NL - 1) j += ",";
  }
  String e = lastErr; e.replace("\"", "'");
  j += "],\"run\":" + String(s.run ? 1 : 0) + ",\"ix\":" + String(s.ix) + ",\"n\":" + String(s.n);
  j += ",\"e\":\"" + e + "\"";
  j += ",\"p\":" + (s.mpu ? String(s.p, 1) : String("null"));
  j += ",\"r\":" + (s.mpu ? String(s.r, 1) : String("null"));
  j += ",\"mf\":" + String(s.mf);
  j += ",\"av\":" + String(s.avg, 0) + ",\"mx\":" + String(s.mx, 0) + ",\"ov\":" + String(s.ov);
  j += ",\"lg\":" + String(s.lg ? 1 : 0) + ",\"ln\":" + String(s.ln) + ",\"lm\":" + String(LOGN);
  j += ",\"pol\":" + String(s.pol ? 1 : 0) + ",\"pa\":" + String(s.pa, 2);
  j += ",\"sd\":" + (s.sd < 350.0f ? String(s.sd, 0) : String("null")) + ",\"ms\":" + String(s.ms) + ",\"ex\":" + String(s.ex ? 1 : 0);
  j += ",\"cal\":" + String(s.cal) + "}";
  server.send(200, "application/json", j);
}

int argN() { return constrain(server.arg("n").toInt(), 0, NPOSE - 1); }
int argLeg() { return constrain(server.arg("leg").toInt(), 0, NL - 1); }

void waitStopped() {
  Cmd c; memset(&c, 0, sizeof(c)); c.t = C_STOP; sendCmd(c);
  for (int k = 0; k < 20 && gRun; k++) vTaskDelay(pdMS_TO_TICKS(10));
}

void setupRoutes() {
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/state", sendState);

  server.on("/cfg", []() {
    if (server.hasArg("t")) tempoMs = constrain(server.arg("t").toInt(), 50, 10000);
    if (server.hasArg("s")) suav = constrain(server.arg("s").toInt(), 0, 100);
    if (server.hasArg("p")) pausaMs = constrain(server.arg("p").toInt(), 0, 10000);
    if (server.hasArg("save")) cfgDirty = true;
    server.send(200, "application/json",
      "{\"t\":" + String(tempoMs) + ",\"s\":" + String(suav) + ",\"p\":" + String(pausaMs) + "}");
  });

  server.on("/set", []() {
    Cmd c; memset(&c, 0, sizeof(c));
    c.t = C_SET;
    c.i = constrain(server.arg("i").toInt(), 0, N - 1);
    c.a = constrain(server.arg("a").toFloat(), 0, 180);
    sendCmd(c);
    server.send(200, "text/plain", "ok");
  });

  server.on("/center", []() {
    Cmd c; memset(&c, 0, sizeof(c)); c.t = C_CENTER; sendCmd(c);
    sendState();
  });

  server.on("/lsave", []() {
    int l = argLeg(), n = argN();
    xSemaphoreTake(mtx, portMAX_DELAY);
    for (int j = 0; j < 2; j++) LG.a[l][n][j] = (uint8_t)lroundf(snap.a[l * 2 + j]);
    LG.used[l][n] = 1;
    xSemaphoreGive(mtx);
    legsDirty = true; sendState();
  });

  server.on("/lload", []() {
    int l = argLeg(), n = argN();
    bool ok;
    xSemaphoreTake(mtx, portMAX_DELAY); ok = LG.used[l][n]; xSemaphoreGive(mtx);
    if (ok) {
      Cmd c; memset(&c, 0, sizeof(c)); c.t = C_MOVE;
      for (int k = 0; k < NL; k++) c.pose[k] = -1;
      c.pose[l] = n; sendCmd(c);
    }
    sendState();
  });

  server.on("/ldel", []() {
    xSemaphoreTake(mtx, portMAX_DELAY); LG.used[argLeg()][argN()] = 0; xSemaphoreGive(mtx);
    legsDirty = true; sendState();
  });

  server.on("/lsaveall", []() {
    int n = argN();
    xSemaphoreTake(mtx, portMAX_DELAY);
    for (int l = 0; l < NL; l++) {
      for (int j = 0; j < 2; j++) LG.a[l][n][j] = (uint8_t)lroundf(snap.a[l * 2 + j]);
      LG.used[l][n] = 1;
    }
    xSemaphoreGive(mtx);
    legsDirty = true; sendState();
  });

  server.on("/lloadall", []() {
    int n = argN();
    Cmd c; memset(&c, 0, sizeof(c)); c.t = C_MOVE;
    xSemaphoreTake(mtx, portMAX_DELAY);
    for (int l = 0; l < NL; l++) c.pose[l] = LG.used[l][n] ? n : -1;
    xSemaphoreGive(mtx);
    sendCmd(c);
    sendState();
  });

  server.on("/script", []() { server.send(200, "text/plain", script); });

  server.on("/run", HTTP_POST, []() {
    String txt = server.arg("plain");
    if (txt.length() > SCRIPT_MAX) { lastErr = "Texto grande demais (max 1500)"; sendState(); return; }
    script = txt; scriptDirty = true;

    uint8_t used[NL][NPOSE];
    xSemaphoreTake(mtx, portMAX_DELAY); memcpy(used, LG.used, sizeof(used)); xSemaphoreGive(mtx);

    static Step tmp[MAXST];
    int cnt = 0;
    bool ok = parseScript(script, tmp, cnt, used);

    waitStopped();
    if (ok) {
      xSemaphoreTake(mtx, portMAX_DELAY);
      memcpy(steps, tmp, sizeof(Step) * cnt);
      nSteps = cnt;
      xSemaphoreGive(mtx);
      if (server.arg("go") == "1") {
        Cmd c; memset(&c, 0, sizeof(c)); c.t = C_RUN;
        c.loop = (server.arg("loop") == "1");
        c.flag = (server.arg("lg") == "1");
        sendCmd(c);
      }
    }
    sendState();
  });

  server.on("/stop", []() {
    Cmd c; memset(&c, 0, sizeof(c)); c.t = C_STOP; sendCmd(c);
    sendState();
  });

  server.on("/ex", []() {
    if (server.hasArg("a")) avoidOn = (server.arg("a") == "1");
    if (server.hasArg("k")) stuckOn = (server.arg("k") == "1");
    if (server.hasArg("d")) avoidCm = constrain(server.arg("d").toFloat(), 10.0f, 80.0f);
    if (server.hasArg("v")) exSpeed = constrain(server.arg("v").toFloat(), 30.0f, 100.0f) * 0.01f;
    if (server.hasArg("t")) stuckS = constrain(server.arg("t").toFloat(), 4.0f, 20.0f);
    if (server.hasArg("clr")) { stuckFlag = false; stkT0 = 0; }
    if (server.hasArg("on")) {
      Cmd c; memset(&c, 0, sizeof(c)); c.t = C_EXPL; c.flag = (server.arg("on") == "1"); sendCmd(c);
    }
    sendState();
  });

  server.on("/pol", []() {
    if (exOn && ((server.hasArg("v") && fabsf(server.arg("v").toFloat()) > 0.05f) || (server.hasArg("w") && fabsf(server.arg("w").toFloat()) > 0.05f))) exOn = false;   // mexeu no joystick: cancela explorar
    if (server.hasArg("v")) { polV = constrain(server.arg("v").toFloat(), -1.0f, 1.0f); polCmdMs = millis(); }
    if (server.hasArg("w")) { polW = constrain(server.arg("w").toFloat(), -1.0f, 1.0f); polCmdMs = millis(); }
    if (server.hasArg("r")) polRate = constrain(server.arg("r").toFloat(), 0.8f, 1.6f);
    if (server.hasArg("g")) polGain = constrain(server.arg("g").toFloat(), 0.0f, 100.0f);
    if (server.hasArg("on")) {
      Cmd c; memset(&c, 0, sizeof(c)); c.t = C_POL; c.flag = (server.arg("on") == "1"); sendCmd(c);
    }
    sendState();
  });

  server.on("/cal", []() {
    Cmd c; memset(&c, 0, sizeof(c)); c.t = C_CALIB; sendCmd(c);
    sendState();
  });

  server.on("/poses.csv", []() {
    Legs tmp;
    xSemaphoreTake(mtx, portMAX_DELAY); tmp = LG; xSemaphoreGive(mtx);
    server.sendHeader("Content-Disposition", "attachment; filename=hexabot_poses.csv");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/csv", "");
    server.sendContent("perna,movimento,motor1,motor2\n");
    String buf = "";
    for (int l = 0; l < NL; l++)
      for (int k = 0; k < NPOSE; k++)
        if (tmp.used[l][k])
          buf += String((char)('A' + l)) + "," + String(k + 1) + "," +
                 String(tmp.a[l][k][0]) + "," + String(tmp.a[l][k][1]) + "\n";
    if (buf.length()) server.sendContent(buf);
    server.sendContent("");
  });

  server.on("/log", []() {
    Cmd c; memset(&c, 0, sizeof(c)); c.t = C_LOG; c.flag = (server.arg("on") == "1");
    sendCmd(c);
    sendState();
  });

  server.on("/log.csv", []() {
    if (logOn) { server.send(409, "text/plain", "Pare o log antes de baixar"); return; }
    int n = logN;
    server.sendHeader("Content-Disposition", "attachment; filename=hexabot_log.csv");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/csv", "");
    server.sendContent("t_ms,step,A_m1,A_m2,B_m1,B_m2,C_m1,C_m2,D_m1,D_m2,E_m1,E_m2,F_m1,F_m2,pitch,roll,gx,gy,gz\n");
    String buf = "";
    for (int k = 0; k < n; k++) {
      const LogS& s = logbuf[k];
      buf += String(s.t) + "," + String(s.step);
      for (int j = 0; j < N; j++) buf += "," + String(s.ang[j] / 10.0f, 1);
      buf += "," + String(s.p / 10.0f, 1) + "," + String(s.r / 10.0f, 1);
      buf += "," + String(s.gx / 10.0f, 1) + "," + String(s.gy / 10.0f, 1) + "," + String(s.gz / 10.0f, 1) + "\n";
      if ((k & 15) == 15) { server.sendContent(buf); buf = ""; }
    }
    if (buf.length()) server.sendContent(buf);
    server.sendContent("");
  });
}

// ---------- TAREFA WEB (nucleo 0) ----------
void webTask(void*) {
  for (;;) {
    server.handleClient();
    if (!gBusy) flushFlash();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ---------- Setup / Loop ----------
void setup() {
  Serial.begin(115200);
  prefs.begin("hexa6", false);
  loadAll();

  mtx = xSemaphoreCreateMutex();
  cmdQ = xQueueCreate(32, sizeof(Cmd));
  memset(&snap, 0, sizeof(snap));

  WiFi.mode(WIFI_AP);          // 1) Wi-Fi antes dos servos
  WiFi.softAP("Hexabot", "12345678");
  WiFi.setTxPower(WIFI_POWER_13dBm);
  delay(500);
  setupRoutes();
  server.begin();
  Serial.println(WiFi.softAPIP());

  pinMode(TRIG_PIN, OUTPUT); digitalWrite(TRIG_PIN, LOW); pinMode(ECHO_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ECHO_PIN), echoIsr, CHANGE);
  mpuInit();
  { float r[POL_NOUT]; polForward(POL_TEST_OBS, r); float e = 0;   // auto-teste da rede
    for (int i = 0; i < POL_NOUT; i++) e = max(e, fabsf(r[i] - POL_TEST_ACT[i]));
    Serial.printf("IA auto-teste: erro maximo %.6f (deve ser < 0.001)\n", e); }
  initServoHW();               // 2) servos um por vez
  for (int i = 0; i < N; i++) snap.a[i] = cur[i];
  snap.mpu = mpuOk;
  delay(500);                  // pernas assentam na pose neutra antes de calibrar

  // 3) tarefas: controle no nucleo 1 (prioridade alta), web no nucleo 0
  xTaskCreatePinnedToCore(controlTask, "controle", 8192, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(webTask, "web", 10240, NULL, 1, NULL, 0);

  Cmd c; memset(&c, 0, sizeof(c)); c.t = C_CALIB; sendCmd(c);   // zera o IMU ao ligar
}

void loop() {
  vTaskDelete(NULL);           // o trabalho todo esta nas duas tarefas
}
