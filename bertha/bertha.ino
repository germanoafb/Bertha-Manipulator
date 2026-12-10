/*
  =====================================================================
   BERTHA - MANIPULADOR ROBOTICO AUTONOMO (estilo MeArm, 3 GDL + garra)
  =====================================================================
   Placa ..........: Arduino Uno R3
   Atuadores ......: 4 servos (base, ombro, cotovelo, garra)
   Alimentacao ....: servos em fonte externa 5 V / 5 A; Arduino via USB
                     (GND da fonte ligado ao GND do Arduino!)

   TAREFA: pegar um objeto na posicao ORIGEM (base virada a esquerda)
           e solta-lo na posicao DESTINO (base virada a direita).

   CICLO AUTONOMO
     Inicio : comando de partida (botao no pino 2 ou "S" no Serial)
              com o braco em HOME.
     Fim    : objeto solto no DESTINO e braco de volta em HOME.
              Mensagem "FIM DO CICLO" + LED volta a piscar devagar.

   MAQUINA DE ESTADOS
     OCIOSO --(gatilho)--> EXECUTANDO --(10 etapas ok)--> OCIOSO
        ^                      |
        |                (botao pino 3 / qualquer tecla no Serial)
        |                      v
        +------(comando R)-- EMERGENCIA

   Digite AJUDA no Monitor Serial (115200 baud, "Nova linha").
  =====================================================================
*/

#include <Servo.h>
#include <EEPROM.h>
#include <math.h>
#include <string.h>
#include <ctype.h>
#include <stdlib.h>
#include <avr/pgmspace.h>

// =====================================================================
// 1. PINOS
// =====================================================================
#define PINO_BASE      9
#define PINO_ESQUERDO  10   // servo esquerdo -> OMBRO (haste principal)
#define PINO_DIREITO   11   // servo direito  -> COTOVELO (antebraco)
#define PINO_GARRA     6
#define PINO_INICIAR   2    // botao/jumper para GND = inicia o ciclo
#define PINO_EMERG     3    // botao/jumper para GND = parada de emergencia
#define PINO_LED       13   // LED de estado (o da propria placa)

enum { J_BASE = 0, J_ESQ, J_DIR, J_GARRA, NJ };

// =====================================================================
// 2. SEGURANCA: LIMITES DE CADA SERVO E VELOCIDADE MAXIMA
//    Nenhum comando passa destes valores (protege a estrutura de MDF).
// =====================================================================
const float LIM_MIN[NJ] = {  0,  60,  70,  35 };
const float LIM_MAX[NJ] = {150, 125, 135, 115 };
const float VEL_MAX     = 90.0;   // graus/s (limite de qualquer junta)
const uint16_t PAUSA_ETAPA = 200; // ms entre etapas

// =====================================================================
// 3. POSICOES CALIBRADAS (vindas do codigo anterior do grupo)
// =====================================================================
const uint8_t BASE_FRENTE   = 75;   // HOME
const uint8_t BASE_ESQUERDA = 5;    // ORIGEM do objeto
const uint8_t BASE_DIREITA  = 145;  // DESTINO do objeto

const uint8_t GARRA_ABERTA  = 40;
const uint8_t GARRA_FECHADA = 110;

const uint8_t ESQ_INICIAL = 90,  DIR_INICIAL = 90;   // braco "em pe"
const uint8_t ESQ_AVANCO  = 112, DIR_AVANCO  = 122;  // desce ate o objeto
const uint8_t ESQ_ALTO    = 70,  DIR_ALTO    = 80;   // levantado
const uint8_t ESQ_RECUO   = 88,  DIR_RECUO   = 98;   // recolhido p/ girar

// =====================================================================
// 4. MODELO CINEMATICO (dimensoes em cm) - ver README
// =====================================================================
const float D1 = 10.0;  // altura do eixo do ombro em relacao a mesa  [CALIBRAR]
const float L2 = 8.5;   // ombro -> cotovelo (haste principal esquerda)
const float L3 = 8.5;   // cotovelo -> punho (haste inferior do antebraco)
const float L4 = 4.0;   // punho -> ponta da garra (21 - 8.5 - 8.5)   [CALIBRAR]

// Relacao angulo do servo (graus) -> angulo da junta (graus)
//   theta1 = S1*(servoBase - BASE_REF)
//   theta2 = TH2_REF + S2*(servoEsq - ESQ_REF)      (elevacao do braco)
//   phi3   = PHI3_REF + S3*(servoDir - DIR_REF)     (inclinacao do antebraco)
//   theta3 = phi3 - theta2                           (angulo relativo DH)
const float BASE_REF = BASE_FRENTE, S1 = -1.0;  // aumentar servo -> gira p/ direita
const float ESQ_REF  = 90.0, TH2_REF  = 90.0, S2 = -1.0;  // 90 = braco vertical
const float DIR_REF  = 90.0, PHI3_REF = 0.0,  S3 = -1.0;  // 90 = antebraco horizontal [CALIBRAR]

// =====================================================================
// 5. PROGRAMA DA TAREFA (editavel por teach-in e salvo na EEPROM)
// =====================================================================
enum { LADO_HOME = 0, LADO_ORIGEM, LADO_DESTINO };

struct Etapa {
  uint8_t lado;     // define o angulo da base (HOME/ORIGEM/DESTINO)
  uint8_t esq;      // servo do ombro
  uint8_t dir;      // servo do cotovelo
  uint8_t garra;    // servo da garra
  uint16_t tempo;   // duracao do movimento (ms)
};

#define N_ETAPAS 10
#define MAGICO   0xB3A2

struct Programa {
  uint16_t magico;
  uint8_t base[3];          // angulo da base para HOME, ORIGEM, DESTINO
  Etapa etapa[N_ETAPAS];
  uint8_t soma;             // checksum
};

Programa prog;

const char NM0[] PROGMEM = "HOME_INICIO";
const char NM1[] PROGMEM = "IR_ORIGEM";
const char NM2[] PROGMEM = "DESCER_ORIGEM";
const char NM3[] PROGMEM = "FECHAR_GARRA";
const char NM4[] PROGMEM = "LEVANTAR";
const char NM5[] PROGMEM = "TRANSPORTAR";
const char NM6[] PROGMEM = "DESCER_DESTINO";
const char NM7[] PROGMEM = "ABRIR_GARRA";
const char NM8[] PROGMEM = "AFASTAR";
const char NM9[] PROGMEM = "HOME_FIM";
const char* const NOMES[N_ETAPAS] PROGMEM = {NM0, NM1, NM2, NM3, NM4, NM5, NM6, NM7, NM8, NM9};

void carregarPadrao() {
  prog.magico = MAGICO;
  prog.base[LADO_HOME]    = BASE_FRENTE;
  prog.base[LADO_ORIGEM]  = BASE_ESQUERDA;
  prog.base[LADO_DESTINO] = BASE_DIREITA;
  const Etapa p[N_ETAPAS] = {
    {LADO_HOME,    ESQ_INICIAL, DIR_INICIAL, GARRA_ABERTA,  1500}, // 0
    {LADO_ORIGEM,  ESQ_RECUO,   DIR_RECUO,   GARRA_ABERTA,  1600}, // 1
    {LADO_ORIGEM,  ESQ_AVANCO,  DIR_AVANCO,  GARRA_ABERTA,  1000}, // 2
    {LADO_ORIGEM,  ESQ_AVANCO,  DIR_AVANCO,  GARRA_FECHADA,  900}, // 3
    {LADO_ORIGEM,  ESQ_ALTO,    DIR_ALTO,    GARRA_FECHADA, 1100}, // 4
    {LADO_DESTINO, ESQ_ALTO,    DIR_ALTO,    GARRA_FECHADA, 1800}, // 5
    {LADO_DESTINO, ESQ_AVANCO,  DIR_AVANCO,  GARRA_FECHADA, 1000}, // 6
    {LADO_DESTINO, ESQ_AVANCO,  DIR_AVANCO,  GARRA_ABERTA,   900}, // 7
    {LADO_DESTINO, ESQ_ALTO,    DIR_ALTO,    GARRA_ABERTA,  1000}, // 8
    {LADO_HOME,    ESQ_INICIAL, DIR_INICIAL, GARRA_ABERTA,  1800}, // 9
  };
  memcpy(prog.etapa, p, sizeof(p));
}

// =====================================================================
// 6. VARIAVEIS GLOBAIS
// =====================================================================
Servo servos[NJ];
const uint8_t PINOS[NJ] = {PINO_BASE, PINO_ESQUERDO, PINO_DIREITO, PINO_GARRA};

enum Estado { OCIOSO, EXECUTANDO, EMERGENCIA };
Estado estado = OCIOSO;

float atual[NJ];                 // angulo atual comandado de cada servo
uint16_t ciclosOk = 0, ciclosAbortados = 0;
uint16_t numCiclo = 0;

float alvoIK[NJ];
bool ikPendente = false;

char linha[40];
uint8_t nLinha = 0;

// =====================================================================
// 7. UTILITARIOS
// =====================================================================
float limitar(uint8_t j, float a) {
  if (a < LIM_MIN[j]) return LIM_MIN[j];
  if (a > LIM_MAX[j]) return LIM_MAX[j];
  return a;
}

void escreverServo(uint8_t j, float ang) {
  ang = limitar(j, ang);
  // mesma escala do Servo.write() (544..2400 us), mas com resolucao fina
  servos[j].writeMicroseconds((int)(544.0 + ang * (2400.0 - 544.0) / 180.0));
}

float smoothstep5(float t) {        // perfil de 5a ordem (vel. e acel. nulas nas pontas)
  return t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
}

void imprimirNome(uint8_t i) {
  char buf[20];
  strcpy_P(buf, (PGM_P)pgm_read_word(&NOMES[i]));
  Serial.print(buf);
}

const char* nomeEstado() {
  if (estado == OCIOSO) return "OCIOSO";
  if (estado == EXECUTANDO) return "EXECUTANDO";
  return "EMERGENCIA";
}

void atualizarLed() {
  unsigned long t = millis();
  if (estado == EXECUTANDO)      digitalWrite(PINO_LED, HIGH);
  else if (estado == EMERGENCIA) digitalWrite(PINO_LED, (t / 100) % 2);  // pisca rapido
  else                           digitalWrite(PINO_LED, (t / 500) % 2);  // pisca lento
}

// =====================================================================
// 8. CINEMATICA DIRETA E INVERSA
// =====================================================================
const float GRAU = M_PI / 180.0;

void servoParaJuntas(const float s[], float &t1, float &t2, float &t3) {
  t1 = S1 * (s[J_BASE] - BASE_REF) * GRAU;
  t2 = (TH2_REF + S2 * (s[J_ESQ] - ESQ_REF)) * GRAU;
  float phi3 = (PHI3_REF + S3 * (s[J_DIR] - DIR_REF)) * GRAU;
  t3 = phi3 - t2;
}

// Matriz de Denavit-Hartenberg: A = Rz(theta) Tz(d) Tx(a) Rx(alfa)
void matrizDH(float th, float d, float a, float alfa, float A[4][4]) {
  float ct = cos(th), st = sin(th), ca = cos(alfa), sa = sin(alfa);
  A[0][0] = ct; A[0][1] = -st * ca; A[0][2] =  st * sa; A[0][3] = a * ct;
  A[1][0] = st; A[1][1] =  ct * ca; A[1][2] = -ct * sa; A[1][3] = a * st;
  A[2][0] = 0;  A[2][1] =  sa;      A[2][2] =  ca;      A[2][3] = d;
  A[3][0] = 0;  A[3][1] =  0;       A[3][2] =  0;       A[3][3] = 1;
}

void multiplicar(float A[4][4], float B[4][4], float C[4][4]) {
  float R[4][4];
  for (uint8_t i = 0; i < 4; i++)
    for (uint8_t j = 0; j < 4; j++) {
      R[i][j] = 0;
      for (uint8_t k = 0; k < 4; k++) R[i][j] += A[i][k] * B[k][j];
    }
  memcpy(C, R, sizeof(R));
}

void imprimirMatriz(const char* nome, float M[4][4]) {
  Serial.print(nome); Serial.println(F(" ="));
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print(F("  [ "));
    for (uint8_t j = 0; j < 4; j++) {
      if (M[i][j] >= 0) Serial.print(' ');
      Serial.print(M[i][j], 3); Serial.print(F("  "));
    }
    Serial.println(']');
  }
}

// T04 = A1*A2*A3*A4 (base -> ponta da garra). Se mostrar=true, imprime tudo.
void cinematicaDireta(const float s[], float T[4][4], bool mostrar) {
  float t1, t2, t3;
  servoParaJuntas(s, t1, t2, t3);
  float t4 = -(t2 + t3);  // junta passiva: paralelogramo mantem a garra horizontal
  float A1[4][4], A2[4][4], A3[4][4], A4[4][4];
  matrizDH(t1, D1, 0,  M_PI / 2, A1);
  matrizDH(t2, 0,  L2, 0,        A2);
  matrizDH(t3, 0,  L3, 0,        A3);
  matrizDH(t4, 0,  L4, 0,        A4);
  multiplicar(A1, A2, T);
  multiplicar(T, A3, T);
  multiplicar(T, A4, T);
  if (mostrar) {
    Serial.print(F("theta1=")); Serial.print(t1 / GRAU, 1);
    Serial.print(F("  theta2=")); Serial.print(t2 / GRAU, 1);
    Serial.print(F("  theta3=")); Serial.print(t3 / GRAU, 1);
    Serial.print(F("  theta4(passiva)=")); Serial.println(t4 / GRAU, 1);
    imprimirMatriz("A1 (T01)", A1);
    imprimirMatriz("A2 (T12)", A2);
    imprimirMatriz("A3 (T23)", A3);
    imprimirMatriz("A4 (T34)", A4);
    imprimirMatriz("T04 = A1*A2*A3*A4", T);
  }
}

void posicaoGarra(const float s[], float &x, float &y, float &z) {
  float T[4][4];
  cinematicaDireta(s, T, false);
  x = T[0][3]; y = T[1][3]; z = T[2][3];
}

// Converte angulos de junta (rad) em angulos de servo. Retorna false se
// algum servo sair dos limites de seguranca.
bool juntasParaServo(float t1, float t2, float t3, float s[]) {
  s[J_BASE] = BASE_REF + S1 * (t1 / GRAU);
  s[J_ESQ]  = ESQ_REF + S2 * (t2 / GRAU - TH2_REF);
  s[J_DIR]  = DIR_REF + S3 * ((t2 + t3) / GRAU - PHI3_REF);
  bool ok = true;
  for (uint8_t j = 0; j < J_GARRA; j++)
    if (s[j] < LIM_MIN[j] || s[j] > LIM_MAX[j]) {
      Serial.print(F("  servo ")); Serial.print(j);
      Serial.print(F(" fora do limite: ")); Serial.println(s[j], 1);
      ok = false;
    }
  return ok;
}

// Cinematica inversa geometrica (solucao "cotovelo para cima").
bool cinematicaInversa(float x, float y, float z, float s[]) {
  float t1 = atan2(y, x);
  float r = sqrt(x * x + y * y) - L4;   // distancia horizontal ate o punho
  float h = z - D1;                     // altura do punho em relacao ao ombro
  float D = (r * r + h * h - L2 * L2 - L3 * L3) / (2.0 * L2 * L3);
  if (D < -1.0 || D > 1.0) {
    Serial.println(F("  ponto fora do alcance geometrico"));
    return false;
  }
  float t3 = -acos(D);
  float t2 = atan2(h, r) - atan2(L3 * sin(t3), L2 + L3 * cos(t3));
  return juntasParaServo(t1, t2, t3, s);
}

// =====================================================================
// 9. SEGURANCA: PARADA DE EMERGENCIA
// =====================================================================
void acionarEmergencia(const __FlashStringHelper* motivo) {
  estado = EMERGENCIA;
  Serial.println();
  Serial.print(F("!!! PARADA DE EMERGENCIA: ")); Serial.println(motivo);
  Serial.println(F("!!! Braco congelado na posicao atual. Use R para rearmar."));
  while (Serial.available()) Serial.read();
  nLinha = 0;
}

// Chamada a cada ~10 ms durante qualquer movimento.
bool emergenciaAtiva() {
  if (estado == EMERGENCIA) return true;
  if (digitalRead(PINO_EMERG) == LOW) {
    acionarEmergencia(F("botao de emergencia"));
    return true;
  }
  if (estado == EXECUTANDO && Serial.available()) {
    acionarEmergencia(F("tecla recebida durante o ciclo"));
    return true;
  }
  return false;
}

// Espera sem travar a verificacao de emergencia
bool esperar(uint16_t ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (emergenciaAtiva()) return false;
    atualizarLed();
    delay(5);
  }
  return true;
}

// =====================================================================
// 10. MOVIMENTO SINCRONIZADO (as 4 juntas chegam juntas)
// =====================================================================
bool moverPara(const float alvo[], uint16_t tempo) {
  float ini[NJ], fim[NJ], maxDelta = 0;
  for (uint8_t j = 0; j < NJ; j++) {
    ini[j] = atual[j];
    fim[j] = limitar(j, alvo[j]);
    float d = fabs(fim[j] - ini[j]);
    if (d > maxDelta) maxDelta = d;
  }
  // limite de velocidade: aumenta o tempo se o movimento for rapido demais
  unsigned long tMin = (unsigned long)(maxDelta / VEL_MAX * 1000.0);
  unsigned long T = tempo;
  if (T < tMin) T = tMin;
  if (T < 20) T = 20;

  unsigned long t0 = millis();
  while (true) {
    if (emergenciaAtiva()) return false;
    unsigned long dt = millis() - t0;
    float u = (dt >= T) ? 1.0 : (float)dt / T;
    float s = smoothstep5(u);
    for (uint8_t j = 0; j < NJ; j++) {
      atual[j] = ini[j] + (fim[j] - ini[j]) * s;
      escreverServo(j, atual[j]);
    }
    atualizarLed();
    if (u >= 1.0) break;
    delay(10);
  }
  return true;
}

// =====================================================================
// 11. EXECUCAO AUTONOMA DO CICLO
// =====================================================================
uint8_t ladoEfetivo(uint8_t lado, bool invertido) {
  if (!invertido) return lado;
  if (lado == LADO_ORIGEM) return LADO_DESTINO;
  if (lado == LADO_DESTINO) return LADO_ORIGEM;
  return lado;
}

void montarAlvo(uint8_t i, bool invertido, float alvo[]) {
  const Etapa& e = prog.etapa[i];
  alvo[J_BASE]  = prog.base[ladoEfetivo(e.lado, invertido)];
  alvo[J_ESQ]   = e.esq;
  alvo[J_DIR]   = e.dir;
  alvo[J_GARRA] = e.garra;
}

// Linha de log em CSV (copiar do Serial para planilha -> secao de testes)
void logEtapa(uint8_t i, unsigned long tCiclo) {
  float x, y, z;
  posicaoGarra(atual, x, y, z);
  Serial.print(F("LOG;")); Serial.print(numCiclo); Serial.print(';');
  Serial.print(i); Serial.print(';'); imprimirNome(i); Serial.print(';');
  Serial.print(tCiclo); Serial.print(';');
  for (uint8_t j = 0; j < NJ; j++) { Serial.print(atual[j], 0); Serial.print(';'); }
  Serial.print(x, 1); Serial.print(';'); Serial.print(y, 1); Serial.print(';');
  Serial.println(z, 1);
}

bool executarCiclo(bool invertido) {
  // descarta restos do comando (ex.: "\r\n") para nao disparar a emergencia
  delay(30);
  while (Serial.available()) Serial.read();
  estado = EXECUTANDO;
  numCiclo++;
  unsigned long t0 = millis();
  Serial.println();
  Serial.print(F("=== INICIO DO CICLO ")); Serial.print(numCiclo);
  Serial.println(invertido ? F(" (DESTINO -> ORIGEM) ===") : F(" (ORIGEM -> DESTINO) ==="));
  Serial.println(F("LOG;ciclo;etapa;nome;t_ms;base;esq;dir;garra;x_cm;y_cm;z_cm"));

  for (uint8_t i = 0; i < N_ETAPAS; i++) {
    float alvo[NJ];
    montarAlvo(i, invertido, alvo);
    if (!moverPara(alvo, prog.etapa[i].tempo) || !esperar(PAUSA_ETAPA)) {
      ciclosAbortados++;
      Serial.print(F("=== CICLO ")); Serial.print(numCiclo);
      Serial.print(F(" ABORTADO na etapa ")); Serial.print(i); Serial.print(' ');
      imprimirNome(i); Serial.println(F(" ==="));
      return false;
    }
    logEtapa(i, millis() - t0);
  }

  ciclosOk++;
  estado = OCIOSO;
  Serial.print(F("=== FIM DO CICLO ")); Serial.print(numCiclo);
  Serial.print(F(" - OK em ")); Serial.print((millis() - t0) / 1000.0, 2);
  Serial.print(F(" s | ok=")); Serial.print(ciclosOk);
  Serial.print(F(" abortados=")); Serial.print(ciclosAbortados);
  Serial.println(F(" ==="));
  return true;
}

// =====================================================================
// 12. EEPROM (teach-in persistente)
// =====================================================================
uint8_t calcularSoma() {
  const uint8_t* p = (const uint8_t*)&prog;
  uint8_t s = 0x5A;
  for (uint16_t i = 0; i < sizeof(Programa) - 1; i++) s += p[i];
  return s;
}

void salvarEEPROM() {
  prog.soma = calcularSoma();
  EEPROM.put(0, prog);
  Serial.println(F("Programa salvo na EEPROM."));
}

bool carregarEEPROM() {
  Programa backup = prog;
  EEPROM.get(0, prog);
  if (prog.magico == MAGICO && prog.soma == calcularSoma()) return true;
  prog = backup;
  return false;
}

// =====================================================================
// 13. INTERFACE SERIAL (comandos, teach-in, testes)
// =====================================================================
void mostrarAjuda() {
  Serial.println(F("------------------- COMANDOS -------------------"));
  Serial.println(F(" S            inicia 1 ciclo (ORIGEM -> DESTINO)"));
  Serial.println(F(" VAIVEM n     n ciclos alternando ida/volta (teste de repetibilidade)"));
  Serial.println(F(" X            parada de emergencia (qualquer tecla durante o ciclo tambem)"));
  Serial.println(F(" R            rearma apos emergencia e volta para HOME devagar"));
  Serial.println(F(" H            vai para HOME"));
  Serial.println(F(" STATUS       estado, angulos e posicao da garra (x,y,z)"));
  Serial.println(F(" MATRIZES     matrizes de transformacao homogenea da pose atual"));
  Serial.println(F(" --- teach-in ---"));
  Serial.println(F(" J B|E|D|G d  move uma junta d graus (ex: J E -3)"));
  Serial.println(F(" M b e d g    move as 4 juntas para angulos absolutos"));
  Serial.println(F(" ETAPAS       lista o programa da tarefa"));
  Serial.println(F(" TESTAR n     leva o braco a pose da etapa n"));
  Serial.println(F(" GRAVAR n     grava a pose atual na etapa n"));
  Serial.println(F(" SALVAR       grava o programa na EEPROM"));
  Serial.println(F(" PADRAO       restaura o programa original"));
  Serial.println(F(" --- cinematica inversa ---"));
  Serial.println(F(" XYZ x y z    calcula angulos para o ponto (cm); nao move"));
  Serial.println(F(" IR           executa o ultimo XYZ valido"));
  Serial.println(F("-------------------------------------------------"));
}

void mostrarStatus() {
  float x, y, z;
  posicaoGarra(atual, x, y, z);
  Serial.print(F("Estado: ")); Serial.println(nomeEstado());
  Serial.print(F("Servos [base esq dir garra]: "));
  for (uint8_t j = 0; j < NJ; j++) { Serial.print(atual[j], 1); Serial.print(' '); }
  Serial.println();
  Serial.print(F("Garra em x=")); Serial.print(x, 1);
  Serial.print(F(" y=")); Serial.print(y, 1);
  Serial.print(F(" z=")); Serial.print(z, 1); Serial.println(F(" cm"));
  Serial.print(F("Ciclos ok=")); Serial.print(ciclosOk);
  Serial.print(F(" abortados=")); Serial.println(ciclosAbortados);
}

void listarEtapas() {
  Serial.print(F("Base: HOME=")); Serial.print(prog.base[0]);
  Serial.print(F(" ORIGEM=")); Serial.print(prog.base[1]);
  Serial.print(F(" DESTINO=")); Serial.println(prog.base[2]);
  for (uint8_t i = 0; i < N_ETAPAS; i++) {
    const Etapa& e = prog.etapa[i];
    Serial.print(i); Serial.print(F(" ")); imprimirNome(i);
    Serial.print(F("  lado=")); Serial.print(e.lado);
    Serial.print(F(" esq=")); Serial.print(e.esq);
    Serial.print(F(" dir=")); Serial.print(e.dir);
    Serial.print(F(" garra=")); Serial.print(e.garra);
    Serial.print(F(" t=")); Serial.println(e.tempo);
  }
}

void irParaHome(uint16_t tempo) {
  float alvo[NJ];
  montarAlvo(0, false, alvo);
  alvo[J_GARRA] = atual[J_GARRA];   // nao abre a garra (pode estar segurando algo)
  moverPara(alvo, tempo);
}

int lerInteiro(bool& ok) {
  char* t = strtok(NULL, " ");
  if (!t) { ok = false; return 0; }
  return atoi(t);
}

void processarComando(char* l) {
  char* cmd = strtok(l, " ");
  if (!cmd) return;

  // --- comandos aceitos em qualquer estado ---
  if (!strcmp(cmd, "AJUDA") || !strcmp(cmd, "?")) { mostrarAjuda(); return; }
  if (!strcmp(cmd, "STATUS")) { mostrarStatus(); return; }
  if (!strcmp(cmd, "MATRIZES")) { float T[4][4]; cinematicaDireta(atual, T, true); return; }
  if (!strcmp(cmd, "ETAPAS")) { listarEtapas(); return; }
  if (!strcmp(cmd, "X")) { acionarEmergencia(F("comando X")); return; }

  if (!strcmp(cmd, "R")) {
    if (estado != EMERGENCIA) { Serial.println(F("Nao ha emergencia ativa.")); return; }
    if (digitalRead(PINO_EMERG) == LOW) { Serial.println(F("Solte o botao de emergencia antes.")); return; }
    estado = OCIOSO;
    Serial.println(F("Rearmado. Voltando para HOME devagar..."));
    irParaHome(3000);
    return;
  }

  if (estado == EMERGENCIA) { Serial.println(F("Em EMERGENCIA: use R para rearmar.")); return; }

  bool ok = true;

  if (!strcmp(cmd, "S")) { executarCiclo(false); return; }

  if (!strcmp(cmd, "VAIVEM")) {
    int n = lerInteiro(ok);
    if (!ok || n < 1) n = 2;
    for (int k = 0; k < n; k++) {
      if (!executarCiclo(k % 2 == 1)) break;
      if (!esperar(1000)) break;
    }
    return;
  }

  if (!strcmp(cmd, "H")) { irParaHome(1500); return; }

  if (!strcmp(cmd, "J")) {
    char* q = strtok(NULL, " ");
    int d = lerInteiro(ok);
    if (!q || !ok) { Serial.println(F("Uso: J B|E|D|G graus")); return; }
    int j = (q[0] == 'B') ? J_BASE : (q[0] == 'E') ? J_ESQ : (q[0] == 'D') ? J_DIR : (q[0] == 'G') ? J_GARRA : -1;
    if (j < 0) { Serial.println(F("Junta invalida.")); return; }
    float alvo[NJ];
    memcpy(alvo, atual, sizeof(alvo));
    alvo[j] += d;
    moverPara(alvo, 0);
    mostrarStatus();
    return;
  }

  if (!strcmp(cmd, "M")) {
    float alvo[NJ];
    for (uint8_t j = 0; j < NJ; j++) alvo[j] = lerInteiro(ok);
    if (!ok) { Serial.println(F("Uso: M base esq dir garra")); return; }
    moverPara(alvo, 0);
    mostrarStatus();
    return;
  }

  if (!strcmp(cmd, "TESTAR") || !strcmp(cmd, "GRAVAR")) {
    int n = lerInteiro(ok);
    if (!ok || n < 0 || n >= N_ETAPAS) { Serial.println(F("Etapa invalida (0..9).")); return; }
    if (cmd[0] == 'T') {
      float alvo[NJ];
      montarAlvo(n, false, alvo);
      moverPara(alvo, 0);
      mostrarStatus();
    } else {
      Etapa& e = prog.etapa[n];
      prog.base[e.lado] = (uint8_t)(atual[J_BASE] + 0.5);
      e.esq   = (uint8_t)(atual[J_ESQ] + 0.5);
      e.dir   = (uint8_t)(atual[J_DIR] + 0.5);
      e.garra = (uint8_t)(atual[J_GARRA] + 0.5);
      Serial.print(F("Etapa ")); Serial.print(n); Serial.print(' '); imprimirNome(n);
      Serial.println(F(" gravada (a base vale para todas as etapas do mesmo lado)."));
      Serial.println(F("Use SALVAR para manter apos desligar."));
    }
    return;
  }

  if (!strcmp(cmd, "SALVAR")) { salvarEEPROM(); return; }
  if (!strcmp(cmd, "PADRAO")) { carregarPadrao(); Serial.println(F("Programa original restaurado (SALVAR para gravar).")); return; }

  if (!strcmp(cmd, "XYZ")) {
    char* a = strtok(NULL, " "); char* b = strtok(NULL, " "); char* c = strtok(NULL, " ");
    if (!a || !b || !c) { Serial.println(F("Uso: XYZ x y z (cm)")); return; }
    float s[NJ];
    ikPendente = false;
    if (cinematicaInversa(atof(a), atof(b), atof(c), s)) {
      s[J_GARRA] = atual[J_GARRA];
      memcpy(alvoIK, s, sizeof(s));
      ikPendente = true;
      Serial.print(F("Servos calculados [base esq dir]: "));
      Serial.print(s[0], 1); Serial.print(' '); Serial.print(s[1], 1); Serial.print(' ');
      Serial.println(s[2], 1);
      Serial.println(F("Confira e digite IR para mover."));
    } else {
      Serial.println(F("Ponto rejeitado (fora do alcance ou dos limites)."));
    }
    return;
  }

  if (!strcmp(cmd, "IR")) {
    if (!ikPendente) { Serial.println(F("Nenhum XYZ valido pendente.")); return; }
    ikPendente = false;
    moverPara(alvoIK, 0);
    mostrarStatus();
    return;
  }

  Serial.print(F("Comando desconhecido: ")); Serial.println(cmd);
}

void lerSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (nLinha > 0) {
        linha[nLinha] = 0;
        nLinha = 0;
        processarComando(linha);
      }
    } else if (nLinha < sizeof(linha) - 1) {
      linha[nLinha++] = toupper(c);
    }
  }
}

// =====================================================================
// 14. BOTAO DE INICIO (com debounce)
// =====================================================================
bool botaoIniciarPressionado() {
  static uint8_t ultimo = HIGH;
  static unsigned long tMudanca = 0;
  static bool tratado = false;
  uint8_t leitura = digitalRead(PINO_INICIAR);
  if (leitura != ultimo) { ultimo = leitura; tMudanca = millis(); tratado = false; }
  if (leitura == LOW && !tratado && millis() - tMudanca > 50) {
    tratado = true;
    return true;
  }
  return false;
}

// =====================================================================
// 15. SETUP E LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  pinMode(PINO_INICIAR, INPUT_PULLUP);
  pinMode(PINO_EMERG, INPUT_PULLUP);
  pinMode(PINO_LED, OUTPUT);

  carregarPadrao();
  bool daEEPROM = carregarEEPROM();

  // Escreve a pose HOME ANTES de ligar o sinal -> evita "tranco" na partida
  montarAlvo(0, false, atual);
  for (uint8_t j = 0; j < NJ; j++) {
    escreverServo(j, atual[j]);
    servos[j].attach(PINOS[j]);
  }
  delay(1500);

  Serial.println(F("\n=== BERTHA - manipulador autonomo ==="));
  Serial.println(daEEPROM ? F("Programa carregado da EEPROM (teach-in).")
                          : F("Programa padrao carregado."));
  if (digitalRead(PINO_EMERG) == LOW)
    acionarEmergencia(F("botao de emergencia pressionado na partida"));
  Serial.println(F("Pronto em HOME. Botao no pino 2 ou 'S' inicia. AJUDA = comandos."));
}

void loop() {
  atualizarLed();
  if (emergenciaAtiva() && estado != EMERGENCIA) return;
  lerSerial();
  if (estado == OCIOSO && botaoIniciarPressionado()) executarCiclo(false);
}
