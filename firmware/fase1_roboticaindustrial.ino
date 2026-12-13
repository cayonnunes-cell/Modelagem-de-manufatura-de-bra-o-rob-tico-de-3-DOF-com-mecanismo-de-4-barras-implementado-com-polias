/*
 * ============================================================================
 *  BRAÇO ROBÓTICO 3R — FASE 1: CINEMÁTICA INVERSA + MOVIMENTO SEQUENCIAL
 *  Medidas físicas reais + calibração de bancada + rampa cossenoidal
 * ============================================================================
 *
 *  ENTRADA SERIAL (9600 baud):
 *  - "X,Y,Z" em cm   (ex.: 15,0,5 ou 10,-6,5)
 *  - "0" ou "home"   (retorna suavemente para a posição zero esticada)
 *
 *  REFERENCIAL (regra da mão direita):
 *  - +X = frente   (theta1 =   0° -> servo físico  90°)
 *  - +Y = esquerda (theta1 = +90° -> servo físico 180°)
 *  - -Y = direita  (theta1 = -90° -> servo físico   0°)
 *  -  Z = 0        -> mesa/papel
 */

#include <Servo.h>
#include <math.h>

// ===================== PARÂMETROS GEOMÉTRICOS REAIS (cm) ===================
const float DH_D1    = 5.5;  // altura real da mesa até o furo da caneta no Home
const float H_CANETA = 0.0;  // 0.0 sem caneta (altere para 4.5 quando colocar a caneta)
const float DH_L     = 8.0;  // comprimento dos elos L1 e L2
const float DH_D3    = 0.0;  // offset lateral (alinhado com o centro da base)
const float DH_A4    = 2.0;  // avanço horizontal do eixo do punho até o furo da caneta

const float D1_EFETIVO = DH_D1 - H_CANETA;

// ===================== PINAGEM DEFINITIVA ==================================
const int PINO_BASE     = 11;  // Junta 1 (Bandeja / Base)
const int PINO_OMBRO    = 9;   // Junta 2 (Ombro / Elo 1)
const int PINO_COTOVELO = 10;  // Junta 3 (Cotovelo / Elo 2 via polia)

// ===================== CALIBRAÇÃO REAL DOS SERVOS ==========================
// Junta 1 — Base: DH [-90..+90] -> físico [0..180]
// 0° = frente (+X) | +90° = esquerda (+Y) | -90° = direita (-Y)
const float BASE_SERVO_NO_ZERO = 90.0;
const float BASE_SENTIDO       = 1.0;   // se -Y girar para a esquerda, troque para -1.0
const float T1_MIN = -90.0, T1_MAX = 90.0;

// Junta 2 — Ombro: DH [0..125] -> físico [55..180] (0° = 55°, 90° = 145°)
const float OMBRO_SERVO_NO_ZERO = 55.0;
const float OMBRO_SENTIDO       = 1.0;
const float T2_MIN = 0.0,   T2_MAX = 125.0;

// Junta 3 — Cotovelo: DH [-90..+90] -> físico [180..0] (0° = 90° horizontal)
const float COTOVELO_SERVO_NO_ZERO = 90.0;
const float COTOVELO_SENTIDO       = -1.0;
const float T3_MIN = -90.0, T3_MAX = 90.0;

const float TOL = 0.05;

// ===================== VELOCIDADE ULTRA-SUAVE ==============================
const int INTERVALO_ATUALIZACAO_MS  = 15;
const unsigned long MS_POR_90_GRAUS = 2500UL;  // 2,5 s para girar 90°
const int PAUSA_ENTRE_JUNTAS_MS     = 300;

Servo servoBase;
Servo servoOmbro;
Servo servoCotovelo;

int usBaseAtual;
int usOmbroAtual;
int usCotoveloAtual;

int dhParaUs(float theta, float servoNoZero, float sentido, float minDeg, float maxDeg) {
  theta = constrain(theta, minDeg, maxDeg);
  float anguloFisico = constrain(servoNoZero + sentido * theta, 0.0, 180.0);
  return round(500.0 + anguloFisico * (2000.0 / 180.0));
}

void moverUmaJuntaSuave(Servo &servo, int &usAtual, int usFim) {
  int usIni = usAtual;
  int delta = abs(usFim - usIni);
  if (delta == 0) return;

  unsigned long duracao = (unsigned long)delta * MS_POR_90_GRAUS / 1000UL;
  if (duracao < 800) duracao = 800;

  unsigned long tInicio = millis();

  while (true) {
    unsigned long decorrido = millis() - tInicio;
    float progresso = (float)decorrido / (float)duracao;
    if (progresso >= 1.0) progresso = 1.0;

    float fator = 0.5 * (1.0 - cos(progresso * PI));
    usAtual = usIni + round((usFim - usIni) * fator);
    servo.writeMicroseconds(usAtual);

    if (progresso >= 1.0) break;
    delay(INTERVALO_ATUALIZACAO_MS);
  }
}

// ===================== CINEMÁTICA INVERSA ==================================
bool cinematicaInversa(float x, float y, float z,
                       float &t1Out, float &t2Out, float &t3Out) {

  float termo_xy = x * x + y * y - DH_D3 * DH_D3;
  if (termo_xy <= 0.0001) {
    Serial.println("ERRO: Ponto no centro morto da base (x=0, y=0).");
    return false;
  }
  float R_total = sqrt(termo_xy);
  float t1 = (atan2(y, x) + atan2(DH_D3, R_total)) * 180.0 / PI;

  // Plano do braço (descontando avanço da caneta e altura efetiva)
  float r = R_total - DH_A4;
  float h = z - D1_EFETIVO;

  float arg = (r * r + h * h - 2.0 * DH_L * DH_L) / (2.0 * DH_L * DH_L);
  if (arg > 1.0 && arg < 1.001)   arg = 1.0;
  if (arg < -1.0 && arg > -1.001) arg = -1.0;

  float delta = acos(arg);
  float beta  = atan2(h, r);

  float t2 = (beta + delta / 2.0) * 180.0 / PI;  // cotovelo para cima
  float t3 = (beta - delta / 2.0) * 180.0 / PI;

  if (isnan(t1) || isnan(t2) || isnan(t3) ||
      t1 < T1_MIN - TOL || t1 > T1_MAX + TOL ||
      t2 < T2_MIN - TOL || t2 > T2_MAX + TOL ||
      t3 < T3_MIN - TOL || t3 > T3_MAX + TOL) {
    Serial.println("ERRO: Coordenada fora do alcance ou dos limites mecanicos!");
    Serial.print("Calculado -> T1: "); Serial.print(t1);
    Serial.print(" | T2: ");           Serial.print(t2);
    Serial.print(" | T3: ");           Serial.println(t3);
    return false;
  }

  t1Out = constrain(t1, T1_MIN, T1_MAX);
  t2Out = constrain(t2, T2_MIN, T2_MAX);
  t3Out = constrain(t3, T3_MIN, T3_MAX);

  Serial.print("DH -> T1: ");     Serial.print(t1Out, 1);
  Serial.print(" | T2: ");        Serial.print(t2Out, 1);
  Serial.print(" | T3: ");        Serial.println(t3Out, 1);

  Serial.print("Servos fisicos -> Base: ");
  Serial.print(BASE_SERVO_NO_ZERO + BASE_SENTIDO * t1Out, 1);
  Serial.print(" | Ombro: ");
  Serial.print(OMBRO_SERVO_NO_ZERO + OMBRO_SENTIDO * t2Out, 1);
  Serial.print(" | Cotovelo: ");
  Serial.println(COTOVELO_SERVO_NO_ZERO + COTOVELO_SENTIDO * t3Out, 1);

  return true;
}

// ===================== MOVIMENTO SEQUENCIAL (FASE 1) =======================
void moverSequencial(float t1, float t2, float t3) {
  int usBaseFim     = dhParaUs(t1, BASE_SERVO_NO_ZERO, BASE_SENTIDO, T1_MIN, T1_MAX);
  int usOmbroFim    = dhParaUs(t2, OMBRO_SERVO_NO_ZERO, OMBRO_SENTIDO, T2_MIN, T2_MAX);
  int usCotoveloFim = dhParaUs(t3, COTOVELO_SERVO_NO_ZERO, COTOVELO_SENTIDO, T3_MIN, T3_MAX);

  Serial.println("1/3 Movendo Base...");
  moverUmaJuntaSuave(servoBase, usBaseAtual, usBaseFim);
  delay(PAUSA_ENTRE_JUNTAS_MS);

  Serial.println("2/3 Movendo Ombro...");
  moverUmaJuntaSuave(servoOmbro, usOmbroAtual, usOmbroFim);
  delay(PAUSA_ENTRE_JUNTAS_MS);

  Serial.println("3/3 Movendo Cotovelo...");
  moverUmaJuntaSuave(servoCotovelo, usCotoveloAtual, usCotoveloFim);

  Serial.println("Concluido.");
}

void setup() {
  Serial.begin(9600);
  delay(300);
  Serial.println("Iniciando Fase 1 - Sequencial (9600 baud)...");

  // Home: Base = 0° (frente/+X -> 90° físico), Ombro = 0° (55° físico), Cotovelo = 0° (90° físico)
  usBaseAtual     = dhParaUs(0.0, BASE_SERVO_NO_ZERO, BASE_SENTIDO, T1_MIN, T1_MAX);
  usOmbroAtual    = dhParaUs(0.0, OMBRO_SERVO_NO_ZERO, OMBRO_SENTIDO, T2_MIN, T2_MAX);
  usCotoveloAtual = dhParaUs(0.0, COTOVELO_SERVO_NO_ZERO, COTOVELO_SENTIDO, T3_MIN, T3_MAX);

  // Liga um servo por vez para evitar queda de tensao na porta USB
  servoBase.writeMicroseconds(usBaseAtual);
  servoBase.attach(PINO_BASE, 500, 2500);
  delay(250);

  servoOmbro.writeMicroseconds(usOmbroAtual);
  servoOmbro.attach(PINO_OMBRO, 500, 2500);
  delay(250);

  servoCotovelo.writeMicroseconds(usCotoveloAtual);
  servoCotovelo.attach(PINO_COTOVELO, 500, 2500);
  delay(250);

  Serial.println("Pronto! Digite X,Y,Z (ex.: 15,0,5 ou 10,-6,5) ou 0/home:");
}

void loop() {
  if (Serial.available() > 0) {
    String entrada = Serial.readStringUntil('\n');
    entrada.trim();
    if (entrada.length() == 0) return;

    if (entrada.equalsIgnoreCase("home") || entrada == "0") {
      Serial.println("----------------------------------------");
      Serial.print("Posicao enviada (Home) -> X: 18.0 | Y: 0.0 | Z: ");
      Serial.println(D1_EFETIVO, 1);
      moverSequencial(0.0, 0.0, 0.0);
      return;
    }

    int c1 = entrada.indexOf(',');
    int c2 = entrada.indexOf(',', c1 + 1);
    if (c1 == -1 || c2 == -1) {
      Serial.println("Formato invalido. Use X,Y,Z (ex.: 15,0,5) ou 0/home.");
      return;
    }

    float x = entrada.substring(0, c1).toFloat();
    float y = entrada.substring(c1 + 1, c2).toFloat();
    float z = entrada.substring(c2 + 1).toFloat();

    Serial.println("----------------------------------------");
    Serial.print("Posicao enviada (cm) -> X: "); Serial.print(x, 1);
    Serial.print(" | Y: ");                       Serial.print(y, 1);
    Serial.print(" | Z: ");                       Serial.println(z, 1);

    float t1, t2, t3;
    if (cinematicaInversa(x, y, z, t1, t2, t3)) {
      moverSequencial(t1, t2, t3);
    }
  }
}