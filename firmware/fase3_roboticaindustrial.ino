

/*
 * ============================================================================
 *  BRAÇO ROBÓTICO 3R — FASE 3: VELOCIDADE PROPORCIONAL A UMA VELOCIDADE FIXA
 *  Medidas físicas reais + calibração de bancada + controle via delay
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

// ===================== VELOCIDADE FIXA (DEFINIDA PELO DELAY) ===============
// Tempo (ms) por grau da junta com maior deslocamento:
// - 25 ms/grau = 40°/s (padrão suave)
// - 20 ms/grau = 50°/s (mais rápido)
// - 40 ms/grau = 25°/s (mais lento)
const int DELAY_PASSO_MS = 25;

Servo servoBase;
Servo servoOmbro;
Servo servoCotovelo;

// Ângulos atuais no espaço DH (iniciam no Home: 0°, 0°, 0°)
float t1Atual = 0.0;
float t2Atual = 0.0;
float t3Atual = 0.0;

int dhParaUs(float theta, float servoNoZero, float sentido, float minDeg, float maxDeg) {
  theta = constrain(theta, minDeg, maxDeg);
  float anguloFisico = constrain(servoNoZero + sentido * theta, 0.0, 180.0);
  return round(500.0 + anguloFisico * (2000.0 / 180.0));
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

// ===================== MOVIMENTO PROPORCIONAL (FASE 3) =====================
void moverProporcional(float t1Fim, float t2Fim, float t3Fim) {
  float d1 = t1Fim - t1Atual;
  float d2 = t2Fim - t2Atual;
  float d3 = t3Fim - t3Atual;

  float maiorDelta = max(fabs(d1), max(fabs(d2), fabs(d3)));
  if (maiorDelta < 0.01) {
    Serial.println("Concluido.");
    return;
  }

  // Junta dominante anda ~1° por iteração (velocidade fixa = 1000 / DELAY_PASSO_MS °/s)
  // Demais juntas andam proporcionalmente para chegarem juntas no destino
  int passos = (int)ceil(maiorDelta);
  float inc1 = d1 / passos;
  float inc2 = d2 / passos;
  float inc3 = d3 / passos;

  float tempoTotalS = (passos * DELAY_PASSO_MS) / 1000.0;
  Serial.print("Velocidades (graus/s) -> Base: ");
  Serial.print(fabs(d1) / tempoTotalS, 1);
  Serial.print(" | Ombro: ");
  Serial.print(fabs(d2) / tempoTotalS, 1);
  Serial.print(" | Cotovelo: ");
  Serial.print(fabs(d3) / tempoTotalS, 1);
  Serial.print(" | Tempo: ");
  Serial.print(tempoTotalS, 2);
  Serial.println(" s");

  for (int i = 1; i <= passos; i++) {
    float t1 = t1Atual + inc1 * i;
    float t2 = t2Atual + inc2 * i;
    float t3 = t3Atual + inc3 * i;

    servoBase.writeMicroseconds(dhParaUs(t1, BASE_SERVO_NO_ZERO, BASE_SENTIDO, T1_MIN, T1_MAX));
    servoOmbro.writeMicroseconds(dhParaUs(t2, OMBRO_SERVO_NO_ZERO, OMBRO_SENTIDO, T2_MIN, T2_MAX));
    servoCotovelo.writeMicroseconds(dhParaUs(t3, COTOVELO_SERVO_NO_ZERO, COTOVELO_SENTIDO, T3_MIN, T3_MAX));

    delay(DELAY_PASSO_MS);
  }

  // Garante o valor exato no ponto final sem acúmulo de arredondamento
  t1Atual = t1Fim;
  t2Atual = t2Fim;
  t3Atual = t3Fim;

  servoBase.writeMicroseconds(dhParaUs(t1Atual, BASE_SERVO_NO_ZERO, BASE_SENTIDO, T1_MIN, T1_MAX));
  servoOmbro.writeMicroseconds(dhParaUs(t2Atual, OMBRO_SERVO_NO_ZERO, OMBRO_SENTIDO, T2_MIN, T2_MAX));
  servoCotovelo.writeMicroseconds(dhParaUs(t3Atual, COTOVELO_SERVO_NO_ZERO, COTOVELO_SENTIDO, T3_MIN, T3_MAX));

  Serial.println("Concluido.");
}

void setup() {
  Serial.begin(9600);
  delay(300);
  Serial.println("Iniciando Fase 3 - Velocidade Proporcional (9600 baud)...");

  // Home: Base = 0° (frente/+X -> 90° físico), Ombro = 0° (55° físico), Cotovelo = 0° (90° físico)
  t1Atual = 0.0;
  t2Atual = 0.0;
  t3Atual = 0.0;

  // Liga um servo por vez para evitar queda de tensao na porta USB
  servoBase.writeMicroseconds(dhParaUs(t1Atual, BASE_SERVO_NO_ZERO, BASE_SENTIDO, T1_MIN, T1_MAX));
  servoBase.attach(PINO_BASE, 500, 2500);
  delay(250);

  servoOmbro.writeMicroseconds(dhParaUs(t2Atual, OMBRO_SERVO_NO_ZERO, OMBRO_SENTIDO, T2_MIN, T2_MAX));
  servoOmbro.attach(PINO_OMBRO, 500, 2500);
  delay(250);

  servoCotovelo.writeMicroseconds(dhParaUs(t3Atual, COTOVELO_SERVO_NO_ZERO, COTOVELO_SENTIDO, T3_MIN, T3_MAX));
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
      Serial.println("Retornando para o Home...");
      moverProporcional(0.0, 0.0, 0.0);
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

    float t1, t2, t3;
    if (cinematicaInversa(x, y, z, t1, t2, t3)) {
      moverProporcional(t1, t2, t3);
    }
  }
}