/*
 * Exemplo Anatix — perfil "Line Follower" (ATP)
 *
 * Seguidor de linha com PID usando as variáveis sugeridas pelo perfil
 * Line Follower do Anatix (sensor.left, line.error, pid.p, pid.output...).
 * Cada corrida vira uma sessão com resultado, pronta para o Compare.
 *
 *  - Botão no pino 2 (para o GND): inicia e encerra uma corrida.
 *  - Sem o cabo, o robô roda normalmente e a telemetria fica desligada.
 *
 * Ajuste pinos e ganhos para o seu robô.
 */
// #define ANATIX_DISABLE        // descomente para a versão de competição
#include <Anatix.h>

const uint8_t SENSOR_ESQ = A0;
const uint8_t SENSOR_DIR = A1;
const uint8_t MOTOR_ESQ_PWM = 5;
const uint8_t MOTOR_DIR_PWM = 6;
const uint8_t BOTAO = 2;

const float KP = 0.8, KI = 0.0, KD = 4.0;
const int VELOCIDADE_BASE = 150;
const int LIMITE_LINHA = 700;            // diferença acima disso = linha perdida

float erroAnterior = 0, integral = 0;
bool correndo = false;
bool linhaPerdida = false;
unsigned long perdidaDesde = 0;
unsigned int perdas = 0;

void setup() {
  Serial.begin(115200);
  ANX_BEGIN(Serial, "Seguidor-OBR");

  // O Anatix monta o dashboard sozinho a partir destas declarações.
  ANX_DECLARE("sensor.left", "Refletância esquerda", "", "Sensores");
  ANX_DECLARE("sensor.right", "Refletância direita", "", "Sensores");
  ANX_DECLARE("line.error", "Erro de linha", "", "PID");
  ANX_DECLARE("pid.output", "Correção", "", "PID");
  ANX_DECLARE("motor.left.speed", "Motor esquerdo", "pwm", "Motores");
  ANX_DECLARE("motor.right.speed", "Motor direito", "pwm", "Motores");

  // Metadados que o Session Recorder guarda com cada sessão.
  ANX_META("profile", "line-follower");
  ANX_META("competition", "obr");
  ANX_META("codeVersion", "pid-v3");     // troque a cada mudança no código
  ANX_META("robotVersion", "chassi-b");

  pinMode(BOTAO, INPUT_PULLUP);
  pinMode(MOTOR_ESQ_PWM, OUTPUT);
  pinMode(MOTOR_DIR_PWM, OUTPUT);
}

void iniciarCorrida() {
  correndo = true;
  integral = erroAnterior = 0;
  perdas = 0;
  ANX_SESSION_START("Corrida");
  ANX_INFO("largada");
}

void encerrarCorrida() {
  correndo = false;
  analogWrite(MOTOR_ESQ_PWM, 0);
  analogWrite(MOTOR_DIR_PWM, 0);
  ANX_EVENT_LEVEL(ANX_LEVEL_INFO, "perdas_de_linha", perdas);
  // Critério de exemplo: nenhuma perda = sucesso; até 2 = parcial.
  if (perdas == 0)      ANX_SESSION_END(ANX_RESULT_SUCCESS);
  else if (perdas <= 2) ANX_SESSION_END(ANX_RESULT_PARTIAL);
  else                  ANX_SESSION_END(ANX_RESULT_FAILURE);
}

void loop() {
  // --- Botão: inicia / encerra a corrida -----------------------------------
  static bool botaoAntes = HIGH;
  bool botao = digitalRead(BOTAO);
  if (botaoAntes == HIGH && botao == LOW) {
    if (correndo) encerrarCorrida(); else iniciarCorrida();
  }
  botaoAntes = botao;

  // --- Sensores ----------------------------------------------------------------
  int esq = analogRead(SENSOR_ESQ);
  int dir = analogRead(SENSOR_DIR);
  ANX_PUT("sensor.left", esq);
  ANX_PUT("sensor.right", dir);

  if (correndo) {
    // --- PID -------------------------------------------------------------------
    float erro;
    float correcao;
    {
      ANX_SCOPE("pid");                    // quanto tempo o cálculo leva
      erro = (float)(esq - dir);
      integral += erro;
      float derivada = erro - erroAnterior;
      erroAnterior = erro;
      correcao = KP * erro + KI * integral + KD * derivada;
      ANX_PUT("pid.p", KP * erro);
      ANX_PUT("pid.i", KI * integral);
      ANX_PUT("pid.d", KD * derivada);
    }
    int motorEsq = constrain(VELOCIDADE_BASE + (int)correcao, 0, 255);
    int motorDir = constrain(VELOCIDADE_BASE - (int)correcao, 0, 255);
    analogWrite(MOTOR_ESQ_PWM, motorEsq);
    analogWrite(MOTOR_DIR_PWM, motorDir);

    ANX_PUT("line.error", erro);
    ANX_PUT("pid.output", correcao);
    ANX_PUT("motor.left.speed", motorEsq);
    ANX_PUT("motor.right.speed", motorDir);

    // --- Eventos: perda e recuperação da linha -----------------------------
    bool perdida = abs(esq - dir) > LIMITE_LINHA;
    if (perdida && !linhaPerdida) {
      perdas++;
      perdidaDesde = millis();
      ANX_WARNING("linha perdida");
    } else if (!perdida && linhaPerdida) {
      ANX_EVENT_LEVEL(ANX_LEVEL_SUCCESS, "linha_recuperada_ms", millis() - perdidaDesde);
    }
    linhaPerdida = perdida;
  }

  ANX_UPDATE();   // envia o lote de telemetria (10 Hz no Uno, 20 Hz nas demais)
}
