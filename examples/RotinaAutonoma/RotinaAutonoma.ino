/*
 * Exemplo Anatix — perfil "Autonomous" (ATP)
 *
 * Uma rotina autônoma em etapas (máquina de estados sem delay()). O Anatix
 * mostra na Event Timeline cada mudança de estado, decisão e ação, e o
 * tempo de cada etapa — útil para saídas da FLL, autônomo da FTC/FRC ou o
 * resgate da OBR.
 *
 * Aqui os "sensores" são simulados para o exemplo rodar em qualquer placa.
 * Troque lerDistanciaCm() e os comandos de motor pelos do seu robô.
 */
#include <Anatix.h>

enum Etapa : uint8_t { SAIR_DA_BASE, IR_ATE_OBJETO, DECIDIR_LADO, CONTORNAR, VOLTAR, FIM };

Etapa etapa = SAIR_DA_BASE;
unsigned long inicioEtapa = 0;
unsigned long inicioRotina = 0;
uint8_t concluidas = 0;

// Simulação: a distância cai enquanto o robô anda até o objeto.
float lerDistanciaCm() {
  if (etapa != IR_ATE_OBJETO) return 80;
  return 80.0f - (millis() - inicioEtapa) * 0.05f;
}

void entrar(Etapa nova) {
  etapa = nova;
  inicioEtapa = millis();
  switch (nova) {
    case SAIR_DA_BASE:  ANX_STATE("auto.state", "sair_da_base");
                        ANX_ACTION("motores para frente");      break;
    case IR_ATE_OBJETO: ANX_STATE("auto.state", "ir_ate_objeto"); break;
    case DECIDIR_LADO:  ANX_STATE("auto.state", "decidir_lado");  break;
    case CONTORNAR:     ANX_STATE("auto.state", "contornar");     break;
    case VOLTAR:        ANX_STATE("auto.state", "voltar");        break;
    case FIM:           ANX_STATE("auto.state", "fim");           break;
  }
  ANX_PUT("auto.step", (int)nova);
}

void concluir() {
  concluidas++;
  ANX_PUT("auto.completed", concluidas);
  ANX_EVENT_LEVEL(ANX_LEVEL_SUCCESS, "etapa_ms", millis() - inicioEtapa);
}

void setup() {
  Serial.begin(115200);
  ANX_BEGIN(Serial, "Autonomo-01");
  ANX_DECLARE_TEXT("auto.state", "Estado autônomo", "Autonomous");
  ANX_DECLARE("auto.step", "Etapa", "", "Autonomous");
  ANX_DECLARE("auto.elapsed", "Tempo decorrido", "ms", "Autonomous");
  ANX_DECLARE("auto.target", "Distância alvo", "cm", "Autonomous");
  ANX_DECLARE_BOOL("auto.condition", "Objeto à esquerda?", "Autonomous");
  ANX_META("profile", "autonomous");
  ANX_META("codeVersion", "rotina-v1");

  delay(2000);                           // tempo para o Anatix conectar
  inicioRotina = millis();
  ANX_SESSION_START("Rotina autonoma");
  entrar(SAIR_DA_BASE);
}

void loop() {
  unsigned long naEtapa = millis() - inicioEtapa;
  ANX_PUT("auto.elapsed", millis() - inicioRotina);

  switch (etapa) {
    case SAIR_DA_BASE:
      if (naEtapa > 800) { concluir(); entrar(IR_ATE_OBJETO); }
      break;

    case IR_ATE_OBJETO: {
      float d = lerDistanciaCm();
      ANX_PUT("auto.target", d);
      if (d < 15) { ANX_ACTION("parar"); concluir(); entrar(DECIDIR_LADO); }
      else if (naEtapa > 4000) {         // nunca chegou: algo deu errado
        ANX_ERROR("objeto nao encontrado");
        entrar(FIM);
        ANX_SESSION_END(ANX_RESULT_FAILURE);
      }
      break;
    }

    case DECIDIR_LADO: {
      bool esquerda = (millis() / 7) % 2;  // simulação
      ANX_PUT("auto.condition", esquerda);
      if (esquerda) ANX_DECISION("objeto a esquerda, contornar pela direita");
      else          ANX_DECISION("objeto a direita, contornar pela esquerda");
      concluir();
      entrar(CONTORNAR);
      break;
    }

    case CONTORNAR:
      if (naEtapa > 1500) { concluir(); entrar(VOLTAR); }
      break;

    case VOLTAR:
      if (naEtapa > 1200) {
        concluir();
        entrar(FIM);
        ANX_SESSION_END(ANX_RESULT_SUCCESS);
      }
      break;

    case FIM:
      break;
  }

  ANX_UPDATE();
}
