// Com ANATIX_NO_ATP o núcleo compila e liga SEM AnatixATP.cpp (o Makefile
// nem passa esse arquivo), "ATP PING" é ignorado e o v1 continua igual.
#define ANATIX_NO_ATP
#include "Arduino.h"
#include "Anatix.h"

uint32_t g_us = 1;

struct FakeSerial : Stream {
  std::string out, in;
  size_t pos = 0;
  size_t write(uint8_t c) override { out += (char)c; return 1; }
  int availableForWrite() override { return 1000; }
  int available() override { return (int)(in.size() - pos); }
  int read() override { return pos < in.size() ? (uint8_t)in[pos++] : -1; }
} S;

static int falhas = 0;
#define CHECK(cond, msg)                                       \
  do {                                                         \
    if (cond) printf("  ok    %s\n", msg);                     \
    else { printf("  FALHA %s\n", msg); falhas++; }            \
  } while (0)

int main() {
  printf("Anatix sem ATP — testes\n");
  ANX_BEGIN(S, "Uno");
  ANX_DECLARE("a", "A", "u", "g");          // sem efeito, mas compila
  ANX_META("codeVersion", "v1");
  CHECK(!Anatix.atpAvailable(), "ANATIX_NO_ATP: motor ATP ausente");

  S.in += "ATP PING 1\n";
  Anatix.update();
  CHECK(!Anatix.connected() && S.out.empty(), "ATP PING e ignorado (o PC volta para o v1)");

  S.in += "ANX PING\n";
  Anatix.update();
  ANX_PUT("dist", 12.5);
  ANX_PUT("modo", "seguir");
  ANX_SESSION_START("teste");
  ANX_WARNING("aviso");
  ANX_SESSION_END(ANX_RESULT_SUCCESS);
  CHECK(Anatix.connected() && S.out.find("$ANX,H,") == 0, "v1 conecta normalmente");
  CHECK(S.out.find(",dist,12.500*") != std::string::npos, "put numerico vira frame V");
  CHECK(S.out.find("$ANX,S,") != std::string::npos && S.out.find(",modo,seguir*") != std::string::npos,
        "put de texto vira frame S");
  CHECK(S.out.find("[sessao] inicio teste") != std::string::npos
        && S.out.find("[sessao] fim success") != std::string::npos, "sessao vira mensagem M");
  CHECK(S.out.find("[warning] aviso") != std::string::npos, "evento com nivel vira mensagem M");

  printf(falhas ? "\n%d falha(s)\n" : "\nTodos os testes sem ATP passaram\n", falhas);
  return falhas ? 1 : 0;
}
