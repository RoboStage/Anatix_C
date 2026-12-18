// Testes do Anatix Telemetry Protocol (ATP 1.0) no PC, com o Arduino
// simulado desta pasta. Rode com:  make -C extras/test
#include "Arduino.h"
#include "Anatix.h"
#include <vector>
#include <ctype.h>

uint32_t g_us = 1;
static void tick(uint32_t us) { g_us += us; }

// Serial falsa. Com `limited`, availableForWrite() diminui a cada byte
// escrito e só volta a crescer com drain(), como uma UART de verdade.
struct FakeSerial : Stream {
  std::string out, in;
  size_t pos = 0;
  int free_ = 1000;
  bool limited = false;
  bool overflow = false;         // escreveu mais do que havia de espaço
  size_t write(uint8_t c) override {
    if (limited) { if (free_ <= 0) overflow = true; else free_--; }
    out += (char)c;
    return 1;
  }
  int availableForWrite() override { return free_; }
  int available() override { return (int)(in.size() - pos); }
  int read() override { return pos < in.size() ? (uint8_t)in[pos++] : -1; }
  void drain(int n, int cap) { free_ += n; if (free_ > cap) free_ = cap; }
} S;

static int falhas = 0;
#define CHECK(cond, msg)                                       \
  do {                                                         \
    if (cond) printf("  ok    %s\n", msg);                     \
    else { printf("  FALHA %s\n", msg); falhas++; }            \
  } while (0)

// ---- JSON mínimo (só valida) ----------------------------------------------
struct J {
  const char *p;
  void ws() { while (*p == ' ' || *p == '\t') p++; }
  bool lit(const char *s) { size_t n = strlen(s); if (strncmp(p, s, n)) return false; p += n; return true; }
  bool str() {
    if (*p++ != '"') return false;
    while (*p && *p != '"') {
      if ((unsigned char)*p < 0x20) return false;
      if (*p == '\\') {
        p++;
        if (*p == 'u') { for (int i = 1; i <= 4; i++) if (!isxdigit((unsigned char)p[i])) return false; p += 5; continue; }
        if (!strchr("\"\\/bfnrt", *p)) return false;
      }
      p++;
    }
    return *p++ == '"';
  }
  bool num() {
    const char *s = p;
    if (*p == '-') p++;
    if (!isdigit((unsigned char)*p)) return false;
    while (isdigit((unsigned char)*p)) p++;
    if (*p == '.') { p++; if (!isdigit((unsigned char)*p)) return false; while (isdigit((unsigned char)*p)) p++; }
    return p > s;
  }
  bool val() {
    ws();
    if (*p == '{') { p++; ws(); if (*p == '}') { p++; return true; }
      for (;;) { ws(); if (!str()) return false; ws(); if (*p++ != ':') return false; if (!val()) return false; ws();
        if (*p == ',') { p++; continue; } return *p++ == '}'; } }
    if (*p == '[') { p++; ws(); if (*p == ']') { p++; return true; }
      for (;;) { if (!val()) return false; ws(); if (*p == ',') { p++; continue; } return *p++ == ']'; } }
    if (*p == '"') return str();
    if (lit("true") || lit("false") || lit("null")) return true;
    return num();
  }
};
static bool jsonValido(const std::string &s) { J j{s.c_str()}; if (!j.val()) return false; j.ws(); return *j.p == 0; }

static std::vector<std::string> linhas(const std::string &s) {
  std::vector<std::string> v;
  size_t a = 0, b;
  while ((b = s.find('\n', a)) != std::string::npos) { v.push_back(s.substr(a, b - a)); a = b + 1; }
  return v;
}
static bool contem(const std::string &s, const char *sub) { return s.find(sub) != std::string::npos; }
static bool tipo(const std::string &l, const char *t) {
  return contem(l, (std::string("\"type\":\"") + t + "\"").c_str());
}
static long campo(const std::string &l, const char *nome) {
  size_t i = l.find(std::string("\"") + nome + "\":");
  if (i == std::string::npos) return -999;
  return strtol(l.c_str() + i + strlen(nome) + 3, nullptr, 10);
}
static std::vector<std::string> pega(const std::vector<std::string> &v, const char *t) {
  std::vector<std::string> r;
  for (auto &l : v) if (tipo(l, t)) r.push_back(l);
  return r;
}
static std::vector<std::string> saida() { auto v = linhas(S.out); S.out.clear(); return v; }

static void roda(int voltas, uint32_t usPorVolta) {
  for (int i = 0; i < voltas; i++) { ANX_UPDATE(); tick(usPorVolta); }
}

int main() {
  printf("Anatix ATP — testes\n");

  // ---- Handshake e hello ---------------------------------------------------
  Anatix.begin(S, "Robo \"01\"");
  ANX_DECLARE("gyro.heading", "Orientação", "deg", "Navigation");
  ANX_DECLARE_TEXT("auto.state", "Estado autônomo", "Autonomous");
  ANX_META("codeVersion", "v1.4");
  ANX_META("profile", "navigation");
  roda(10, 1000);
  ANX_PUT("x", 1);
  CHECK(S.out.empty(), "nada e enviado sem handshake");

  S.in += "ATP PING 7\n";
  ANX_UPDATE();
  auto v = saida();
  bool validos = !v.empty();
  for (auto &l : v) if (!jsonValido(l)) { validos = false; printf("        invalido: %s\n", l.c_str()); }
  CHECK(validos, "conexao ATP: todas as linhas sao JSON valido");
  CHECK(v.size() >= 4 && tipo(v[0], "hello"), "hello e o primeiro pacote");
  CHECK(contem(v[0], "\"protocol\":\"atp/1.0\"") && contem(v[0], "\"deviceId\":\"Robo \\\"01\\\"\""),
        "envelope com protocolo e deviceId escapado");
  CHECK(contem(v[0], "\"sdk\":\"anatix-arduino/0.2.0\"") && contem(v[0], "\"telemetryHz\":20")
        && contem(v[0], "\"session\":null"), "hello com sdk, telemetryHz e session");
  CHECK(pega(v, "schema").size() == 1 && contem(pega(v, "schema")[0], "\"unit\":\"deg\"")
        && contem(pega(v, "schema")[0], "\"type\":\"string\""), "schema com as variaveis declaradas");
  CHECK(pega(v, "metadata").size() == 1 && contem(pega(v, "metadata")[0], "\"codeVersion\":\"v1.4\""),
        "metadata enviado ao conectar");
  auto pong = pega(v, "pong");
  CHECK(pong.size() == 1 && campo(pong[0], "id") == 7, "pong responde com o mesmo id");
  bool seqOk = true;
  for (size_t i = 0; i < v.size(); i++) if (campo(v[i], "sequence") != (long)i) seqOk = false;
  CHECK(seqOk, "sequence comeca em 0 e sobe de 1 em 1");

  // ---- Telemetria em lote ----------------------------------------------------
  for (int i = 0; i < 1000; i++) {            // 1 s a 1 kHz
    ANX_PUT("sensor.left", 40 + i % 5);
    ANX_PUT("pid.output", -12.4f);
    ANX_PUT("line.found", i % 2 == 0);
    ANX_PUT("auto.state", "seguir_linha");
    ANX_PUT("ruim", (double)NAN);
    { ANX_SCOPE("pid"); tick(200); }
    ANX_UPDATE();
    tick(800);
    if (i % 400 == 0) S.in += "ATP PING 8\n";
  }
  v = saida();
  validos = true;
  for (auto &l : v) if (!jsonValido(l)) { validos = false; printf("        invalido: %s\n", l.c_str()); }
  CHECK(validos, "telemetria: todas as linhas sao JSON valido");
  auto tel = pega(v, "telemetry");
  CHECK(tel.size() >= 19 && tel.size() <= 21, "~20 pacotes de telemetria por segundo (20 Hz)");
  CHECK(!tel.empty() && contem(tel[0], "\"pid.output\":-12.400") && contem(tel[0], "\"auto.state\":\"seguir_linha\"")
        && (contem(tel[0], "\"line.found\":true") || contem(tel[0], "\"line.found\":false")),
        "numeros, booleanos e textos no mesmo pacote");
  CHECK(!tel.empty() && contem(tel[0], "\"ruim\":null"), "NaN vira null");
  auto hb = pega(v, "heartbeat");
  int comLoop = 0, comPid = 0;
  long pidCount = 0, ultimoDrops = -1;
  for (auto &l : hb) {
    if (contem(l, "\"loop\":{\"hz\":")) { comLoop++; ultimoDrops = campo(l, "drops"); }
    if (contem(l, "\"pid\":{\"count\":")) { comPid++; pidCount += campo(l, "count"); }
  }
  CHECK(comLoop >= 3 && comPid >= 3, "heartbeat com loop; secoes no mesmo ou em heartbeat extra");
  CHECK(pidCount >= (long)comPid * 249, "cada heartbeat reporta todas as execucoes do periodo (~250)");
  CHECK(ultimoDrops == 0, "sem descartes com banda sobrando");
  seqOk = true;
  for (size_t i = 1; i < v.size(); i++) if (campo(v[i], "sequence") != campo(v[i - 1], "sequence") + 1) seqOk = false;
  CHECK(seqOk, "sequence sem lacunas quando nada e descartado");

  // ---- Eventos e estados -------------------------------------------------------
  ANX_WARNING("refletancia abaixo do limite");
  ANX_EVENT_DATA("obstaculo", 18);
  ANX_EVENT_LEVEL(ANX_LEVEL_DECISION, "desvio", -1);
  ANX_STATE("modo", "seguindo");
  ANX_STATE("modo", "seguindo");
  ANX_STATE("modo", "desviando");
  ANX_LOG("texto com \"aspas\"\ne quebra");
  roda(60, 1000);
  v = saida();
  validos = true;
  for (auto &l : v) if (!jsonValido(l)) { validos = false; printf("        invalido: %s\n", l.c_str()); }
  CHECK(validos, "eventos: todas as linhas sao JSON valido");
  auto ev = pega(v, "event");
  CHECK(ev.size() == 6, "6 eventos (estado repetido nao conta)");
  CHECK(ev.size() > 0 && contem(ev[0], "\"level\":\"warning\"") && contem(ev[0], "\"message\":\"refletancia abaixo do limite\""),
        "nivel warning com mensagem");
  CHECK(ev.size() > 1 && contem(ev[1], "\"level\":\"info\"") && contem(ev[1], "\"name\":\"obstaculo\"") && campo(ev[1], "value") == 18,
        "ANX_EVENT_DATA vira info com name e value");
  CHECK(ev.size() > 2 && contem(ev[2], "\"level\":\"decision\""), "nivel decision");
  CHECK(ev.size() > 4 && contem(ev[4], "\"level\":\"state\"") && contem(ev[4], "\"value\":\"desviando\""),
        "ANX_STATE vira evento state");
  CHECK(ev.size() > 5 && contem(ev[5], "\\\"aspas\\\"\\u000Ae quebra"), "log escapa aspas e quebra de linha");
  bool modoVar = false;
  for (auto &l : pega(v, "telemetry")) if (contem(l, "\"modo\":\"desviando\"")) modoVar = true;
  CHECK(modoVar, "estado tambem aparece como variavel de texto");

  // ---- Sessão ------------------------------------------------------------------
  ANX_SESSION_START("Teste de navegacao");
  for (int i = 0; i < 300; i++) { ANX_PUT("gyro.heading", i * 0.5); ANX_UPDATE(); tick(1000); }
  ANX_SUCCESS("curva concluida");
  ANX_SESSION_END(ANX_RESULT_SUCCESS);
  ANX_PUT("gyro.heading", 1);
  roda(60, 1000);
  v = saida();
  auto ini = pega(v, "session_start"), fim = pega(v, "session_end");
  CHECK(ini.size() == 1 && contem(ini[0], "\"name\":\"Teste de navegacao\"") && contem(ini[0], "\"sessionId\":\""),
        "session_start com nome e sessionId");
  std::string sid;
  if (!ini.empty()) { size_t a = ini[0].find("\"sessionId\":\"") + 13; sid = ini[0].substr(a, ini[0].find('"', a) - a); }
  bool comSid = true;
  for (auto &l : pega(v, "telemetry")) {
    bool tem = contem(l, ("\"sessionId\":\"" + sid + "\"").c_str());
    if (campo(l, "sequence") < campo(fim.empty() ? l : fim[0], "sequence") && !tem) comSid = false;
  }
  CHECK(!sid.empty() && comSid, "pacotes da sessao levam o sessionId");
  CHECK(fim.size() == 1 && contem(fim[0], "\"result\":\"success\"") && campo(fim[0], "duration") >= 299
        && campo(fim[0], "samples") >= 5 && campo(fim[0], "events") == 1, "session_end com resultado, duracao, amostras e eventos");
  bool depoisSemSid = true;
  for (auto &l : pega(v, "telemetry"))
    if (!fim.empty() && campo(l, "sequence") > campo(fim[0], "sequence") && contem(l, "sessionId")) depoisSemSid = false;
  CHECK(depoisSemSid, "depois do fim, pacotes sem sessionId");
  CHECK(Anatix.connected() && !Anatix.inSession(), "fim de sessao nao desconecta");

  // ---- Lotes grandes são divididos -----------------------------------------
  static const char *chaves[] = {
    "motor.esquerdo.velocidade.medida", "motor.direito.velocidade.medida",
    "motor.esquerdo.posicao.angular", "motor.direito.posicao.angular",
    "mecanismo.elevador.erro.posicao", "mecanismo.garra.erro.posicao",
    "sensor.refletancia.esquerda.bruta", "sensor.refletancia.direita.bruta",
    "navegacao.giroscopio.orientacao", "navegacao.giroscopio.alvo" };
  for (int k = 0; k < 10; k++) Anatix.put(chaves[k], 1234.5 + k);
  roda(60, 1000);
  v = saida();
  tel = pega(v, "telemetry");
  bool cabem = true, todas = true;
  for (auto &l : tel) if (l.size() + 1 > ANATIX_TX_BUFFER) cabem = false;
  for (int k = 0; k < 10; k++) {
    bool achou = false;
    for (auto &l : tel) if (contem(l, chaves[k])) achou = true;
    if (!achou) todas = false;
  }
  CHECK(tel.size() >= (ANATIX_TX_BUFFER < 600 ? 2u : 1u) && cabem && todas, "variaveis demais: varios pacotes, todos dentro do buffer");

  // ---- Serial lenta: nunca bloqueia ----------------------------------------
  S.in += "ATP PING 9\n";                    // resposta sai antes de limitar a serial
  ANX_UPDATE();
  S.limited = true;
  S.free_ = 63;
  S.overflow = false;
  for (int i = 0; i < 2000; i++) {
    for (int k = 0; k < 6; k++) Anatix.put(chaves[k], i * 1.0 + k);
    ANX_UPDATE();
    tick(500);
    S.drain(2, 63);                         // ~4 kB/s, menos do que o robô quer enviar
  }
  CHECK(!S.overflow, "telemetria nunca escreve alem do espaco livre da serial");
  {
    auto lento = linhas(S.out);
    int hbLento = (int)pega(lento, "heartbeat").size();
    int menor = 1 << 30, maior = 0;
    for (int k = 0; k < 6; k++) {
      int n = 0;
      for (auto &l : pega(lento, "telemetry")) if (contem(l, chaves[k])) n++;
      if (n < menor) menor = n;
      if (n > maior) maior = n;
    }
    CHECK(hbLento >= 3, "com a serial saturada, o heartbeat continua saindo (~4/s)");
    CHECK(menor > 0 && maior <= menor * 2 + 2, "rodizio: nenhuma variavel fica de fora com banda curta");
  }
  S.limited = false;
  S.free_ = 1000;
  roda(60, 1000);
  v = saida();
  validos = true;
  for (auto &l : v) if (!jsonValido(l)) { validos = false; printf("        invalido: %s\n", l.c_str()); }
  CHECK(validos, "serial lenta: linhas continuam inteiras e validas");
  long descartes = 0;
  bool lacuna = false;
  for (auto &l : pega(v, "heartbeat")) descartes += campo(l, "drops");
  for (size_t i = 1; i < v.size(); i++) if (campo(v[i], "sequence") > campo(v[i - 1], "sequence") + 1) lacuna = true;
  CHECK(descartes > 0, "heartbeat informa os descartes");
  CHECK(lacuna || descartes > 0, "perdas aparecem como lacuna na sequence ou em drops");

  // ---- Comandos ----------------------------------------------------------------
  S.in += "ATP HZ 50\n";
  for (int i = 0; i < 1000; i++) { ANX_PUT("a", i); ANX_UPDATE(); tick(1000); if (i == 500) S.in += "ATP PING 10\n"; }
  v = saida();
  tel = pega(v, "telemetry");
  CHECK(tel.size() >= 48 && tel.size() <= 52, "ATP HZ 50 muda a frequencia da telemetria");

  S.in += "ATP PING\n";
  ANX_UPDATE();
  v = saida();
  CHECK(pega(v, "pong").size() == 1 && contem(pega(v, "pong")[0], "\"id\":null"), "PING sem id responde id null");

  S.in += "ATP HELLO\n";
  ANX_UPDATE();
  v = saida();
  CHECK(pega(v, "hello").size() == 1 && pega(v, "schema").size() == 1, "ATP HELLO reenvia hello e schema");

  // ---- Volta para o v1 sem reiniciar o robô ------------------------------
  S.in += "ANX PING\n";
  ANX_UPDATE();
  ANX_VALUE("dist", 12.5f);
  ANX_PUT("auto.state", "resgate");
  ANX_PUT("auto.state", "resgate");
  ANX_WARNING("bateria baixa");
  v = saida();
  CHECK(Anatix.protocol() == ANX_PROTOCOL_V1 && !v.empty() && v[0].compare(0, 7, "$ANX,H,") == 0,
        "ANX PING troca para o protocolo v1");
  CHECK([&] { for (auto &l : v) if (contem(l, ",dist,12.500*")) return true; return false; }(),
        "no v1, value continua virando frame V");
  int sFrames = 0;
  for (auto &l : v) if (l.compare(0, 7, "$ANX,S,") == 0 && contem(l, ",auto.state,resgate*")) sFrames++;
  CHECK(sFrames == 1, "no v1, put de texto vira frame S so quando muda");
  CHECK([&] { for (auto &l : v) if (contem(l, "$ANX,M,") && contem(l, "[warning] bateria baixa")) return true; return false; }(),
        "no v1, evento com nivel vira mensagem M");

  S.in += "ATP PING 11\n";
  ANX_UPDATE();
  v = saida();
  CHECK(Anatix.protocol() == ANX_PROTOCOL_ATP && !v.empty() && tipo(v[0], "hello"), "ATP PING volta para o ATP");

  // ---- Desconexão ------------------------------------------------------------
  S.in += "ATP STOP\n";
  ANX_UPDATE();
  saida();
  ANX_PUT("x", 1);
  ANX_WARNING("ninguem ouvindo");
  roda(10, 1000);
  CHECK(!Anatix.connected() && S.out.empty(), "ATP STOP para de transmitir");

  S.in += "ATP PING 12\n";
  ANX_UPDATE();
  roda(2100, 1000);
  saida();
  ANX_PUT("x", 1);
  roda(5, 1000);
  CHECK(!Anatix.connected() && S.out.empty(), "desliga sozinho apos o timeout");

  S.in += "ATP RATE 5\n";             // fora do intervalo e sem conexão: ignorado
  S.in += "ANX X\n";
  ANX_UPDATE();
  CHECK(S.out.empty(), "comandos sem conexao sao ignorados");

  printf(falhas ? "\n%d falha(s)\n" : "\nTodos os testes ATP passaram\n", falhas);
  return falhas ? 1 : 0;
}
