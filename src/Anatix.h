/*
 * Anatix — telemetria em tempo real para o RoboStage
 * ---------------------------------------------------
 * Envia métricas, eventos, estados e tempos de execução do robô pela
 * serial (cabo USB) para o computador, onde o Anatix analisa em tempo real.
 *
 * Fala dois protocolos; quem escolhe é o computador, no handshake:
 *   "ANX PING"       -> protocolo de texto v1 ($ANX,...*CK)  docs/PROTOCOLO.md
 *   "ATP PING <id>"  -> Anatix Telemetry Protocol 1.0 (JSON)  docs/ATP.md
 *
 * Princípios:
 *  - Custo quase zero quando o cabo NÃO está conectado: nada é enviado
 *    até o PC fazer o handshake.
 *  - Se o PC parar de responder (cabo removido), a telemetria se desliga
 *    sozinha após ANATIX_TIMEOUT_MS.
 *  - Nunca trava o loop: no ATP, os pacotes vão para um buffer circular de
 *    tamanho fixo (ANATIX_TX_BUFFER), esvaziado só com o espaço que a serial
 *    tem livre. Telemetria que não cabe é descartada e contada; eventos,
 *    estados e sessões esperam espaço.
 *  - Sem alocação dinâmica. Nomes ficam na Flash (F()) nas macros.
 *
 * Uso rápido (ATP):
 *   #include <Anatix.h>
 *   void setup() {
 *     Serial.begin(115200);
 *     ANX_BEGIN(Serial, "MeuRobo");
 *     ANX_SESSION_START("Seguidor de linha");
 *   }
 *   void loop() {
 *     ANX_PUT("sensor.left", esq);        // vai no próximo lote de telemetria
 *     ANX_PUT("pid.output", correcao);
 *     ANX_WARNING("refletancia baixa");    // evento com nível
 *     ANX_UPDATE();                        // 1x por loop (obrigatório)
 *   }
 *
 * Configuração: defina ANTES do #include, no próprio sketch.
 *   #define ANATIX_DISABLE    remove TODO o código de telemetria (competição)
 *   #define ANATIX_NO_ATP     só o protocolo v1 (economiza ~8 KB de Flash e
 *                             ~600 B de RAM no Uno)
 */
#ifndef ANATIX_H
#define ANATIX_H

#include <Arduino.h>

#define ANATIX_PROTOCOL_VERSION 1          // protocolo de texto $ANX
#define ANATIX_ATP_VERSION      "atp/1.0"  // Anatix Telemetry Protocol
#define ANATIX_SDK_VERSION      "0.2.0"

// ---- Configuração (pode ser redefinida antes do #include) -----------------
#if defined(__AVR_ATmega2560__) || defined(__AVR_ATmega1280__)
  #define ANATIX__BIG_AVR 1
#endif

#ifndef ANATIX_MAX_CHANNELS                // métricas _EVERY + estados + seções
  #if defined(__AVR__) && !defined(ANATIX__BIG_AVR)
    #define ANATIX_MAX_CHANNELS 8
  #else
    #define ANATIX_MAX_CHANNELS 32
  #endif
#endif

#ifndef ANATIX_MAX_VARS                    // variáveis distintas em put() (ATP)
  #if defined(ANATIX__BIG_AVR)
    #define ANATIX_MAX_VARS 24
  #elif defined(__AVR__)
    #define ANATIX_MAX_VARS 10
  #else
    #define ANATIX_MAX_VARS 32
  #endif
#endif

#ifndef ANATIX_MAX_SCHEMA                  // variáveis declaradas (ATP)
  #if defined(ANATIX__BIG_AVR)
    #define ANATIX_MAX_SCHEMA 16
  #elif defined(__AVR__)
    #define ANATIX_MAX_SCHEMA 6
  #else
    #define ANATIX_MAX_SCHEMA 24
  #endif
#endif

#ifndef ANATIX_MAX_META                    // metadados (ATP)
  #if defined(__AVR__) && !defined(ANATIX__BIG_AVR)
    #define ANATIX_MAX_META 4
  #else
    #define ANATIX_MAX_META 8
  #endif
#endif

#ifndef ANATIX_TX_BUFFER                   // buffer de envio do ATP (bytes)
  #if defined(ANATIX__BIG_AVR)
    #define ANATIX_TX_BUFFER 512
  #elif defined(__AVR__)
    #define ANATIX_TX_BUFFER 256
  #else
    #define ANATIX_TX_BUFFER 1024
  #endif
#endif

#ifndef ANATIX_TELEMETRY_HZ                // lotes de telemetria por segundo (ATP)
  #if defined(__AVR__) && !defined(ANATIX__BIG_AVR)
    #define ANATIX_TELEMETRY_HZ 10
  #else
    #define ANATIX_TELEMETRY_HZ 20
  #endif
#endif

#ifndef ANATIX_TIMEOUT_MS
  #define ANATIX_TIMEOUT_MS 2000           // sem PING por esse tempo => desconecta
#endif

#ifndef ANATIX_REPORT_MS
  #define ANATIX_REPORT_MS 250             // relatórios agregados / heartbeat
#endif

#ifndef ANATIX_RX_BUFFER
  #define ANATIX_RX_BUFFER 32              // tamanho máx. de um comando vindo do PC
#endif

#ifndef ANATIX_FRAME_RESERVE
  #define ANATIX_FRAME_RESERVE 48          // v1: bytes livres exigidos no TX p/ enviar
#endif

#if ANATIX_TX_BUFFER > 65535 || ANATIX_TX_BUFFER < 128
  #error "ANATIX_TX_BUFFER deve ficar entre 128 e 65535"
#endif
#if ANATIX_MAX_CHANNELS > 120
  #error "ANATIX_MAX_CHANNELS deve ser no maximo 120"
#endif

typedef void (*AnatixLineHandler)(const char *line);

enum AnatixProtocol : uint8_t { ANX_PROTOCOL_V1 = 0, ANX_PROTOCOL_ATP = 1 };

// Níveis de evento (ATP, "Event Timeline").
enum AnatixLevel : uint8_t {
  ANX_LEVEL_INFO = 0,
  ANX_LEVEL_STATE,
  ANX_LEVEL_WARNING,
  ANX_LEVEL_ERROR,
  ANX_LEVEL_DECISION,
  ANX_LEVEL_ACTION,
  ANX_LEVEL_SUCCESS,
  ANX_LEVEL_MARKER
};

// Resultado de uma sessão.
enum AnatixResult : uint8_t {
  ANX_RESULT_NOT_EVALUATED = 0,
  ANX_RESULT_SUCCESS,
  ANX_RESULT_FAILURE,
  ANX_RESULT_PARTIAL
};

// Tipo declarado de uma variável (schema).
enum AnatixVarType : uint8_t { ANX_TYPE_NUMBER = 0, ANX_TYPE_BOOLEAN, ANX_TYPE_STRING };

// Texto que pode estar na RAM ("abc") ou na Flash (F("abc")).
struct AnatixText {
  const char *p;
  bool flash;
  AnatixText() : p(nullptr), flash(false) {}
  AnatixText(decltype(nullptr)) : p(nullptr), flash(false) {}
  AnatixText(const char *s) : p(s), flash(false) {}
  AnatixText(const __FlashStringHelper *s)
      : p(reinterpret_cast<const char *>(s)), flash(true) {}
  char at(size_t i) const { return flash ? (char)pgm_read_byte(p + i) : p[i]; }
  bool empty() const { return !p || at(0) == '\0'; }
};

// Valor de put() ou de um evento.
struct AnatixValue {
  enum Kind : uint8_t { NONE = 0, DOUBLE, LONG, ULONG, BOOL, TEXT };
  uint8_t kind;
  union { double d; long l; unsigned long u; } n;
  AnatixText text;
};

class AnatixClass;

// Interface do motor ATP. O núcleo só fala com o motor por aqui, de modo
// que, sem ATP (ANATIX_NO_ATP), o linker descarta o motor inteiro.
class AnatixAtpBase {
public:
  virtual void attach(AnatixClass *core) = 0;
  virtual void connect() = 0;
  virtual void disconnect() = 0;
  virtual void flush() = 0;
  virtual void update(uint32_t nowMs) = 0;
  virtual void command(const char *cmd) = 0;
  virtual void put(AnatixText key, const AnatixValue &v) = 0;
  virtual void event(AnatixLevel level, AnatixText name, AnatixText msg,
                     const AnatixValue &v) = 0;
  virtual void sessionStart(AnatixText name) = 0;
  virtual void sessionEnd(AnatixResult result, uint32_t durationMs) = 0;
  virtual void declare(AnatixText key, AnatixText label, AnatixText unit,
                       AnatixText group, AnatixVarType type) = 0;
  virtual void metadata(AnatixText key, AnatixText value) = 0;
  virtual void setTelemetryRate(uint8_t hz) = 0;
  virtual void resetStats() = 0;
};

// Motor ATP. Os buffers ficam em AnatixAtpStorage<> (abaixo), instanciado no
// sketch, para que os #define de configuração do sketch valham.
class AnatixAtpEngine : public AnatixAtpBase {
public:
  struct Var {
    const char *key;
    uint32_t hash;
    union { double d; long l; unsigned long u; const char *s; } v;
    uint8_t type;      // AnatixValue::Kind (NONE = livre)
    uint8_t flags;
  };
  struct Decl { AnatixText key, label, unit, group; uint8_t type; };
  struct Meta { AnatixText key, value; };

  AnatixAtpEngine(uint8_t *tx, uint16_t txSize, Var *vars, uint8_t nVars,
                  Decl *decl, uint8_t nDecl, Meta *meta, uint8_t nMeta,
                  uint8_t hz)
      : _tx(tx), _txSize(txSize), _vars(vars), _nVars(nVars), _decl(decl),
        _nDecl(nDecl), _meta(meta), _nMeta(nMeta), _hz(hz) {}

  void attach(AnatixClass *core) override;
  void connect() override;
  void disconnect() override;
  void flush() override;
  void update(uint32_t nowMs) override;
  void command(const char *cmd) override;
  void put(AnatixText key, const AnatixValue &v) override;
  void event(AnatixLevel level, AnatixText name, AnatixText msg,
             const AnatixValue &v) override;
  void sessionStart(AnatixText name) override;
  void sessionEnd(AnatixResult result, uint32_t durationMs) override;
  void declare(AnatixText key, AnatixText label, AnatixText unit,
               AnatixText group, AnatixVarType type) override;
  void metadata(AnatixText key, AnatixText value) override;
  void setTelemetryRate(uint8_t hz) override;
  void resetStats() override;

private:
  class Sink : public Print {     // grava no buffer (com limite) ou envia direto
  public:
    enum Mode : uint8_t { RING, DIRECT };
    AnatixAtpEngine *owner = nullptr;
    Mode mode = RING;
    bool overflow = false;          // passou do limite: a escrita será desfeita
    uint16_t limit = 0;
    size_t write(uint8_t b) override;
    using Print::write;
  };
  friend class Sink;
  struct Mark { uint16_t len, peak; };   // ponto de retorno no buffer

  template <typename Body> bool packet(bool force, Body body);
  void mark(Mark &m, uint16_t limit);
  void rollback(const Mark &m);
  void push(uint8_t b);
  void pump(bool all);
  Var *var(AnatixText key, bool create);
  void markAllDirty();
  void dueAllDirty();
  void flushTelemetry();
  void sendHeartbeat(uint32_t nowMs);
  void trySendHeartbeat();
  void flushSections();
  int8_t heartbeatPacket(bool withCore);
  void hello();
  void schema(int8_t only);
  void meta(int8_t only);
  void pong(long id);
  void jEnvelope(const __FlashStringHelper *type);
  void jStr(AnatixText t);
  void jKey(const __FlashStringHelper *k);
  void jU32(uint32_t v);
  void jI32(long v);
  void jNum(double v);
  void jVar(const Var &v);
  void jValue(const AnatixValue &v);

  AnatixClass *_core = nullptr;
  Sink _sink;
  uint8_t *_tx;
  uint16_t _txSize;
  Var *_vars;
  uint8_t _nVars;
  Decl *_decl;
  uint8_t _nDecl;
  Meta *_meta;
  uint8_t _nMeta;
  uint8_t _hz;
  uint16_t _txHead = 0, _txLen = 0, _txPeak = 0;
  uint32_t _seq = 0;
  uint32_t _pktMs = 0;
  uint32_t _lastTelemetryMs = 0;
  uint32_t _sessSamples = 0;
  bool _telemetryDue = false;
  bool _sectionsDue = false;
  bool _hbDue = false;
  bool _varsFull = false;
  uint8_t _rr = 0;                 // rodízio das variáveis na telemetria
  struct { uint32_t hz, avg, mx; long ram; uint16_t drops, used, peak; } _hb = {0, 0, 0, 0, 0, 0, 0};
};

template <uint16_t TX, uint8_t NV, uint8_t ND, uint8_t NM, uint8_t HZ>
class AnatixAtpStorage : public AnatixAtpEngine {
public:
  AnatixAtpStorage()
      : AnatixAtpEngine(_txb, TX, _vb, NV, _db, ND, _mb, NM, HZ) {}
private:
  uint8_t _txb[TX];
  Var _vb[NV];
  Decl _db[ND];
  Meta _mb[NM];
};

// Motor ATP padrão do sketch (um só, criado na primeira chamada).
inline AnatixAtpBase *anatixDefaultAtp();

class AnatixClass {
public:
  // requireHandshake=false envia sempre, no protocolo `proto`
  // (útil para ver no Serial Monitor sem o aplicativo).
  void begin(Stream &port, const char *robotName = "robo",
             bool requireHandshake = true,
             AnatixProtocol proto = ANX_PROTOCOL_V1) {
    beginWith(port, robotName, requireHandshake, proto, anatixDefaultAtp());
  }
  void beginWith(Stream &port, const char *robotName, bool requireHandshake,
                 AnatixProtocol proto, AnatixAtpBase *atp);

  // Chamar uma vez por loop(): lê comandos do PC, mede o loop, envia a
  // telemetria acumulada e os relatórios periódicos.
  void update();

  bool connected() const { return _connected; }
  AnatixProtocol protocol() const { return (AnatixProtocol)_mode; }
  bool atpAvailable() const { return _atp != nullptr; }

  // ---- Variáveis (ATP: em lote; v1: frame V/S na hora) --------------------
  // Guarda o valor mais recente; update() envia as variáveis alteradas em
  // pacotes de telemetria, na frequência de setTelemetryRate().
  // Textos (const char*) precisam continuar existindo até o envio: use
  // textos fixos ou variáveis globais.
  void put(AnatixText key, double v);
  void put(AnatixText key, float v)         { put(key, (double)v); }
  void put(AnatixText key, int v)           { put(key, (long)v); }
  void put(AnatixText key, unsigned int v)  { put(key, (unsigned long)v); }
  void put(AnatixText key, long v);
  void put(AnatixText key, unsigned long v);
  void put(AnatixText key, bool v);
  void put(AnatixText key, const char *text)               { putText(key, AnatixText(text)); }
  void put(AnatixText key, const __FlashStringHelper *text) { putText(key, AnatixText(text)); }

  // ---- Sessões ---------------------------------------------------------------
  void startSession(AnatixText name);
  void endSession(AnatixResult result = ANX_RESULT_NOT_EVALUATED);
  bool inSession() const { return _sessActive; }
  const char *sessionId() const { return _sessActive ? _sid : ""; }

  // ---- Eventos com nível -------------------------------------------------------
  void event(AnatixLevel level, AnatixText message);
  void event(AnatixLevel level, AnatixText name, long value);

  // ---- Schema e metadados (só ATP) -------------------------------------------
  void declare(AnatixText key, AnatixText label, AnatixText unit = AnatixText(),
               AnatixText group = AnatixText(),
               AnatixVarType type = ANX_TYPE_NUMBER);
  void metadata(AnatixText key, AnatixText value);

  // ---- API clássica (v1 e ATP) -------------------------------------------------
  // Métricas numéricas. intervalMs > 0 limita a frequência de envio.
  void value(const __FlashStringHelper *name, float v,         uint16_t intervalMs = 0);
  void value(const __FlashStringHelper *name, double v,        uint16_t intervalMs = 0);
  void value(const __FlashStringHelper *name, int v,           uint16_t intervalMs = 0);
  void value(const __FlashStringHelper *name, unsigned int v,  uint16_t intervalMs = 0);
  void value(const __FlashStringHelper *name, long v,          uint16_t intervalMs = 0);
  void value(const __FlashStringHelper *name, unsigned long v, uint16_t intervalMs = 0);

  // Evento pontual (ex.: "colisao", "linha_perdida"). No ATP: nível "info".
  void event(const __FlashStringHelper *name, long data = 0);

  // Máquina de estados: só transmite quando o estado muda.
  // No ATP: evento de nível "state" + variável de texto com o nome da máquina.
  void state(const __FlashStringHelper *machine, const __FlashStringHelper *st);

  // Cronometragem de trechos de código (agregada: média, máximo, contagem).
  void sectionBegin(const __FlashStringHelper *name);
  void sectionEnd(const __FlashStringHelper *name);

  // Mensagem de texto livre. No ATP: evento "info" com "message".
  void log(const char *msg);
  void log(const __FlashStringHelper *msg);

  // Linhas recebidas na serial que não são comandos do Anatix
  // (para quem também usa a Serial para outros comandos).
  void setLineHandler(AnatixLineHandler h) { _lineHandler = h; }

  // Período dos relatórios agregados (v1) / heartbeat (ATP).
  void setReportPeriod(uint16_t ms) { _reportMs = ms ? ms : 1; }

  // ATP: envia já tudo o que está na fila (espera a serial). Chame antes de
  // um Serial.print() do seu programa, para ele não cortar um pacote ao meio.
  void flush() { if (_atp && _connected && _mode == ANX_PROTOCOL_ATP) _atp->flush(); }

  // Lotes de telemetria por segundo no ATP (1 a 100).
  void setTelemetryRate(uint8_t hz) { if (_atp) _atp->setTelemetryRate(hz); }

private:
  friend class AnatixAtpEngine;
  enum Kind : uint8_t { K_FREE = 0, K_VALUE, K_STATE, K_SECTION };

  struct Channel {
    uint32_t key;        // hash do nome
    uint32_t a;          // VALUE: último envio (ms) | STATE: hash do estado | SECTION: início (us)
    uint32_t sumUs;      // SECTION: soma das durações no período
    uint32_t maxUs;      // SECTION: maior duração no período
    uint16_t count;      // SECTION: execuções no período
    const __FlashStringHelper *name;
    Kind kind;
  };

  class Out : public Print {        // v1: Print que calcula checksum XOR
  public:
    Stream *port = nullptr;
    uint8_t ck = 0;
    size_t write(uint8_t b) override { ck ^= b; return port->write(b); }
    using Print::write;
  };

  Channel *slot(AnatixText name, Kind kind, bool create);
  static uint32_t hashT(AnatixText t);
  bool rateOk(const __FlashStringHelper *name, uint16_t intervalMs);
  bool frameBegin(char type, bool force = false);  // false => não enviado
  void frameEnd();
  void outText(AnatixText t);
  void sendHello();
  void sendReports(uint32_t nowMs);
  void handleLine(char *line);
  void connect(uint8_t mode);
  void disconnect();
  void resetStats();
  void putValue(AnatixText key, const AnatixValue &v);
  void putText(AnatixText key, AnatixText text);
  void emitEvent(AnatixLevel level, AnatixText name, AnatixText msg, const AnatixValue &v);
  void countDrop() { if (_drops < 0xFFFF) _drops++; }
  static const __FlashStringHelper *levelName(AnatixLevel l);
  static const __FlashStringHelper *resultName(AnatixResult r);
  static const char *boardName();
  static long freeRam();

  Stream *_port = nullptr;
  Out _out;
  AnatixAtpBase *_atp = nullptr;
  const char *_robotName = "robo";
  bool _requireHandshake = true;
  bool _connected = false;
  bool _txCheck = false;               // a porta informa espaço livre no TX?
  uint8_t _mode = ANX_PROTOCOL_V1;
  uint32_t _lastPingMs = 0;
  uint32_t _lastReportMs = 0;
  uint16_t _reportMs = ANATIX_REPORT_MS;

  // Estatísticas do loop
  uint32_t _lastLoopUs = 0;
  uint32_t _loopSumUs = 0;
  uint32_t _loopMaxUs = 0;
  uint32_t _loopCount = 0;
  uint16_t _drops = 0;
  bool _channelsFull = false;

  char _rx[ANATIX_RX_BUFFER];
  uint8_t _rxLen = 0;
  AnatixLineHandler _lineHandler = nullptr;

  Channel _ch[ANATIX_MAX_CHANNELS];

  // Sessão
  bool _sessActive = false;
  AnatixText _sessName;
  char _sid[14];
  uint16_t _sessNonce = 0;
  uint16_t _sessCounter = 0;
  uint32_t _sessStartMs = 0;
  uint32_t _sessEvents = 0;
};

#ifndef ANATIX_NO_ATP
inline AnatixAtpBase *anatixDefaultAtp() {
  static AnatixAtpStorage<ANATIX_TX_BUFFER, ANATIX_MAX_VARS, ANATIX_MAX_SCHEMA,
                          ANATIX_MAX_META, ANATIX_TELEMETRY_HZ> atp;
  return &atp;
}
#else
inline AnatixAtpBase *anatixDefaultAtp() { return nullptr; }
#endif

// Mede o tempo de um bloco {} automaticamente (RAII).
class AnatixScope {
public:
  explicit AnatixScope(const __FlashStringHelper *n);
  ~AnatixScope();
private:
  const __FlashStringHelper *_n;
};

extern AnatixClass Anatix;

// ---- Macros (use estas no código do robô) ---------------------------------
#define ANX_CAT2(a, b) a##b
#define ANX_CAT(a, b) ANX_CAT2(a, b)

#ifndef ANATIX_DISABLE
  #define ANX_BEGIN(port, name)          Anatix.begin(port, name)
  #define ANX_UPDATE()                   Anatix.update()
  #define ANX_VALUE(name, v)             Anatix.value(F(name), (v))
  #define ANX_VALUE_EVERY(name, v, ms)   Anatix.value(F(name), (v), (ms))
  #define ANX_EVENT(name)                Anatix.event(F(name))
  #define ANX_EVENT_DATA(name, data)     Anatix.event(F(name), (long)(data))
  #define ANX_STATE(machine, st)         Anatix.state(F(machine), F(st))
  #define ANX_SECTION_BEGIN(name)        Anatix.sectionBegin(F(name))
  #define ANX_SECTION_END(name)          Anatix.sectionEnd(F(name))
  #define ANX_SCOPE(name)                AnatixScope ANX_CAT(_anxScope, __LINE__)(F(name))
  #define ANX_LOG(msg)                   Anatix.log(F(msg))
  // ATP
  #define ANX_PUT(key, v)                Anatix.put(F(key), (v))
  #define ANX_SESSION_START(name)        Anatix.startSession(F(name))
  #define ANX_SESSION_END(result)        Anatix.endSession(result)
  #define ANX_INFO(msg)                  Anatix.event(ANX_LEVEL_INFO, F(msg))
  #define ANX_WARNING(msg)               Anatix.event(ANX_LEVEL_WARNING, F(msg))
  #define ANX_ERROR(msg)                 Anatix.event(ANX_LEVEL_ERROR, F(msg))
  #define ANX_DECISION(msg)              Anatix.event(ANX_LEVEL_DECISION, F(msg))
  #define ANX_ACTION(msg)                Anatix.event(ANX_LEVEL_ACTION, F(msg))
  #define ANX_SUCCESS(msg)               Anatix.event(ANX_LEVEL_SUCCESS, F(msg))
  #define ANX_MARKER(msg)                Anatix.event(ANX_LEVEL_MARKER, F(msg))
  #define ANX_EVENT_LEVEL(lvl, name, v)  Anatix.event((lvl), F(name), (long)(v))
  #define ANX_DECLARE(key, label, unit, group) \
          Anatix.declare(F(key), F(label), F(unit), F(group), ANX_TYPE_NUMBER)
  #define ANX_DECLARE_BOOL(key, label, group) \
          Anatix.declare(F(key), F(label), AnatixText(), F(group), ANX_TYPE_BOOLEAN)
  #define ANX_DECLARE_TEXT(key, label, group) \
          Anatix.declare(F(key), F(label), AnatixText(), F(group), ANX_TYPE_STRING)
  #define ANX_META(key, value)           Anatix.metadata(F(key), F(value))
#else
  #define ANX_BEGIN(port, name)          ((void)0)
  #define ANX_UPDATE()                   ((void)0)
  #define ANX_VALUE(name, v)             ((void)0)
  #define ANX_VALUE_EVERY(name, v, ms)   ((void)0)
  #define ANX_EVENT(name)                ((void)0)
  #define ANX_EVENT_DATA(name, data)     ((void)0)
  #define ANX_STATE(machine, st)         ((void)0)
  #define ANX_SECTION_BEGIN(name)        ((void)0)
  #define ANX_SECTION_END(name)          ((void)0)
  #define ANX_SCOPE(name)                ((void)0)
  #define ANX_LOG(msg)                   ((void)0)
  #define ANX_PUT(key, v)                ((void)0)
  #define ANX_SESSION_START(name)        ((void)0)
  #define ANX_SESSION_END(result)        ((void)0)
  #define ANX_INFO(msg)                  ((void)0)
  #define ANX_WARNING(msg)               ((void)0)
  #define ANX_ERROR(msg)                 ((void)0)
  #define ANX_DECISION(msg)              ((void)0)
  #define ANX_ACTION(msg)                ((void)0)
  #define ANX_SUCCESS(msg)               ((void)0)
  #define ANX_MARKER(msg)                ((void)0)
  #define ANX_EVENT_LEVEL(lvl, name, v)  ((void)0)
  #define ANX_DECLARE(key, label, unit, group) ((void)0)
  #define ANX_DECLARE_BOOL(key, label, group)  ((void)0)
  #define ANX_DECLARE_TEXT(key, label, group)  ((void)0)
  #define ANX_META(key, value)           ((void)0)
#endif

#endif // ANATIX_H
