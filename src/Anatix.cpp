/*
 * Anatix — núcleo
 *
 * Conexão, comandos, estatísticas do loop, canais (seções, estados, limites
 * de frequência), sessões e o protocolo de texto v1. O ATP fica em
 * AnatixATP.cpp e só entra no programa se o sketch usar (padrão).
 *
 * Protocolo v1 ("ANX PING"), uma linha ASCII por frame:
 *
 *   $ANX,<tipo>,<millis>,<campos...>*<CK>\n
 *
 *   CK = XOR (em hex, 2 dígitos) de todos os bytes entre '$' e '*'.
 *
 *   H  hello     $ANX,H,ms,<versao>,<robo>,<placa>,<periodo_ms>
 *   V  valor     $ANX,V,ms,<nome>,<valor>
 *   E  evento    $ANX,E,ms,<nome>,<dado>
 *   S  estado    $ANX,S,ms,<maquina>,<estado>
 *   T  tempo     $ANX,T,ms,<secao>,<execucoes>,<media_us>,<max_us>
 *   L  loop      $ANX,L,ms,<loops_por_s>,<media_us>,<max_us>,<ram_livre>,<descartes>
 *   M  mensagem  $ANX,M,ms,<texto>
 *
 *   Comandos: ANX PING | ANX HELLO | ANX STOP | ANX RATE <ms> | ANX RESET
 *
 * ATP 1.0 ("ATP PING <id>"): docs/ATP.md
 */
#include "Anatix.h"

#if defined(ESP32) || defined(ESP8266)
  #include <Esp.h>
#endif

AnatixClass Anatix;

static const char HEX_DIGITS[] = "0123456789ABCDEF";

// ---------------------------------------------------------------------------
// Utilidades
// ---------------------------------------------------------------------------

const char *AnatixClass::boardName() {
#if defined(__AVR_ATmega328P__)
  return "atmega328p";
#elif defined(__AVR_ATmega2560__)
  return "atmega2560";
#elif defined(__AVR_ATmega32U4__)
  return "atmega32u4";
#elif defined(__AVR__)
  return "avr";
#elif defined(ESP32)
  return "esp32";
#elif defined(ESP8266)
  return "esp8266";
#elif defined(ARDUINO_ARCH_RP2040)
  return "rp2040";
#elif defined(ARDUINO_ARCH_SAMD)
  return "samd";
#elif defined(ARDUINO_ARCH_RENESAS)
  return "renesas";
#elif defined(ARDUINO_ARCH_STM32)
  return "stm32";
#else
  return "desconhecida";
#endif
}

long AnatixClass::freeRam() {
#if defined(__AVR__)
  extern int __heap_start, *__brkval;
  int topo;
  return (long)((int)&topo - (__brkval == 0 ? (int)&__heap_start : (int)__brkval));
#elif defined(ESP32) || defined(ESP8266)
  return (long)ESP.getFreeHeap();
#else
  return -1;
#endif
}

// FNV-1a sobre um texto na RAM ou na Flash (mesmo hash para o mesmo conteúdo).
uint32_t AnatixClass::hashT(AnatixText t) {
  uint32_t h = 2166136261UL;
  if (t.p) {
    for (size_t i = 0;; i++) {
      uint8_t c = (uint8_t)t.at(i);
      if (!c) break;
      h ^= c;
      h *= 16777619UL;
    }
  }
  return h ? h : 1;  // 0 é reservado para "livre"
}

const __FlashStringHelper *AnatixClass::levelName(AnatixLevel l) {
  switch (l) {
    case ANX_LEVEL_STATE:    return F("state");
    case ANX_LEVEL_WARNING:  return F("warning");
    case ANX_LEVEL_ERROR:    return F("error");
    case ANX_LEVEL_DECISION: return F("decision");
    case ANX_LEVEL_ACTION:   return F("action");
    case ANX_LEVEL_SUCCESS:  return F("success");
    case ANX_LEVEL_MARKER:   return F("marker");
    default:                 return F("info");
  }
}

const __FlashStringHelper *AnatixClass::resultName(AnatixResult r) {
  switch (r) {
    case ANX_RESULT_SUCCESS: return F("success");
    case ANX_RESULT_FAILURE: return F("failure");
    case ANX_RESULT_PARTIAL: return F("partial");
    default:                 return F("not_evaluated");
  }
}

static AnatixValue makeValue(uint8_t kind) {
  AnatixValue v;
  v.kind = kind;
  v.n.u = 0;
  v.text = AnatixText();
  return v;
}

// ---------------------------------------------------------------------------
// Ciclo de vida
// ---------------------------------------------------------------------------

void AnatixClass::beginWith(Stream &port, const char *robotName, bool requireHandshake,
                            AnatixProtocol proto, AnatixAtpBase *atp) {
  _port = &port;
  _out.port = &port;
  _atp = atp;
  _robotName = robotName ? robotName : "robo";
  _requireHandshake = requireHandshake;
  // Algumas portas não informam o espaço livre no TX (retornam 0).
  _txCheck = port.availableForWrite() > 0;
  _rxLen = 0;
  for (uint8_t i = 0; i < ANATIX_MAX_CHANNELS; i++) _ch[i].kind = K_FREE;
  _connected = false;
  _sessActive = false;
  if (_atp) _atp->attach(this);
  if (!_requireHandshake) connect(proto == ANX_PROTOCOL_ATP && _atp ? ANX_PROTOCOL_ATP : ANX_PROTOCOL_V1);
}

void AnatixClass::resetStats() {
  _loopSumUs = _loopMaxUs = _loopCount = 0;
  _drops = 0;
  for (uint8_t i = 0; i < ANATIX_MAX_CHANNELS; i++)
    if (_ch[i].kind == K_SECTION) { _ch[i].sumUs = _ch[i].maxUs = 0; _ch[i].count = 0; }
  if (_atp) _atp->resetStats();
}

void AnatixClass::connect(uint8_t mode) {
  // Termina o que estava na fila antes de trocar de protocolo.
  if (_connected && _mode == ANX_PROTOCOL_ATP && _atp) _atp->flush();
  _connected = true;
  _mode = mode;
  _lastPingMs = millis();
  _lastReportMs = millis();
  resetStats();
  // Força o reenvio dos estados atuais e zera os limites de frequência.
  for (uint8_t i = 0; i < ANATIX_MAX_CHANNELS; i++) {
    Channel &c = _ch[i];
    if (c.kind == K_STATE || c.kind == K_VALUE) c.a = 0;
  }
  if (_mode == ANX_PROTOCOL_ATP) _atp->connect();
  else sendHello();
}

void AnatixClass::disconnect() {
  _connected = false;
  if (_atp) _atp->disconnect();   // ninguém mais ouvindo: descarta a fila
}

void AnatixClass::update() {
  if (!_port) return;

  // 1) Comandos vindos do computador
  while (_port->available() > 0) {
    int b = _port->read();
    if (b < 0) break;
    char c = (char)b;
    if (c == '\r') continue;
    if (c == '\n') {
      _rx[_rxLen] = '\0';
      if (_rxLen > 0) handleLine(_rx);
      _rxLen = 0;
    } else if (_rxLen < ANATIX_RX_BUFFER - 1) {
      _rx[_rxLen++] = c;
    } else {
      _rxLen = 0;  // linha longa demais: descarta
    }
  }

  // 2) Tempo de loop
  uint32_t nowUs = micros();
  if (_lastLoopUs != 0) {
    uint32_t d = nowUs - _lastLoopUs;
    _loopSumUs += d;
    if (d > _loopMaxUs) _loopMaxUs = d;
    _loopCount++;
  }
  _lastLoopUs = nowUs | 1;

  if (!_connected) return;
  uint32_t nowMs = millis();

  // 3) Cabo desconectado / aplicativo fechado
  if (_requireHandshake && (nowMs - _lastPingMs) > ANATIX_TIMEOUT_MS) {
    disconnect();
    return;
  }

  // 4) Telemetria e relatórios
  if (_mode == ANX_PROTOCOL_ATP) _atp->update(nowMs);
  else if ((nowMs - _lastReportMs) >= _reportMs) sendReports(nowMs);
}

void AnatixClass::handleLine(char *line) {
  bool atp = strncmp(line, "ATP ", 4) == 0;
  if (!atp && strncmp(line, "ANX ", 4) != 0) {
    if (_lineHandler) _lineHandler(line);
    return;
  }
  const char *cmd = line + 4;
  bool ping = strncmp(cmd, "PING", 4) == 0 && (cmd[4] == '\0' || cmd[4] == ' ');

  if (atp) {
    if (!_atp) return;              // compilado sem ATP: o PC volta para o v1
    if (ping) {
      _lastPingMs = millis();
      if (!_connected || _mode != ANX_PROTOCOL_ATP) connect(ANX_PROTOCOL_ATP);
    }
    if (!_connected || _mode != ANX_PROTOCOL_ATP) return;
    if (strcmp(cmd, "STOP") == 0) { _atp->flush(); disconnect(); return; }
    if (strncmp(cmd, "RATE ", 5) == 0) {
      long ms = atol(cmd + 5);
      if (ms >= 20 && ms <= 10000) _reportMs = (uint16_t)ms;
      return;
    }
    if (strcmp(cmd, "RESET") == 0) { resetStats(); return; }
    _atp->command(cmd);             // PING (pong), HELLO, HZ
    return;
  }

  if (ping) {
    _lastPingMs = millis();
    if (!_connected || _mode != ANX_PROTOCOL_V1) connect(ANX_PROTOCOL_V1);
    return;
  }
  if (!_connected || _mode != ANX_PROTOCOL_V1) return;
  if (strcmp(cmd, "HELLO") == 0) {
    sendHello();
  } else if (strcmp(cmd, "STOP") == 0) {
    disconnect();
  } else if (strncmp(cmd, "RATE ", 5) == 0) {
    long ms = atol(cmd + 5);
    if (ms >= 20 && ms <= 10000) _reportMs = (uint16_t)ms;
  } else if (strcmp(cmd, "RESET") == 0) {
    resetStats();
  }
}

// ---------------------------------------------------------------------------
// Canais (tabela fixa, sem alocação dinâmica)
// ---------------------------------------------------------------------------

AnatixClass::Channel *AnatixClass::slot(AnatixText name, Kind kind, bool create) {
  uint32_t key = hashT(name) ^ ((uint32_t)kind << 29);
  if (!key) key = 1;
  Channel *livre = nullptr;
  for (uint8_t i = 0; i < ANATIX_MAX_CHANNELS; i++) {
    Channel &c = _ch[i];
    if (c.kind == kind && c.key == key) return &c;
    if (c.kind == K_FREE && !livre) livre = &c;
  }
  if (!create) return nullptr;
  if (!livre) {
    if (!_channelsFull && _connected) {
      _channelsFull = true;
      log(F("anatix: canais esgotados, aumente ANATIX_MAX_CHANNELS"));
    }
    return nullptr;
  }
  livre->key = key;
  livre->kind = kind;
  livre->name = name.flash ? reinterpret_cast<const __FlashStringHelper *>(name.p) : nullptr;
  livre->a = livre->sumUs = livre->maxUs = 0;
  livre->count = 0;
  return livre;
}

// ---------------------------------------------------------------------------
// v1: montagem de frames
// ---------------------------------------------------------------------------

// force=false: se o buffer de envio estiver cheio, descarta o frame (conta em
// "descartes") para nunca travar o loop do robô.
// force=true: frames importantes (hello, estado, log) esperam espaço.
bool AnatixClass::frameBegin(char type, bool force) {
  if (!_connected || !_port || _mode != ANX_PROTOCOL_V1) return false;
  if (!force && _txCheck && _port->availableForWrite() < ANATIX_FRAME_RESERVE) {
    countDrop();
    return false;
  }
  _port->write('$');
  _out.ck = 0;
  _out.print(F("ANX,"));
  _out.write((uint8_t)type);
  _out.write(',');
  _out.print(millis());
  return true;
}

void AnatixClass::frameEnd() {
  uint8_t ck = _out.ck;
  _port->write('*');
  _port->write(HEX_DIGITS[ck >> 4]);
  _port->write(HEX_DIGITS[ck & 0x0F]);
  _port->write('\n');
}

void AnatixClass::outText(AnatixText t) {
  if (!t.p) return;
  for (size_t i = 0;; i++) {
    char c = t.at(i);
    if (!c) break;
    _out.write((uint8_t)((c == '\n' || c == '\r') ? ' ' : c));
  }
}

void AnatixClass::sendHello() {
  if (!frameBegin('H', true)) return;
  _out.write(',');
  _out.print(ANATIX_PROTOCOL_VERSION);
  _out.write(',');
  _out.print(_robotName);
  _out.write(',');
  _out.print(boardName());
  _out.write(',');
  _out.print(_reportMs);
  frameEnd();
}

void AnatixClass::sendReports(uint32_t nowMs) {
  uint32_t elapsed = nowMs - _lastReportMs;
  _lastReportMs = nowMs;
  if (elapsed == 0) elapsed = 1;

  if (frameBegin('L')) {
    uint32_t hz = (uint32_t)(((uint64_t)_loopCount * 1000UL) / elapsed);
    uint32_t avg = _loopCount ? _loopSumUs / _loopCount : 0;
    _out.write(','); _out.print((unsigned long)hz);
    _out.write(','); _out.print((unsigned long)avg);
    _out.write(','); _out.print((unsigned long)_loopMaxUs);
    _out.write(','); _out.print(freeRam());
    _out.write(','); _out.print(_drops);
    frameEnd();
    _drops = 0;
  }
  _loopSumUs = _loopMaxUs = _loopCount = 0;

  for (uint8_t i = 0; i < ANATIX_MAX_CHANNELS; i++) {
    Channel &c = _ch[i];
    if (c.kind != K_SECTION || c.count == 0) continue;
    if (frameBegin('T')) {
      _out.write(','); _out.print(c.name);
      _out.write(','); _out.print(c.count);
      _out.write(','); _out.print((unsigned long)(c.sumUs / c.count));
      _out.write(','); _out.print((unsigned long)c.maxUs);
      frameEnd();
    }
    c.sumUs = c.maxUs = 0;
    c.count = 0;
  }
}

// ---------------------------------------------------------------------------
// Variáveis
// ---------------------------------------------------------------------------

void AnatixClass::putValue(AnatixText key, const AnatixValue &v) {
  if (!_connected || !key.p) return;
  if (_mode == ANX_PROTOCOL_ATP) { _atp->put(key, v); return; }
  // v1: frame V na hora.
  if (!frameBegin('V')) return;
  _out.write(',');
  outText(key);
  _out.write(',');
  switch (v.kind) {
    case AnatixValue::DOUBLE:
      if (isnan(v.n.d)) _out.print(F("nan"));
      else if (isinf(v.n.d)) _out.print(v.n.d > 0 ? F("inf") : F("-inf"));
      else _out.print(v.n.d, 3);
      break;
    case AnatixValue::ULONG: _out.print(v.n.u); break;
    default:                 _out.print(v.n.l); break;
  }
  frameEnd();
}

void AnatixClass::put(AnatixText key, double v) {
  AnatixValue x = makeValue(AnatixValue::DOUBLE); x.n.d = v; putValue(key, x);
}
void AnatixClass::put(AnatixText key, long v) {
  AnatixValue x = makeValue(AnatixValue::LONG); x.n.l = v; putValue(key, x);
}
void AnatixClass::put(AnatixText key, unsigned long v) {
  AnatixValue x = makeValue(AnatixValue::ULONG); x.n.u = v; putValue(key, x);
}
void AnatixClass::put(AnatixText key, bool v) {
  AnatixValue x = makeValue(AnatixValue::BOOL); x.n.l = v ? 1 : 0; putValue(key, x);
}

void AnatixClass::putText(AnatixText key, AnatixText text) {
  if (!_connected || !key.p) return;
  if (_mode == ANX_PROTOCOL_ATP) {
    AnatixValue x = makeValue(AnatixValue::TEXT);
    x.text = text;
    _atp->put(key, x);
    return;
  }
  // v1: texto vira frame S, só quando muda.
  Channel *c = slot(key, K_STATE, true);
  uint32_t h = hashT(text);
  if (c && c->a == h) return;
  if (!frameBegin('S', true)) return;
  if (c) c->a = h;
  _out.write(','); outText(key);
  _out.write(','); outText(text);
  frameEnd();
}

// ---------------------------------------------------------------------------
// Sessões
// ---------------------------------------------------------------------------

void AnatixClass::startSession(AnatixText name) {
  if (_sessActive) endSession(ANX_RESULT_NOT_EVALUATED);
  if (!_sessNonce) {
    _sessNonce = (uint16_t)(micros() ^ (millis() << 7) ^ hashT(AnatixText(_robotName)));
    if (!_sessNonce) _sessNonce = 1;
  }
  _sessCounter++;
  // _sid = "<nonce hex>-<contador>"
  uint8_t k = 0;
  for (int8_t s = 12; s >= 0; s -= 4) _sid[k++] = HEX_DIGITS[(_sessNonce >> s) & 0x0F];
  _sid[k++] = '-';
  char tmp[6];
  uint8_t t = 0;
  uint16_t c = _sessCounter;
  do { tmp[t++] = (char)('0' + c % 10); c /= 10; } while (c);
  while (t) _sid[k++] = tmp[--t];
  _sid[k] = '\0';

  _sessActive = true;
  _sessName = name;
  _sessStartMs = millis();
  _sessEvents = 0;

  if (!_connected) return;
  if (_mode == ANX_PROTOCOL_ATP) { _atp->sessionStart(name); return; }
  if (frameBegin('M', true)) { _out.print(F(",[sessao] inicio ")); outText(name); frameEnd(); }
}

void AnatixClass::endSession(AnatixResult result) {
  if (!_sessActive) return;
  if (_connected && _mode == ANX_PROTOCOL_ATP) {
    _atp->sessionEnd(result, millis() - _sessStartMs);
  } else if (_connected && frameBegin('M', true)) {
    _out.print(F(",[sessao] fim ")); _out.print(resultName(result));
    frameEnd();
  }
  _sessActive = false;
}

// ---------------------------------------------------------------------------
// Eventos
// ---------------------------------------------------------------------------

void AnatixClass::emitEvent(AnatixLevel level, AnatixText name, AnatixText msg,
                            const AnatixValue &val) {
  if (!_connected) return;
  if (_sessActive) _sessEvents++;
  if (_mode == ANX_PROTOCOL_ATP) { _atp->event(level, name, msg, val); return; }

  // v1 não tem níveis: vira frame E (nome + número) ou M (texto).
  if (!name.empty() && msg.empty() && val.kind != AnatixValue::TEXT) {
    if (!frameBegin('E')) return;
    _out.write(','); outText(name);
    _out.write(','); _out.print(val.kind == AnatixValue::LONG ? val.n.l : 0L);
    frameEnd();
    return;
  }
  if (!frameBegin('M', true)) return;
  _out.write(',');
  _out.write('['); _out.print(levelName(level)); _out.print(F("] "));
  if (!name.empty()) { outText(name); if (!msg.empty() || val.kind) _out.print(F(": ")); }
  outText(msg);
  if (val.kind == AnatixValue::LONG) { _out.write(' '); _out.print(val.n.l); }
  if (val.kind == AnatixValue::TEXT) { _out.write(' '); outText(val.text); }
  frameEnd();
}

void AnatixClass::event(AnatixLevel level, AnatixText message) {
  emitEvent(level, AnatixText(), message, makeValue(AnatixValue::NONE));
}

void AnatixClass::event(AnatixLevel level, AnatixText name, long value) {
  AnatixValue v = makeValue(AnatixValue::LONG);
  v.n.l = value;
  emitEvent(level, name, AnatixText(), v);
}

void AnatixClass::event(const __FlashStringHelper *name, long data) {
  if (!_connected) return;
  AnatixValue v = makeValue(AnatixValue::LONG);
  v.n.l = data;
  emitEvent(ANX_LEVEL_INFO, AnatixText(name), AnatixText(), v);
}

// ---------------------------------------------------------------------------
// Schema e metadados
// ---------------------------------------------------------------------------

void AnatixClass::declare(AnatixText key, AnatixText label, AnatixText unit,
                          AnatixText group, AnatixVarType type) {
  if (_atp && key.p) _atp->declare(key, label, unit, group, type);
}

void AnatixClass::metadata(AnatixText key, AnatixText value) {
  if (_atp && key.p) _atp->metadata(key, value);
}

// ---------------------------------------------------------------------------
// API clássica
// ---------------------------------------------------------------------------

// Limite de frequência de value(..., intervalMs).
bool AnatixClass::rateOk(const __FlashStringHelper *name, uint16_t intervalMs) {
  if (!intervalMs) return true;
  Channel *c = slot(AnatixText(name), K_VALUE, true);
  if (!c) return true;                       // sem canal livre: envia sem limite
  uint32_t now = millis();
  if (c->a && (now - c->a) < intervalMs) return false;
  c->a = now | 1;
  return true;
}

void AnatixClass::value(const __FlashStringHelper *name, float v, uint16_t intervalMs) {
  value(name, (double)v, intervalMs);
}
void AnatixClass::value(const __FlashStringHelper *name, double v, uint16_t intervalMs) {
  if (_connected && rateOk(name, intervalMs)) put(AnatixText(name), v);
}
void AnatixClass::value(const __FlashStringHelper *name, int v, uint16_t intervalMs) {
  value(name, (long)v, intervalMs);
}
void AnatixClass::value(const __FlashStringHelper *name, unsigned int v, uint16_t intervalMs) {
  value(name, (unsigned long)v, intervalMs);
}
void AnatixClass::value(const __FlashStringHelper *name, long v, uint16_t intervalMs) {
  if (_connected && rateOk(name, intervalMs)) put(AnatixText(name), v);
}
void AnatixClass::value(const __FlashStringHelper *name, unsigned long v, uint16_t intervalMs) {
  if (_connected && rateOk(name, intervalMs)) put(AnatixText(name), v);
}

void AnatixClass::state(const __FlashStringHelper *machine, const __FlashStringHelper *st) {
  if (!_connected) return;
  Channel *c = slot(AnatixText(machine), K_STATE, true);
  uint32_t h = hashT(AnatixText(st));
  if (c && c->a == h) return;          // estado não mudou
  if (_mode == ANX_PROTOCOL_ATP) {
    if (c) c->a = h;
    AnatixValue v = makeValue(AnatixValue::TEXT);
    v.text = AnatixText(st);
    emitEvent(ANX_LEVEL_STATE, AnatixText(machine), AnatixText(), v);
    _atp->put(AnatixText(machine), v); // também vira variável de texto no gráfico
    return;
  }
  if (!frameBegin('S', true)) return;   // mudança de estado não pode se perder
  if (c) c->a = h;
  _out.write(',');
  _out.print(machine);
  _out.write(',');
  _out.print(st);
  frameEnd();
}

void AnatixClass::sectionBegin(const __FlashStringHelper *name) {
  if (!_connected) return;
  Channel *c = slot(AnatixText(name), K_SECTION, true);
  if (c) c->a = micros() | 1;
}

void AnatixClass::sectionEnd(const __FlashStringHelper *name) {
  if (!_connected) return;
  uint32_t now = micros();
  Channel *c = slot(AnatixText(name), K_SECTION, false);
  if (!c || !c->a) return;
  uint32_t d = now - c->a;
  c->a = 0;
  c->sumUs += d;
  if (d > c->maxUs) c->maxUs = d;
  if (c->count < 0xFFFF) c->count++;
}

void AnatixClass::log(const char *msg) {
  if (!_connected) return;
  if (_mode == ANX_PROTOCOL_ATP) { event(ANX_LEVEL_INFO, AnatixText(msg)); return; }
  if (!frameBegin('M', true)) return;
  _out.write(',');
  outText(AnatixText(msg));
  frameEnd();
}

void AnatixClass::log(const __FlashStringHelper *msg) {
  if (!_connected) return;
  if (_mode == ANX_PROTOCOL_ATP) { event(ANX_LEVEL_INFO, AnatixText(msg)); return; }
  if (!frameBegin('M', true)) return;
  _out.write(',');
  outText(AnatixText(msg));
  frameEnd();
}

// ---------------------------------------------------------------------------
// AnatixScope
// ---------------------------------------------------------------------------

AnatixScope::AnatixScope(const __FlashStringHelper *n) : _n(n) { Anatix.sectionBegin(n); }
AnatixScope::~AnatixScope() { Anatix.sectionEnd(_n); }
