/*
 * Anatix — motor do Anatix Telemetry Protocol (ATP 1.0)
 *
 * Um objeto JSON por linha (docs/ATP.md). Cada pacote é escrito UMA vez,
 * direto num buffer circular de tamanho fixo, com ponto de retorno: se não
 * couber, a escrita é desfeita. O buffer é esvaziado só com o espaço que a
 * serial informa ter livre, então o loop do robô nunca espera a serial:
 *   - telemetria que não cabe fica para a próxima volta; o que não sai até o
 *     próximo lote é contado em "drops";
 *   - o heartbeat tem prioridade e, se não couber, sai na volta seguinte;
 *   - hello, schema, metadata, eventos, sessões e pong esperam espaço.
 *
 * Números são convertidos sem divisão (subtração de potências de 10), que
 * no AVR é muitas vezes mais rápido que o Print do Arduino.
 *
 * Comandos tratados aqui: ATP PING <id> (responde pong), ATP HELLO, ATP HZ.
 * Os demais (STOP, RATE, RESET) ficam no núcleo.
 */
#include "Anatix.h"

static const char HEX_DIGITS[] = "0123456789ABCDEF";

// DIRTY: valor novo desde o último envio. DUE: entra no lote atual (marcado
// no tique da telemetria). PICK: escrito no pacote em montagem.
enum : uint8_t { VF_KEY_FLASH = 1, VF_DIRTY = 2, VF_PICK = 4, VF_TEXT_FLASH = 8, VF_DUE = 16 };

static uint32_t fnv(AnatixText t) {
  uint32_t h = 2166136261UL;
  if (t.p) {
    for (size_t i = 0;; i++) {
      uint8_t c = (uint8_t)t.at(i);
      if (!c) break;
      h ^= c;
      h *= 16777619UL;
    }
  }
  return h ? h : 1;
}

// ---------------------------------------------------------------------------
// Ligação com o núcleo
// ---------------------------------------------------------------------------

void AnatixAtpEngine::attach(AnatixClass *core) {
  _core = core;
  _sink.owner = this;
  _txHead = _txLen = _txPeak = 0;
  for (uint8_t i = 0; i < _nVars; i++) { _vars[i].type = AnatixValue::NONE; _vars[i].flags = 0; }
  _rr = 0;
  for (uint8_t i = 0; i < _nDecl; i++) _decl[i].key = AnatixText();
  for (uint8_t i = 0; i < _nMeta; i++) _meta[i].key = AnatixText();
}

void AnatixAtpEngine::connect() {
  _seq = 0;
  _telemetryDue = false;
  _sectionsDue = false;
  _hbDue = false;
  _rr = 0;
  _lastTelemetryMs = millis();
  markAllDirty();
  hello();
  schema(-1);
  meta(-1);
}

void AnatixAtpEngine::disconnect() {
  _txHead = _txLen = 0;
  _telemetryDue = false;
  _sectionsDue = false;
  _hbDue = false;
}

void AnatixAtpEngine::flush() { pump(true); }

void AnatixAtpEngine::resetStats() { _txPeak = _txLen; }

void AnatixAtpEngine::setTelemetryRate(uint8_t hz) {
  _hz = hz < 1 ? 1 : (hz > 100 ? 100 : hz);
}

void AnatixAtpEngine::update(uint32_t nowMs) {
  pump(false);
  // Heartbeat tem prioridade: enquanto ele não sai, a telemetria espera.
  if ((nowMs - _core->_lastReportMs) >= _core->_reportMs) sendHeartbeat(nowMs);
  else if (_hbDue) trySendHeartbeat();

  uint32_t period = 1000UL / _hz;
  if ((nowMs - _lastTelemetryMs) >= period) {
    _lastTelemetryMs = nowMs;
    if (_telemetryDue) _core->countDrop();   // o lote anterior não saiu inteiro
    // O lote leva as variáveis alteradas até agora; as que mudarem depois
    // esperam o próximo tique (é isso que limita a frequência de envio).
    bool any = false;
    for (uint8_t i = 0; i < _nVars; i++)
      if (_vars[i].type != AnatixValue::NONE && (_vars[i].flags & VF_DIRTY)) {
        _vars[i].flags |= VF_DUE;
        any = true;
      }
    _telemetryDue = any;
  }
  if (!_hbDue) {
    if (_telemetryDue) flushTelemetry();
    if (_sectionsDue) flushSections();
  }
  pump(false);
}

static long parseId(const char *s, bool *ok) {
  while (*s == ' ') s++;
  if (*s < '0' || *s > '9') { *ok = false; return 0; }
  long v = 0;
  while (*s >= '0' && *s <= '9') {
    if (v > 214748363L) { *ok = false; return 0; }
    v = v * 10 + (*s++ - '0');
  }
  while (*s == ' ') s++;
  *ok = (*s == '\0');
  return v;
}

void AnatixAtpEngine::command(const char *cmd) {
  if (strncmp(cmd, "PING", 4) == 0) {
    bool ok = false;
    long id = cmd[4] ? parseId(cmd + 5, &ok) : 0;
    pong(ok ? id : -1);
  } else if (strcmp(cmd, "HELLO") == 0) {
    hello();
    schema(-1);
    meta(-1);
  } else if (strncmp(cmd, "HZ ", 3) == 0) {
    bool ok = false;
    long hz = parseId(cmd + 3, &ok);
    if (ok && hz >= 1 && hz <= 100) _hz = (uint8_t)hz;
  }
}

// ---------------------------------------------------------------------------
// Buffer de envio
// ---------------------------------------------------------------------------

size_t AnatixAtpEngine::Sink::write(uint8_t b) {
  if (mode == DIRECT) { owner->_core->_port->write(b); return 1; }
  if (overflow) return 0;
  if (owner->_txLen >= limit) { overflow = true; return 0; }
  owner->push(b);
  return 1;
}

void AnatixAtpEngine::push(uint8_t b) {
  uint16_t i = (uint16_t)(_txHead + _txLen);   // sem divisão: é chamado por byte
  if (i >= _txSize) i = (uint16_t)(i - _txSize);
  _tx[i] = b;
  _txLen++;
  if (_txLen > _txPeak) _txPeak = _txLen;
}

// Esvazia o buffer na serial.
// all=false: escreve só o espaço livre medido UMA vez, no início. Reler o
// espaço a cada byte transformaria isto numa espera ativa (a UART libera um
// byte a cada ~87 us a 115200 baud).
// all=true: escreve tudo, esperando a serial se preciso.
void AnatixAtpEngine::pump(bool all) {
  Stream *port = _core->_port;
  size_t budget = _txLen;
  if (!all && _core->_txCheck) {
    int room = port->availableForWrite();
    if (room <= 0) return;
    if ((size_t)room < budget) budget = (size_t)room;
  }
  while (budget) {
    size_t chunk = budget;
    size_t contiguous = _txSize - _txHead;
    if (chunk > contiguous) chunk = contiguous;
    port->write(_tx + _txHead, chunk);
    _txHead = (uint16_t)(_txHead + chunk);
    if (_txHead >= _txSize) _txHead = (uint16_t)(_txHead - _txSize);
    _txLen = (uint16_t)(_txLen - chunk);
    budget -= chunk;
  }
  if (!_txLen) _txHead = 0;
}

// Prepara uma escrita tentativa no buffer, guardando o ponto de retorno.
void AnatixAtpEngine::mark(Mark &m, uint16_t limit) {
  m.len = _txLen;
  m.peak = _txPeak;
  _sink.mode = Sink::RING;
  _sink.overflow = false;
  _sink.limit = limit;
}

void AnatixAtpEngine::rollback(const Mark &m) {
  _txLen = m.len;
  _txPeak = m.peak;
  _sink.overflow = false;
}

// Escreve um pacote inteiro (body + "}\n").
// force=false: se não couber agora, é descartado (lacuna em "sequence").
// force=true: espera a serial esvaziar o buffer; se nem assim couber, vai
// direto para a serial.
template <typename Body>
bool AnatixAtpEngine::packet(bool force, Body body) {
  if (!_core->_connected || _core->_mode != ANX_PROTOCOL_ATP) return false;
  if (_core->_txCheck) {
    for (uint8_t attempt = 0; attempt < 2; attempt++) {
      Mark m;
      mark(m, _txSize);
      body();
      _sink.write('}');
      _sink.write('\n');
      if (!_sink.overflow) { _seq++; return true; }
      rollback(m);
      if (!force) { _seq++; _core->countDrop(); return false; }
      if (m.len == 0) break;                 // buffer já vazio: maior que o buffer
      pump(true);
    }
  }
  pump(true);                                // a ordem dos pacotes é mantida
  _sink.mode = Sink::DIRECT;
  body();
  _sink.write('}');
  _sink.write('\n');
  _seq++;
  return true;
}

// ---------------------------------------------------------------------------
// JSON
// ---------------------------------------------------------------------------

void AnatixAtpEngine::jU32(uint32_t v) {
  static const uint32_t P10[] = {1000000000UL, 100000000UL, 10000000UL, 1000000UL,
                                 100000UL, 10000UL, 1000UL, 100UL, 10UL, 1UL};
  bool started = false;
  for (uint8_t i = 0; i < 10; i++) {
    uint8_t d = 0;
    while (v >= P10[i]) { v -= P10[i]; d++; }
    if (d || started || i == 9) { _sink.write((uint8_t)('0' + d)); started = true; }
  }
}

void AnatixAtpEngine::jI32(long v) {
  if (v < 0) { _sink.write('-'); jU32((uint32_t)(-(v + 1)) + 1u); }
  else jU32((uint32_t)v);
}

void AnatixAtpEngine::jNum(double v) {
  // JSON não tem NaN/inf; fora de ±4e9 também vira null.
  if (isnan(v) || isinf(v) || v > 4.0e9 || v < -4.0e9) { _sink.print(F("null")); return; }
  if (v < 0) { _sink.write('-'); v = -v; }
  uint32_t ip = (uint32_t)v;
  uint32_t frac = (uint32_t)((v - (double)ip) * 1000.0 + 0.5);
  if (frac >= 1000) { ip++; frac -= 1000; }
  jU32(ip);
  _sink.write('.');
  _sink.write((uint8_t)('0' + frac / 100));
  _sink.write((uint8_t)('0' + (frac / 10) % 10));
  _sink.write((uint8_t)('0' + frac % 10));
}

void AnatixAtpEngine::jStr(AnatixText t) {
  _sink.write('"');
  if (t.p) {
    for (size_t i = 0;; i++) {
      uint8_t c = (uint8_t)t.at(i);
      if (!c) break;
      if (c == '"' || c == '\\') {
        _sink.write('\\');
        _sink.write(c);
      } else if (c < 0x20) {
        _sink.print(F("\\u00"));
        _sink.write(HEX_DIGITS[c >> 4]);
        _sink.write(HEX_DIGITS[c & 0x0F]);
      } else {
        _sink.write(c);
      }
    }
  }
  _sink.write('"');
}

void AnatixAtpEngine::jKey(const __FlashStringHelper *k) {
  _sink.write(',');
  _sink.write('"');
  _sink.print(k);
  _sink.write('"');
  _sink.write(':');
}

void AnatixAtpEngine::jEnvelope(const __FlashStringHelper *type) {
  _sink.print(F("{\"protocol\":\"" ANATIX_ATP_VERSION "\",\"type\":\""));
  _sink.print(type);
  _sink.write('"');
  jKey(F("deviceId"));
  jStr(AnatixText(_core->_robotName));
  if (_core->_sessActive) {
    jKey(F("sessionId"));
    jStr(AnatixText(_core->_sid));
  }
  jKey(F("sequence"));
  jU32(_seq);
  jKey(F("timestamp"));
  jU32(_pktMs);
}

void AnatixAtpEngine::jValue(const AnatixValue &v) {
  switch (v.kind) {
    case AnatixValue::DOUBLE: jNum(v.n.d); break;
    case AnatixValue::ULONG:  jU32(v.n.u); break;
    case AnatixValue::BOOL:   _sink.print(v.n.l ? F("true") : F("false")); break;
    case AnatixValue::TEXT:   jStr(v.text); break;
    case AnatixValue::LONG:   jI32(v.n.l); break;
    default:                  _sink.print(F("null")); break;
  }
}

// Escreve "chave":valor de uma variável.
void AnatixAtpEngine::jVar(const Var &v) {
  AnatixText k;
  k.p = v.key;
  k.flash = (v.flags & VF_KEY_FLASH) != 0;
  jStr(k);
  _sink.write(':');
  AnatixValue x;
  x.kind = v.type;
  x.n.u = 0;
  x.text = AnatixText();
  switch (v.type) {
    case AnatixValue::DOUBLE: x.n.d = v.v.d; break;
    case AnatixValue::ULONG:  x.n.u = v.v.u; break;
    case AnatixValue::TEXT:
      x.text.p = v.v.s;
      x.text.flash = (v.flags & VF_TEXT_FLASH) != 0;
      break;
    default:                  x.n.l = v.v.l; break;
  }
  jValue(x);
}

// ---------------------------------------------------------------------------
// Variáveis
// ---------------------------------------------------------------------------

AnatixAtpEngine::Var *AnatixAtpEngine::var(AnatixText key, bool create) {
  // Atalho: a mesma chamada ANX_PUT passa sempre o mesmo ponteiro.
  for (uint8_t i = 0; i < _nVars; i++)
    if (_vars[i].type != AnatixValue::NONE && _vars[i].key == key.p) return &_vars[i];
  uint32_t h = fnv(key);
  Var *livre = nullptr;
  for (uint8_t i = 0; i < _nVars; i++) {
    Var &v = _vars[i];
    if (v.type != AnatixValue::NONE && v.hash == h) return &v;
    if (v.type == AnatixValue::NONE && !livre) livre = &v;
  }
  if (!create) return nullptr;
  if (!livre) {
    if (!_varsFull && _core->_connected) {
      _varsFull = true;
      _core->log(F("anatix: variaveis esgotadas, aumente ANATIX_MAX_VARS"));
    }
    return nullptr;
  }
  livre->key = key.p;
  livre->hash = h;
  livre->flags = key.flash ? VF_KEY_FLASH : 0;
  livre->type = AnatixValue::LONG;
  livre->v.l = 0;
  return livre;
}

void AnatixAtpEngine::markAllDirty() {
  for (uint8_t i = 0; i < _nVars; i++)
    if (_vars[i].type != AnatixValue::NONE) _vars[i].flags |= VF_DIRTY;
}

// Coloca no lote atual tudo o que mudou (usado ao encerrar uma sessão).
void AnatixAtpEngine::dueAllDirty() {
  for (uint8_t i = 0; i < _nVars; i++)
    if (_vars[i].type != AnatixValue::NONE && (_vars[i].flags & VF_DIRTY)) {
      _vars[i].flags |= VF_DUE;
      _telemetryDue = true;
    }
}

void AnatixAtpEngine::put(AnatixText key, const AnatixValue &val) {
  Var *x = var(key, true);
  if (!x) return;
  x->type = val.kind;
  x->flags = (uint8_t)(x->flags & ~VF_TEXT_FLASH);
  switch (val.kind) {
    case AnatixValue::DOUBLE: x->v.d = val.n.d; break;
    case AnatixValue::ULONG:  x->v.u = val.n.u; break;
    case AnatixValue::TEXT:
      x->v.s = val.text.p;
      if (val.text.flash) x->flags |= VF_TEXT_FLASH;
      break;
    default:                  x->v.l = val.n.l; break;
  }
  x->flags |= VF_DIRTY;
}

// Envia as variáveis alteradas em quantos pacotes forem necessários, sem
// bloquear: o que não couber no buffer agora sai na próxima volta do loop.
// Rodízio: cada pacote começa depois da última variável enviada, para que
// nenhuma fique sempre de fora quando a banda é curta.
void AnatixAtpEngine::flushTelemetry() {
  if (!_core->_txCheck) {                    // porta sem availableForWrite(): direto
    pump(true);
    _sink.mode = Sink::DIRECT;
  }
  for (;;) {
    bool any = false;
    for (uint8_t i = 0; i < _nVars; i++)
      if (_vars[i].flags & VF_DUE) { any = true; break; }
    if (!any) { _telemetryDue = false; return; }

    _pktMs = millis();
    Mark start;
    const uint16_t entryLimit = (uint16_t)(_txSize - 3);   // reserva "}}\n"
    if (_core->_txCheck) mark(start, entryLimit);
    else { start.len = 0; start.peak = _txPeak; }
    jEnvelope(F("telemetry"));
    jKey(F("data"));
    _sink.write('{');
    if (_sink.overflow) { rollback(start); return; }      // nem o cabeçalho cabe agora

    uint8_t picked = 0, last = _rr;
    for (uint8_t k = 0; k < _nVars; k++) {
      uint8_t i = (uint8_t)((_rr + k) % _nVars);
      Var &v = _vars[i];
      if (!(v.flags & VF_DUE)) continue;
      Mark entry;
      entry.len = _txLen;
      entry.peak = _txPeak;
      if (picked) _sink.write(',');
      jVar(v);
      if (_sink.overflow) {
        rollback(entry);
        if (!picked && start.len == 0) {     // nem sozinha num buffer vazio: desiste
          v.flags &= (uint8_t)~(VF_DIRTY | VF_DUE);
          _core->countDrop();
          continue;
        }
        break;
      }
      v.flags |= VF_PICK;
      picked++;
      last = i;
    }
    if (!picked) {                           // nenhuma coube agora
      if (_core->_txCheck) rollback(start);
      return;
    }
    _sink.limit = _txSize;
    _sink.write('}');
    _sink.write('}');
    _sink.write('\n');
    _seq++;
    _rr = (uint8_t)((last + 1) % _nVars);
    if (_core->_sessActive) _sessSamples++;
    for (uint8_t i = 0; i < _nVars; i++)
      if (_vars[i].flags & VF_PICK) _vars[i].flags &= (uint8_t)~(VF_PICK | VF_DIRTY | VF_DUE);
    pump(false);
  }
}

// ---------------------------------------------------------------------------
// Heartbeat
// ---------------------------------------------------------------------------

// Heartbeat: loop, RAM, descartes, buffer e as seções que couberem.
// - Se não houver espaço agora, fica pendente (com os números já tirados) e
//   sai numa próxima volta do loop, antes da telemetria.
// - As seções que não couberem saem em heartbeats extras (só "sections");
//   até lá continuam acumulando.
void AnatixAtpEngine::sendHeartbeat(uint32_t nowMs) {
  AnatixClass &c = *_core;
  uint32_t elapsed = nowMs - c._lastReportMs;
  c._lastReportMs = nowMs;
  if (elapsed == 0) elapsed = 1;
  if (_hbDue) c.countDrop();                 // o anterior nem chegou a sair

  _hb.hz = (uint32_t)(((uint64_t)c._loopCount * 1000UL) / elapsed);
  _hb.avg = c._loopCount ? c._loopSumUs / c._loopCount : 0;
  _hb.mx = c._loopMaxUs;
  _hb.ram = AnatixClass::freeRam();
  _hb.drops = c._drops;
  _hb.used = _txLen;
  _hb.peak = _txPeak;
  c._loopSumUs = c._loopMaxUs = c._loopCount = 0;
  _hbDue = true;
  trySendHeartbeat();
}

void AnatixAtpEngine::trySendHeartbeat() {
  _pktMs = millis();
  int8_t r = heartbeatPacket(true);
  if (r == -1) return;                       // sem espaço agora: tenta na próxima volta
  _hbDue = false;
  if (r >= 0) {
    // Só zera o que foi informado; descartes posteriores vão no próximo.
    _core->_drops = _core->_drops > _hb.drops ? (uint16_t)(_core->_drops - _hb.drops) : 0;
    _txPeak = _txLen;
  }
}

void AnatixAtpEngine::flushSections() {
  for (;;) {
    _pktMs = millis();
    int8_t r = heartbeatPacket(false);
    if (r != 1) return;                      // terminou, sem espaço ou desistiu
    pump(false);
  }
}

// withCore=true: heartbeat completo. false: só seções pendentes.
// Retorna 0 se enviou e não há seções pendentes, 1 se enviou e ainda há,
// -1 se não coube agora (tentar depois), -2 se nunca vai caber (descartado).
int8_t AnatixAtpEngine::heartbeatPacket(bool withCore) {
  AnatixClass &core = *_core;
  bool hasSections = false;
  for (uint8_t i = 0; i < ANATIX_MAX_CHANNELS; i++)
    if (core._ch[i].kind == AnatixClass::K_SECTION && core._ch[i].count) { hasSections = true; break; }
  if (!withCore && !hasSections) { _sectionsDue = false; return 0; }

  Mark start;
  const uint16_t bodyLimit = (uint16_t)(_txSize - 3);      // reserva "}}\n"
  if (core._txCheck) mark(start, bodyLimit);
  else { pump(true); _sink.mode = Sink::DIRECT; start.len = 0; start.peak = _txPeak; }

  jEnvelope(F("heartbeat"));
  if (withCore) {
    jKey(F("loop"));
    _sink.print(F("{\"hz\":"));     jU32(_hb.hz);
    _sink.print(F(",\"avgUs\":"));  jU32(_hb.avg);
    _sink.print(F(",\"maxUs\":"));  jU32(_hb.mx);
    _sink.write('}');
    jKey(F("ram"));    jI32(_hb.ram);
    jKey(F("drops"));  jU32(_hb.drops);
    jKey(F("buffer"));
    _sink.print(F("{\"used\":"));  jU32(_hb.used);
    _sink.print(F(",\"peak\":"));  jU32(_hb.peak);
    _sink.print(F(",\"size\":"));  jU32(_txSize);
    _sink.write('}');
  }
  if (_sink.overflow) {
    rollback(start);
    if (start.len == 0) {                    // nunca vai caber
      _seq++;
      core.countDrop();
      if (!withCore) _sectionsDue = false;
      return -2;
    }
    if (!withCore) _sectionsDue = true;
    return -1;
  }

  // Seções: as que couberem agora.
  uint8_t picked = 0, pending = 0;
  bool sent[ANATIX_MAX_CHANNELS];
  for (uint8_t i = 0; i < ANATIX_MAX_CHANNELS; i++) sent[i] = false;
  if (hasSections) {
    Mark wrap;
    wrap.len = _txLen;
    wrap.peak = _txPeak;
    jKey(F("sections"));
    _sink.write('{');
    if (_sink.overflow) rollback(wrap);
    else {
      for (uint8_t i = 0; i < ANATIX_MAX_CHANNELS; i++) {
        AnatixClass::Channel &c = core._ch[i];
        if (c.kind != AnatixClass::K_SECTION || c.count == 0) continue;
        if (_sink.overflow) { pending++; continue; }
        Mark entry;
        entry.len = _txLen;
        entry.peak = _txPeak;
        if (picked) _sink.write(',');
        _sink.write('"'); _sink.print(c.name); _sink.print(F("\":{\"count\":"));
        jU32(c.count);
        _sink.print(F(",\"avgUs\":")); jU32(c.sumUs / c.count);
        _sink.print(F(",\"maxUs\":")); jU32(c.maxUs);
        _sink.write('}');
        if (_sink.overflow) { rollback(entry); _sink.overflow = true; pending++; continue; }
        sent[i] = true;
        picked++;
      }
      _sink.overflow = false;
      _sink.limit = _txSize;                 // usa o espaço reservado para fechar
      if (picked) _sink.write('}');
      else rollback(wrap);
    }
  }
  if (!withCore && !picked) {
    rollback(start);
    _sectionsDue = pending > 0;
    return pending ? -1 : 0;
  }

  _sink.limit = _txSize;
  _sink.write('}');
  _sink.write('\n');
  _seq++;
  for (uint8_t i = 0; i < ANATIX_MAX_CHANNELS; i++)
    if (sent[i]) { core._ch[i].sumUs = core._ch[i].maxUs = 0; core._ch[i].count = 0; }
  _sectionsDue = pending > 0;
  return pending ? 1 : 0;
}

// ---------------------------------------------------------------------------
// Pacotes de controle
// ---------------------------------------------------------------------------

void AnatixAtpEngine::hello() {
  _pktMs = millis();
  packet(true, [&]() {
    jEnvelope(F("hello"));
    jKey(F("sdk"));         _sink.print(F("\"anatix-arduino/" ANATIX_SDK_VERSION "\""));
    jKey(F("board"));       jStr(AnatixText(AnatixClass::boardName()));
    jKey(F("heartbeatMs")); jU32(_core->_reportMs);
    jKey(F("telemetryHz")); jU32(_hz);
    jKey(F("buffer"));      jU32(_txSize);
    jKey(F("session"));
    if (_core->_sessActive) jStr(_core->_sessName); else _sink.print(F("null"));
  });
}

// only < 0: todas as variáveis declaradas; senão só a de índice `only`.
void AnatixAtpEngine::schema(int8_t only) {
  bool any = false;
  for (uint8_t i = 0; i < _nDecl; i++) if (_decl[i].key.p) any = true;
  if (!any) return;
  _pktMs = millis();
  packet(true, [&]() {
    jEnvelope(F("schema"));
    jKey(F("variables"));
    _sink.write('[');
    bool first = true;
    for (uint8_t i = 0; i < _nDecl; i++) {
      const Decl &d = _decl[i];
      if (!d.key.p || (only >= 0 && i != (uint8_t)only)) continue;
      if (!first) _sink.write(',');
      first = false;
      _sink.print(F("{\"key\":"));
      jStr(d.key);
      jKey(F("label"));
      jStr(d.label.empty() ? d.key : d.label);
      jKey(F("type"));
      _sink.print(d.type == ANX_TYPE_BOOLEAN ? F("\"boolean\"")
                : d.type == ANX_TYPE_STRING  ? F("\"string\"") : F("\"number\""));
      if (!d.unit.empty())  { jKey(F("unit"));  jStr(d.unit); }
      if (!d.group.empty()) { jKey(F("group")); jStr(d.group); }
      _sink.write('}');
    }
    _sink.write(']');
  });
}

void AnatixAtpEngine::meta(int8_t only) {
  bool any = false;
  for (uint8_t i = 0; i < _nMeta; i++) if (_meta[i].key.p) any = true;
  if (!any) return;
  _pktMs = millis();
  packet(true, [&]() {
    jEnvelope(F("metadata"));
    jKey(F("data"));
    _sink.write('{');
    bool first = true;
    for (uint8_t i = 0; i < _nMeta; i++) {
      const Meta &m = _meta[i];
      if (!m.key.p || (only >= 0 && i != (uint8_t)only)) continue;
      if (!first) _sink.write(',');
      first = false;
      jStr(m.key);
      _sink.write(':');
      jStr(m.value);
    }
    _sink.write('}');
  });
}

void AnatixAtpEngine::pong(long id) {
  _pktMs = millis();
  packet(true, [&]() {
    jEnvelope(F("pong"));
    jKey(F("id"));
    if (id >= 0) jI32(id); else _sink.print(F("null"));
  });
  pump(false);
}

void AnatixAtpEngine::event(AnatixLevel level, AnatixText name, AnatixText msg,
                            const AnatixValue &val) {
  _pktMs = millis();
  packet(true, [&]() {
    jEnvelope(F("event"));
    jKey(F("level"));
    _sink.write('"'); _sink.print(AnatixClass::levelName(level)); _sink.write('"');
    if (!name.empty()) { jKey(F("name"));    jStr(name); }
    if (!msg.empty())  { jKey(F("message")); jStr(msg); }
    if (val.kind != AnatixValue::NONE) { jKey(F("value")); jValue(val); }
  });
  pump(false);
}

void AnatixAtpEngine::sessionStart(AnatixText name) {
  _sessSamples = 0;
  markAllDirty();                            // a sessão começa com todos os valores
  _pktMs = millis();
  packet(true, [&]() {
    jEnvelope(F("session_start"));
    jKey(F("name"));
    jStr(name);
  });
  pump(false);
}

void AnatixAtpEngine::sessionEnd(AnatixResult result, uint32_t durationMs) {
  dueAllDirty();                             // os últimos valores entram na sessão
  if (!_hbDue) flushTelemetry();
  _pktMs = millis();
  packet(true, [&]() {
    jEnvelope(F("session_end"));
    jKey(F("result"));
    _sink.write('"'); _sink.print(AnatixClass::resultName(result)); _sink.write('"');
    jKey(F("duration")); jU32(durationMs);
    jKey(F("samples"));  jU32(_sessSamples);
    jKey(F("events"));   jU32(_core->_sessEvents);
  });
  pump(false);
}

void AnatixAtpEngine::declare(AnatixText key, AnatixText label, AnatixText unit,
                              AnatixText group, AnatixVarType type) {
  uint32_t h = fnv(key);
  int8_t idx = -1;
  for (uint8_t i = 0; i < _nDecl; i++) {
    if (_decl[i].key.p && fnv(_decl[i].key) == h) { idx = (int8_t)i; break; }
    if (!_decl[i].key.p && idx < 0) idx = (int8_t)i;
  }
  if (idx < 0) {
    if (_core->_connected) _core->log(F("anatix: schema cheio, aumente ANATIX_MAX_SCHEMA"));
    return;
  }
  Decl &d = _decl[idx];
  d.key = key; d.label = label; d.unit = unit; d.group = group; d.type = type;
  if (_core->_connected && _core->_mode == ANX_PROTOCOL_ATP) schema(idx);
}

void AnatixAtpEngine::metadata(AnatixText key, AnatixText value) {
  uint32_t h = fnv(key);
  int8_t idx = -1;
  for (uint8_t i = 0; i < _nMeta; i++) {
    if (_meta[i].key.p && fnv(_meta[i].key) == h) { idx = (int8_t)i; break; }
    if (!_meta[i].key.p && idx < 0) idx = (int8_t)i;
  }
  if (idx < 0) {
    if (_core->_connected) _core->log(F("anatix: metadados cheios, aumente ANATIX_MAX_META"));
    return;
  }
  _meta[idx].key = key;
  _meta[idx].value = value;
  if (_core->_connected && _core->_mode == ANX_PROTOCOL_ATP) meta(idx);
}
