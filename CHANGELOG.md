# Changelog

## 0.2.0

Anatix v1.1: suporte ao **Anatix Telemetry Protocol (ATP 1.0)**, mantendo o protocolo v1.

- **ATP 1.0** ([docs/ATP.md](docs/ATP.md)): pacotes JSON com `protocol`, `type`, `deviceId`,
  `sessionId`, `sequence` e `timestamp`; mensagens `hello`, `schema`, `metadata`,
  `telemetry`, `event`, `session_start`, `session_end`, `heartbeat` e `pong`.
- Negociação pelo computador: `ATP PING <id>` liga o ATP, `ANX PING` mantém o v1. Sketches
  da 0.1.0 funcionam sem mudança.
- `ANX_PUT` / `Anatix.put()`: variáveis numéricas, booleanas e de texto enviadas em lotes,
  com frequência configurável (`ATP HZ`, `setTelemetryRate`) e rodízio quando a banda é curta.
- Sessões: `ANX_SESSION_START`, `ANX_SESSION_END(resultado)`, com `sessionId`, duração,
  amostras e eventos.
- Eventos com nível: `ANX_INFO`, `ANX_WARNING`, `ANX_ERROR`, `ANX_DECISION`, `ANX_ACTION`,
  `ANX_SUCCESS`, `ANX_MARKER`, `ANX_EVENT_LEVEL`.
- Schema (`ANX_DECLARE`, `_BOOL`, `_TEXT`) e metadados (`ANX_META`).
- Heartbeat com loop, RAM, descartes, ocupação do buffer e seções; `pong` para medir latência;
  `sequence` também conta pacotes descartados, para o Anatix detectar perdas.
- Buffer de envio circular, sem bloquear o loop; pacotes montados numa única passada e
  números convertidos sem divisão (no Uno, `ANX_UPDATE` leva ~0,4 ms em média).
- `Anatix.flush()` para esvaziar a fila antes de um `Serial.print()` do programa.
- `ANATIX_NO_ATP` remove o motor do ATP (no Uno, volta a ~9 KB de Flash).
- Os limites do ATP definidos no sketch (`ANATIX_TX_BUFFER` etc.) valem na Arduino IDE.
- Novos exemplos: `PerfilSeguidorDeLinha` e `RotinaAutonoma`.
- Testes no PC do ATP (inclusive serial lenta e buffer pequeno) e da compilação sem ATP.

## 0.1.0

Primeira versão.

- Métricas (`ANX_VALUE`, `ANX_VALUE_EVERY`), eventos, estados, cronometragem de seções e logs.
- Relatórios automáticos de loop (frequência, tempo médio/máximo), RAM livre e descartes.
- Handshake com `ANX PING` e desligamento automático por timeout.
- Descarte de frames com buffer cheio, sem travar o loop.
- `ANATIX_DISABLE` para remover a telemetria da compilação.
- Protocolo v1 com checksum ([docs/PROTOCOLO.md](docs/PROTOCOLO.md)).
