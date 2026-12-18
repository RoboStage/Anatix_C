# Anatix Telemetry Protocol — ATP 1.0

Protocolo de telemetria do Anatix v1.1. É o mesmo para todas as bibliotecas
(Arduino/C++, Pybricks, e as que vierem) e independe do meio de transporte:
cabo serial, Bluetooth, WebSocket ou arquivo.

O protocolo de texto `$ANX` (v1, [PROTOCOLO.md](PROTOCOLO.md)) continua
funcionando. O robô fala os dois; **quem escolhe é o computador**, pelo primeiro
comando que envia (veja [Negociação](#negociação)).

---

## 1. Formato

- **Robô → computador:** um objeto JSON (UTF-8) por linha, terminado em `\n`.
- **Computador → robô:** comandos de texto curtos, um por linha (cabem nos 32
  bytes de recepção de um Arduino Uno).
- Linhas do robô que não começam com `{` são saída comum (`print`) e devem ir
  para o console. Linhas que começam com `{` mas não são JSON válido devem ser
  descartadas e contadas como inválidas.

### Envelope

Todo pacote enviado pelo robô tem estes campos:

```json
{
  "protocol": "atp/1.0",
  "type": "telemetry",
  "deviceId": "robot-01",
  "sessionId": "3fa2-1",
  "sequence": 142,
  "timestamp": 2840,
  ...
}
```

| Campo | Tipo | Descrição |
|---|---|---|
| `protocol` | string | Sempre `atp/1.0` nesta versão. |
| `type` | string | Finalidade do pacote (tabela abaixo). |
| `deviceId` | string | Nome do robô, definido em `begin()`. |
| `sessionId` | string | Só aparece **durante uma sessão** iniciada pelo robô. |
| `sequence` | inteiro | Contador por pacote, começa em 0 a cada conexão. |
| `timestamp` | inteiro | Tempo monotônico do robô, em ms. |

**Sequência:** o robô incrementa `sequence` também quando **descarta** um pacote
por falta de banda. Uma lacuna na sequência é, portanto, sempre perda real de
dados. Sequência repetida é pacote duplicado.

---

## 2. Mensagens do robô

| `type` | Quando | Campos próprios |
|---|---|---|
| `hello` | ao conectar e em resposta a `ATP HELLO` | `sdk`, `board`, `heartbeatMs`, `telemetryHz`, `buffer`, `session` |
| `schema` | ao conectar e quando uma variável é declarada | `variables` |
| `metadata` | ao conectar e quando um metadado muda | `data` |
| `telemetry` | na frequência de transmissão (`telemetryHz`) | `data` |
| `event` | quando o programa registra um acontecimento | `level`, `name`, `message`, `value` |
| `session_start` | quando o programa inicia uma sessão | `name` |
| `session_end` | quando o programa encerra a sessão | `result`, `duration`, `samples`, `events` |
| `heartbeat` | a cada `heartbeatMs` | `loop`, `ram`, `drops`, `buffer`, `sections` |
| `pong` | em resposta a `ATP PING <id>` | `id` |

### hello

```json
{"protocol":"atp/1.0","type":"hello","deviceId":"Seguidor-OBR","sequence":0,"timestamp":10,
 "sdk":"anatix-arduino/0.2.0","board":"atmega328p","heartbeatMs":250,"telemetryHz":20,
 "buffer":192,"session":null}
```

- `sdk`: biblioteca e versão (`anatix-arduino/…`, `anatix-pybricks/…`).
- `buffer`: maior pacote que o robô consegue montar sem bloquear, em bytes.
- `session`: nome da sessão em andamento ou `null`. Se houver, o `sessionId`
  vem no envelope.

### schema

Declara variáveis com antecedência, para o Anatix montar o dashboard sozinho.

```json
{"protocol":"atp/1.0","type":"schema","deviceId":"robot-01","sequence":1,"timestamp":11,
 "variables":[
   {"key":"gyro.heading","label":"Orientação","type":"number","unit":"deg","group":"Navigation"},
   {"key":"auto.state","label":"Estado autônomo","type":"string","group":"Autonomous"}
 ]}
```

`type` da variável: `number`, `boolean` ou `string`. `unit` e `group` são
opcionais. Um pacote `schema` pode trazer só parte das variáveis: o computador
**acumula** as declarações recebidas.

### metadata

```json
{"protocol":"atp/1.0","type":"metadata","deviceId":"robot-01","sequence":2,"timestamp":11,
 "data":{"codeVersion":"v1.4","robotVersion":"chassi-b","profile":"line-follower"}}
```

Pares chave → texto. Chaves convencionais (usadas pelo Session Recorder):

| Chave | Campo da sessão |
|---|---|
| `codeVersion` | Versão do código (versão ou commit) |
| `robotVersion` | Versão do robô (configuração mecânica) |
| `competition` | Competição (`obr`, `fll`, `ftc`, `wro`, `frc`…) |
| `profile` | Perfil de telemetria (`line-follower`, `navigation`, `mechanics`, `autonomous`, `teleop`, `custom`) |

### telemetry

```json
{"protocol":"atp/1.0","type":"telemetry","deviceId":"robot-01","sessionId":"3fa2-1",
 "sequence":142,"timestamp":2840,
 "data":{"sensor.left":42,"sensor.right":61,"pid.error":-19,"pid.output":-12.400,
         "line.found":true,"auto.state":"seguir_linha"}}
```

- Valores: número, `true`/`false`, texto, ou `null` (valor não finito: NaN, ±inf,
  ou fora do intervalo que a placa consegue imprimir).
- Cada pacote traz **as variáveis atualizadas desde o pacote anterior**, não
  todas. O valor de uma variável que não aparece é desconhecido naquele
  instante, não "repetido": o computador **não deve interpolar**.
- Se as variáveis não couberem num pacote, o robô envia vários pacotes
  seguidos (cada um com sua `sequence`).

### event

```json
{"protocol":"atp/1.0","type":"event","deviceId":"robot-01","sequence":143,"timestamp":2851,
 "level":"warning","name":"refletancia","message":"abaixo do limite","value":12}
```

| `level` | Exemplo |
|---|---|
| `info` | Programa iniciado. |
| `state` | Estado alterado (`name` = máquina, `value` = novo estado). |
| `warning` | Refletância abaixo do limite esperado. |
| `error` | Sensor deixou de responder. |
| `decision` | Obstáculo identificado à esquerda. |
| `action` | Motor de elevação acionado. |
| `success` | Etapa concluída. |
| `marker` | Marcador adicionado pela equipe. |

`name`, `message` e `value` são opcionais (`value` pode ser número ou texto).

### session_start / session_end

```json
{"protocol":"atp/1.0","type":"session_start","deviceId":"robot-01","sessionId":"3fa2-1",
 "sequence":40,"timestamp":1200,"name":"Teste de navegação"}

{"protocol":"atp/1.0","type":"session_end","deviceId":"robot-01","sessionId":"3fa2-1",
 "sequence":980,"timestamp":31200,"result":"success","duration":30000,"samples":600,"events":14}
```

- `sessionId` é gerado pelo robô: um prefixo aleatório por ligação + um contador.
- `result`: `success`, `failure`, `partial` ou `not_evaluated`.
- `samples`: pacotes `telemetry` montados na sessão (enviados **ou**
  descartados); `events`: eventos registrados.
- Uma sessão iniciada pelo robô corresponde ao modo de gravação **Automático**
  do Session Recorder. Nos modos Manual, Por duração e Por tentativa quem
  decide é o computador, e o robô não precisa saber.

### heartbeat

```json
{"protocol":"atp/1.0","type":"heartbeat","deviceId":"robot-01","sequence":200,"timestamp":5000,
 "loop":{"hz":529,"avgUs":1890,"maxUs":1930},"ram":812,"drops":0,
 "buffer":{"used":40,"peak":176,"size":192},
 "sections":{"pid":{"count":133,"avgUs":389,"maxUs":430}}}
```

- `loop`: frequência e tempos do loop no período.
- `ram`: memória livre em bytes, `-1` se a placa não informa.
- `drops`: pacotes descartados no período (telemetria, heartbeat) por falta de
  banda ou de espaço no buffer.
- `buffer`: ocupação atual, pico no período e tamanho do buffer de envio.
- `sections`: tempos de trechos cronometrados (`ANX_SCOPE`, `anx.scope`). Se
  não couberem todas, as restantes vão no próximo heartbeat.

### pong

```json
{"protocol":"atp/1.0","type":"pong","deviceId":"robot-01","sequence":201,"timestamp":5003,"id":17}
```

---

## 3. Comandos do computador

| Comando | Efeito |
|---|---|
| `ATP PING <id>` | Conecta (na primeira vez) e mantém a conexão viva. O robô responde `pong` com o mesmo `id` (inteiro de 0 a 2147483647). |
| `ATP HELLO` | Pede `hello`, `schema` e `metadata` novamente. |
| `ATP STOP` | Para de transmitir. |
| `ATP RATE <ms>` | Período do `heartbeat` (20 a 10000). |
| `ATP HZ <hz>` | Frequência de envio da telemetria (1 a 100). |
| `ATP RESET` | Zera as estatísticas agregadas (loop, seções, descartes, pico do buffer). |
| `ATP BW <bytes/s>` | Banda máxima (só Pybricks, 200 a 100000). |

- Envie `ATP PING` a cada ~500 ms. Sem PING por 2000 ms, o robô para de
  transmitir sozinho (cabo removido, aba fechada).
- O robô **só** aceita estes comandos. Nada recebido é executado como código,
  e o protocolo não tem comandos de movimento: o Anatix observa, não controla.
- Linhas que não começam com `ATP ` nem `ANX ` são repassadas ao programa do
  usuário (`setLineHandler` / `set_line_handler`).

## Negociação

| Primeiro comando | O robô passa a falar |
|---|---|
| `ANX PING` | protocolo v1 (`$ANX,…*CK`) — RoboStage atual |
| `ATP PING <id>` | ATP 1.0 (JSON) |

Trocar de comando troca o protocolo na hora (o robô reenvia o `hello`). Assim
um Anatix antigo continua funcionando com a biblioteca nova.

---

## 4. Saúde da conexão (lado do computador)

O ATP foi desenhado para que o Connection Health separe falhas do robô de
falhas de comunicação:

| Sinal | Como medir |
|---|---|
| Latência | Tempo entre enviar `ATP PING <id>` e receber `pong` com o mesmo `id`. |
| Perda de pacotes | Lacunas em `sequence`. |
| Duplicação | `sequence` repetida. |
| Descarte no robô | Campo `drops` do heartbeat (o robô estava sem banda). |
| Buffer | `buffer.used` / `buffer.peak` perto de `buffer.size`. |
| Taxa de recepção | Pacotes `telemetry` por segundo vs. `telemetryHz`. |
| Desconexão | Nenhum pacote por mais de 3 × `heartbeatMs`. |
| Reinício do robô | `timestamp` menor que o anterior (o robô reiniciou). |

Trechos sem dados devem aparecer como **lacunas** nos gráficos, nunca
preenchidos por interpolação.

---

## 5. Particularidades do Pybricks

- O limite do robô é a **banda** (balde de fichas, `ATP BW`), não um buffer de
  UART. No heartbeat, `buffer.size` é a capacidade do balde (banda ÷ 4),
  `buffer.used` o quanto dele está gasto agora e `buffer.peak` o máximo gasto
  no período. Perto de `size`, o robô está no limite da banda.
- Com o hub passado em `anx.begin()`, a variável `hub.battery` (V) é enviada
  sozinha a cada segundo e já vem declarada no `schema`.
- A biblioteca Pybricks não envia comandos nem eventos de controle: só lê os
  comandos `ATP …`/`ANX …` do stdin, como no Arduino.

## 6. Limites

| | Arduino Uno/Nano | Mega | ESP32 e outras | Pybricks |
|---|---|---|---|---|
| Buffer de envio (`buffer`) | 192 B | 512 B | 1024 B | 1024 B |
| Variáveis em `put` | 10 | 24 | 32 | 32 |
| Variáveis declaradas | 6 | 16 | 24 | 32 |
| Metadados | 4 | 8 | 8 | 8 |
| Comando recebido | 31 B | 31 B | 31 B | 31 B |

Chaves com até 48 caracteres, sem aspas. Use pontos para agrupar
(`motor.left.speed`), como nos perfis de telemetria do Anatix.
