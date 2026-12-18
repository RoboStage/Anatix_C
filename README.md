# Anatix para Arduino

Biblioteca de telemetria em tempo real para robôs, feita para o **Anatix do RoboStage**.
Com o cabo USB conectado, o robô envia variáveis, eventos, estados, sessões e tempos de
execução para o computador, que analisa o desempenho ao vivo, grava, reproduz e compara
execuções.

- **Sem cabo, sem custo:** nada é transmitido até o computador pedir.
- **Nunca trava o robô:** os pacotes vão para um buffer de tamanho fixo que a serial
  esvazia aos poucos; o que não cabe é descartado e contado.
- **Leve:** sem alocação dinâmica; nomes ficam na Flash (não gastam RAM).
- **Some na competição:** `#define ANATIX_DISABLE` remove todo o código de telemetria.

Funciona em AVR (Uno, Nano, Mega, Leonardo), ESP32, ESP8266, RP2040, SAMD e outras
placas com `Serial`.

## Dois protocolos

| | **ATP 1.0** (novo) | **v1** (texto `$ANX`) |
|---|---|---|
| Formato | JSON, um pacote por linha | texto com checksum |
| Variáveis | em lote (`put` + `update`), na frequência definida | uma linha por valor |
| Sessões, schema, metadados | ✅ | — |
| Eventos com nível (`warning`, `error`, `decision`…) | ✅ | viram mensagens |
| Saúde da conexão (sequência, ping/pong, buffer) | ✅ | contador de descartes |
| Especificação | [docs/ATP.md](docs/ATP.md) | [docs/PROTOCOLO.md](docs/PROTOCOLO.md) |

O robô fala os dois. **Quem escolhe é o computador**, no handshake: o Anatix v1.1 pede
ATP (`ATP PING`); versões anteriores do RoboStage pedem v1 (`ANX PING`) e continuam
funcionando sem nenhuma mudança no seu código.

## Instalação

**Arduino IDE:** baixe o repositório como .zip e use
*Sketch → Incluir Biblioteca → Adicionar biblioteca .ZIP*.

**Manual:** copie a pasta para `Documentos/Arduino/libraries/Anatix`.

**PlatformIO:** em `platformio.ini`, adicione o repositório a `lib_deps`.

## Uso

```cpp
#include <Anatix.h>

void setup() {
  Serial.begin(115200);
  ANX_BEGIN(Serial, "Seguidor-OBR");

  ANX_DECLARE("sensor.left", "Refletância esquerda", "", "Sensores");  // opcional
  ANX_META("codeVersion", "pid-v3");                                    // opcional
  ANX_SESSION_START("Corrida");                                         // opcional
}

void loop() {
  ANX_PUT("sensor.left", esq);               // vai no próximo lote de telemetria
  ANX_PUT("pid.output", correcao);
  ANX_PUT("linha.ok", esq < 500);            // números, booleanos...
  ANX_PUT("auto.state", "resgate");          // ...e textos

  if (perdeuLinha) ANX_WARNING("linha perdida");    // evento com nível
  { ANX_SCOPE("pid"); calculaPID(); }               // mede o tempo do bloco

  ANX_UPDATE();                              // obrigatório, 1x por loop
}
```

Exemplos em [`examples/`](examples):

| Exemplo | Mostra |
|---|---|
| `Basico` | o mínimo: um valor, um estado, um evento |
| `SeguidorDeLinha` | a API clássica (v1) com PID e ultrassom |
| `PerfilSeguidorDeLinha` | perfil *Line Follower*: schema, metadados, uma sessão por corrida com resultado, eventos de perda/recuperação da linha |
| `RotinaAutonoma` | perfil *Autonomous*: máquina de estados, decisões e ações na Event Timeline, duração das etapas |

### Variáveis

| Macro | O que faz |
|---|---|
| `ANX_PUT(chave, v)` | guarda o valor mais recente (número, `bool` ou texto). `ANX_UPDATE()` envia as variáveis alteradas em lotes, na frequência de telemetria (padrão 20 Hz; 10 Hz no Uno/Nano) |
| `ANX_VALUE(nome, v)` | API clássica; no ATP é igual a `ANX_PUT` |
| `ANX_VALUE_EVERY(nome, v, ms)` | idem, com limite de frequência |

Use os nomes dos **perfis de telemetria** do Anatix quando fizer sentido
(`sensor.left`, `line.error`, `pid.output`, `gyro.heading`, `motor.left.speed`,
`auto.state`…): o dashboard do perfil já sabe onde colocar cada um.

Textos passados a `put` precisam continuar existindo até o envio: use textos fixos
(`"resgate"`) ou variáveis globais, não um `char[]` local.

### Eventos

| Macro | Nível no ATP |
|---|---|
| `ANX_INFO(msg)` | `info` |
| `ANX_WARNING(msg)` | `warning` |
| `ANX_ERROR(msg)` | `error` |
| `ANX_DECISION(msg)` | `decision` |
| `ANX_ACTION(msg)` | `action` |
| `ANX_SUCCESS(msg)` | `success` |
| `ANX_MARKER(msg)` | `marker` |
| `ANX_EVENT_LEVEL(nivel, nome, n)` | qualquer nível, com nome e número (ex.: `ANX_LEVEL_SUCCESS`) |
| `ANX_EVENT(nome)` / `ANX_EVENT_DATA(nome, n)` | `info`, com nome e número |
| `ANX_STATE(maquina, estado)` | `state` (só quando muda) + variável de texto `maquina` |
| `ANX_LOG(texto)` | `info`, com o texto em `message` |

### Sessões

```cpp
ANX_SESSION_START("Teste de navegação");   // pacotes passam a levar o sessionId
// ... execução ...
ANX_SESSION_END(ANX_RESULT_SUCCESS);        // ou _FAILURE, _PARTIAL, _NOT_EVALUATED
```

Uma sessão iniciada pelo robô é o modo de gravação **Automático** do Session Recorder:
o Anatix grava sozinho do `START` ao `END` e guarda resultado, duração, amostras e
eventos. Nos modos Manual, Por duração e Por tentativa (LabTest) quem decide é o
computador, e o robô não precisa chamar nada.

### Schema e metadados

```cpp
ANX_DECLARE("gyro.heading", "Orientação", "deg", "Navigation");   // número
ANX_DECLARE_BOOL("line.found", "Linha encontrada", "Sensores");
ANX_DECLARE_TEXT("auto.state", "Estado autônomo", "Autonomous");

ANX_META("codeVersion", "v1.4");        // versão do código (ou commit)
ANX_META("robotVersion", "chassi-b");   // configuração mecânica
ANX_META("competition", "obr");
ANX_META("profile", "line-follower");   // perfil de telemetria
```

Declarar é opcional: variáveis não declaradas aparecem do mesmo jeito. A declaração só
dá ao Anatix nome amigável, unidade, tipo e grupo de antemão. Chame depois do
`ANX_BEGIN`.

### Tempos e relatórios automáticos

`ANX_SCOPE(nome)` cronometra o bloco `{ }` onde está; `ANX_SECTION_BEGIN/END` faz o
mesmo à mão. A cada 250 ms o robô envia sozinho (heartbeat no ATP, frames `L`/`T` no
v1): **loops por segundo**, tempo médio e pior tempo do loop, tempo das seções,
**RAM livre**, **descartes** e, no ATP, a ocupação do buffer de envio.

**Regras:** nomes entre aspas, sem vírgulas. Uma seção não pode ser aninhada nela mesma.

### Métodos da classe

As macros chamam o objeto global `Anatix`. Ele também aceita chaves e textos na RAM,
como na proposta de SDK do Anatix:

```cpp
Anatix.begin(Serial, "robot-01");
Anatix.startSession("Line Follower");
Anatix.put("sensor.left", leftSensor);
Anatix.event(ANX_LEVEL_INFO, "Curva concluída");
Anatix.update();
Anatix.endSession(ANX_RESULT_SUCCESS);

Anatix.connected();                 // true enquanto o computador estiver ouvindo
Anatix.protocol();                  // ANX_PROTOCOL_ATP ou ANX_PROTOCOL_V1
Anatix.setTelemetryRate(50);        // lotes de telemetria por segundo (1 a 100)
Anatix.setReportPeriod(500);        // período do heartbeat / relatórios (ms)
Anatix.flush();                     // envia já a fila do ATP (espera a serial)
Anatix.setLineHandler(minhaFuncao); // recebe linhas da Serial que não são do Anatix
```

Use `setLineHandler` se o seu código também lê comandos pela `Serial`: o Anatix lê as
linhas e repassa as que não são dele.

```cpp
void meusComandos(const char *linha) {
  if (strcmp(linha, "parar") == 0) pararMotores();
}
// no setup(): Anatix.setLineHandler(meusComandos);
```

### `Serial.print` junto com o ATP

No ATP, um pacote pode ficar alguns milissegundos na fila até a serial terminar de
enviá-lo. Um `Serial.print()` do seu programa nesse meio-tempo corta o pacote, que o
Anatix descarta. Prefira `ANX_LOG`/`ANX_INFO`; se precisar do `Serial.print`, chame
`Anatix.flush()` antes.

## Configuração

Defina **no sketch, antes do `#include <Anatix.h>`**:

| Define | Padrão | Descrição |
|---|---|---|
| `ANATIX_DISABLE` | — | remove todo o código de telemetria |
| `ANATIX_NO_ATP` | — | só o protocolo v1 (veja *Memória*) |
| `ANATIX_TX_BUFFER` | 256 (Uno) / 512 (Mega) / 1024 | buffer de envio do ATP, em bytes |
| `ANATIX_TELEMETRY_HZ` | 10 (Uno) / 20 | lotes de telemetria por segundo |
| `ANATIX_MAX_VARS` | 10 (Uno) / 24 (Mega) / 32 | variáveis distintas em `put` |
| `ANATIX_MAX_SCHEMA` | 6 / 16 / 24 | variáveis declaradas |
| `ANATIX_MAX_META` | 4 / 8 | metadados |
| `ANATIX_MAX_CHANNELS` | 8 (Uno) / 32 | `_EVERY` + estados + seções |
| `ANATIX_TIMEOUT_MS` | 2000 | tempo sem contato até parar de transmitir |
| `ANATIX_REPORT_MS` | 250 | período do heartbeat / relatórios |
| `ANATIX_RX_BUFFER` | 32 | tamanho máximo de um comando recebido |

Os limites do ATP (`ANATIX_TX_BUFFER`, `_MAX_VARS`, `_MAX_SCHEMA`, `_MAX_META`,
`_TELEMETRY_HZ`) valem mesmo na Arduino IDE, porque os buffers são criados no próprio
sketch.

## Memória

Medido com o avr-gcc 7.3 da Arduino IDE (exemplo `Basico`):

| | Uno — Flash | Uno — RAM | Mega — Flash | Mega — RAM |
|---|---|---|---|---|
| 0.1.0 | 6,6 KB | 539 B | — | — |
| 0.2.0 com ATP (padrão) | 20,9 KB | 1251 B | 23,1 KB | 2831 B |
| 0.2.0 com `ANATIX_NO_ATP` | 9,3 KB | 580 B | 11,5 KB | 1582 B |

No Uno/Nano o ATP ocupa cerca de 11 KB de Flash e 670 B de RAM. Se o seu programa não
couber, use `#define ANATIX_NO_ATP`: o robô continua funcionando com o Anatix, pelo
protocolo v1, e perde só os recursos da tabela acima. No Mega, ESP32 e demais, deixe
o ATP ligado.

Tempo de CPU no Uno a 16 MHz (simulado, 5 variáveis por volta, 10 Hz): `ANX_PUT` leva
~20 µs por variável e `ANX_UPDATE` ~0,4 ms em média, com pico de ~3,5 ms na volta em que
um lote é montado.

## Desempenho

A 115200 baud cabem cerca de 11 KB/s. Um lote de telemetria ATP com 5 variáveis tem
~200 bytes, então 20 lotes/s ocupam ~35% da serial. Se o heartbeat mostrar descartes
(`drops`) ou o buffer cheio (`buffer.peak` perto de `buffer.size`):

- diminua a frequência (`Anatix.setTelemetryRate(10)`) ou o número de variáveis;
- use 250000 ou 500000 baud dos dois lados.

Eventos, estados e sessões nunca são descartados: se o buffer estiver cheio, eles
esperam a serial (o loop pode atrasar alguns milissegundos nesse momento).

## Protocolo

O ATP está especificado em [`docs/ATP.md`](docs/ATP.md), para quem for implementar o
lado do computador ou outra biblioteca. Exemplo de pacote:

```json
{"protocol":"atp/1.0","type":"telemetry","deviceId":"Seguidor-OBR","sessionId":"3E91-1","sequence":142,"timestamp":2840,"data":{"sensor.left":42,"pid.output":-12.400}}
```

Para inspecionar sem o site: abra o Monitor Serial a 115200 baud e envie `ATP PING 1`
(ou `ANX PING`, para o v1). As mensagens param após 2 s sem novo PING.

## Estrutura

```
├── library.properties     metadados da biblioteca
├── keywords.txt           destaque de sintaxe na Arduino IDE
├── src/
│   ├── Anatix.h           API, configuração e macros
│   ├── Anatix.cpp         núcleo e protocolo v1
│   └── AnatixATP.cpp      motor do ATP (fica de fora com ANATIX_NO_ATP)
├── examples/              Basico, SeguidorDeLinha, PerfilSeguidorDeLinha, RotinaAutonoma
├── docs/ATP.md            especificação do ATP 1.0
├── docs/PROTOCOLO.md      especificação do protocolo v1
└── extras/test/           testes no PC (ignorados pela Arduino IDE): make -C extras/test
```
