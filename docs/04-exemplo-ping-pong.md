# Exemplo ping-pong

Neste exemplo, um ESP32 e um computador trocam mensagens sem parar: o ESP32 publica um "ping", um nó ROS 2 no computador responde com um "pong", e cada pong faz o ESP32 mandar o próximo ping. Este capítulo explica o código dos dois lados, mostra em que ordem rodar as peças e como confirmar que a troca está acontecendo. Ele supõe que o [agente está instalado](02-agente.md) e que você já sabe [gravar o firmware](03-firmware-esp32.md).

## Índice

- [O que acontece](#o-que-acontece)
- [O código do cliente, por partes](#o-código-do-cliente-por-partes)
- [Diferenças entre a versão PlatformIO e a versão Arduino CLI](#diferenças-entre-a-versão-platformio-e-a-versão-arduino-cli)
- [O nó pong no computador](#o-nó-pong-no-computador)
- [Como rodar tudo](#como-rodar-tudo)
- [Como verificar se deu certo](#como-verificar-se-deu-certo)
- [Erros comuns](#erros-comuns)
- [Limitações do exemplo](#limitações-do-exemplo)

## O que acontece

São três peças:

| Peça | Onde roda | Código |
| --- | --- | --- |
| Cliente micro-ROS, nó `esp32_ping_node` | ESP32 | [microros_ping_node.ino](../exemplos/microros_ping_node/microros_ping_node.ino) ou [main.cpp](../exemplos/microros_ping_platformio/src/main.cpp) |
| Agente micro-ROS | Computador | `micro_ros_agent`, instalado no [capítulo 2](02-agente.md) |
| Nó `pong_node` | Computador | [pong.py](../exemplos/pong_reply_node/pong_reply_node/pong.py) |

Os dois tópicos usam o tipo `std_msgs/String`: o ESP32 publica em `/ping` e assina `/pong`, e o `pong_node` faz o contrário.

```mermaid
sequenceDiagram
    participant E as ESP32 (esp32_ping_node)
    participant A as Agente micro-ROS
    participant P as pong_node
    E->>A: o agente está ativo?
    A-->>E: sim
    E->>A: publica ping 1 em /ping
    A->>P: entrega ping 1
    P->>A: publica pong 1 em /pong
    A->>E: entrega pong 1
    Note over E: pong_callback publica ping 2 e espera 1 s
    E->>A: ping 2 em /ping
```

Leia o diagrama de cima para baixo, como uma linha do tempo. Antes de qualquer mensagem, o ESP32 confirma que o agente responde. Depois, cada pong que chega faz o ESP32 publicar o ping seguinte, então a troca se mantém sozinha a partir do primeiro ping.

## O código do cliente, por partes

Os trechos abaixo vêm de [microros_ping_node.ino](../exemplos/microros_ping_node/microros_ping_node.ino), a versão para o Arduino CLI, alguns resumidos sem as mensagens de depuração. A versão PlatformIO tem a mesma lógica; as diferenças estão na [seção seguinte](#diferenças-entre-a-versão-platformio-e-a-versão-arduino-cli).

### Bibliotecas

```cpp
#include <WiFi.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <std_msgs/msg/string.h>
```

- `WiFi.h` conecta o ESP32 à rede sem fio (vem do core do ESP32).
- `micro_ros_arduino.h` configura o transporte do micro-ROS, aqui UDP pelo Wi-Fi.
- `rcl` e `rclc` são as bibliotecas em C que criam o nó, os publicadores, os assinantes e o executor.
- `std_msgs/msg/string.h` define a estrutura da mensagem `std_msgs/String`.

### Credenciais e estruturas do micro-ROS

```cpp
#include "secrets.h"

char ssid[] = WIFI_SSID;
char password[] = WIFI_PASSWORD;
char agent_ip[] = AGENT_IP;
uint32_t agent_port = 8888; // porta UDP do agente micro-ROS
```

Os valores vêm do `secrets.h` (veja [Credenciais](03-firmware-esp32.md#credenciais-o-arquivo-secretsh)). O `agent_ip` e o `agent_port` precisam apontar para o computador onde o agente está rodando.

Em seguida, o código declara as estruturas do micro-ROS como variáveis globais, porque elas precisam existir durante toda a execução:

| Variável | Tipo | Para que serve |
| --- | --- | --- |
| `node` | `rcl_node_t` | O nó `esp32_ping_node` no grafo ROS 2 |
| `support` | `rclc_support_t` | Contexto de inicialização do micro-ROS e alocador de memória |
| `allocator` | `rcl_allocator_t` | Define como o micro-ROS obtém memória |
| `ping_pub` | `rcl_publisher_t` | Publicador do tópico `/ping` |
| `pong_sub` | `rcl_subscription_t` | Assinante do tópico `/pong` |
| `executor` | `rclc_executor_t` | Chama os callbacks quando chegam dados |

### Mensagens com memória própria

```cpp
std_msgs__msg__String ping_msg;
std_msgs__msg__String pong_msg;

char ping_data[64];
char data_buf[128];
```

Esta é a parte que mais difere de um nó ROS 2 num PC. Uma `std_msgs__msg__String` em C tem três campos: `data.data` (ponteiro para os caracteres), `data.size` (quantos caracteres estão em uso) e `data.capacity` (quanto cabe). O micro-ROS evita alocar memória dinamicamente, então a mensagem não traz espaço próprio. O código reserva dois vetores fixos: `ping_data`, para o texto que sai, e `data_buf`, para o texto que chega.

Antes de usar cada mensagem, o código aponta `data.data` para o vetor e preenche `capacity` e `size`:

```cpp
std_msgs__msg__String__init(&pong_msg);
pong_msg.data.data = data_buf;
pong_msg.data.capacity = sizeof(data_buf);
pong_msg.data.size = 0;
```

A mensagem de entrada precisa disso antes de ser registrada no executor, porque é nela que o micro-ROS vai escrever o pong recebido. A de saída precisa antes de cada `rcl_publish`. Esquecer esse passo é uma causa comum de mensagens com lixo e de travamentos.

### Encontrar a rede e o agente

`connectWiFi()` chama `WiFi.begin()` e espera a conexão por até 15 segundos (`timeout_ms = 15000`). Se a rede não responder, o `setup()` imprime `[SETUP] WiFi failed, halting.` e para num laço infinito.

Com a rede no ar, o código configura o transporte e procura o agente:

```cpp
set_microros_wifi_transports(ssid, password, agent_ip, agent_port);
pingAgent();
```

`pingAgent()` chama `rmw_uros_ping_agent(1000, 1)`, que faz uma tentativa de contato com o agente e espera até 1000 ms pela resposta. Enquanto o agente não responde, a função imprime `...` e tenta de novo. Só depois que o agente responde o programa continua.

### Criar o nó, o publicador e o assinante

```cpp
allocator = rcl_get_default_allocator();
rclc_support_init(&support, 0, NULL, &allocator);
rclc_node_init_default(&node, "esp32_ping_node", "", &support);

rclc_publisher_init_default(
    &ping_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/ping");
rclc_subscription_init_default(
    &pong_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/pong");
```

A sequência é a mesma de um nó ROS 2 em C: inicializar o suporte com o alocador padrão, criar o nó e criar o publicador e o assinante. `ROSIDL_GET_MSG_TYPE_SUPPORT` informa o tipo da mensagem de cada tópico.

### O executor e o callback

```cpp
rclc_executor_init(&executor, &support.context, 1, &allocator);
rclc_executor_add_subscription(&executor, &pong_sub, &pong_msg,
                               &pong_callback, ON_NEW_DATA);
```

O executor é um pequeno escalonador: ele verifica se chegou algo e chama o callback certo. O `1` é o número de itens que ele vai gerenciar, aqui só a assinatura de `/pong`. O `ON_NEW_DATA` faz o callback rodar apenas quando há mensagem nova.

O callback recebe a mensagem como `const void *`, porque a interface em C é genérica, e a converte para o tipo certo:

```cpp
void pong_callback(const void *msgin) {
  const std_msgs__msg__String *pong = (const std_msgs__msg__String *)msgin;
  Serial.printf("[ESP32] Got PONG: '%s'\n", pong->data.data);

  ping_count++;
  snprintf(ping_data, sizeof(ping_data), "ping #%d", ping_count);
  ping_msg.data.data = ping_data;
  ping_msg.data.size = strlen(ping_data);
  ping_msg.data.capacity = sizeof(ping_data);

  rcl_publish(&ping_pub, &ping_msg, NULL);
  delay(1000);
}
```

A cada pong, ele monta o texto do próximo ping (`ping #2`, `ping #3`...), publica e espera 1 segundo. Esse `delay(1000)` é o que dá o ritmo de cerca de uma troca por segundo.

### O primeiro ping e o laço principal

O último trecho do `setup()` publica o `ping #1` manualmente, porque sem ele nenhum pong chegaria e o callback nunca rodaria. Os pings seguintes saem do callback.

```cpp
void loop() {
  if (ping_count == 1) {
    Serial.println("We exited the setup");
  }
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
}
```

`rclc_executor_spin_some` processa o que chegou, esperando no máximo 100 ms (`RCL_MS_TO_NS` converte milissegundos em nanossegundos, a unidade da API). O `if` é só depuração: imprime uma mensagem a cada volta do laço até chegar o primeiro pong.

O LED da placa (GPIO 2 nas placas NodeMCU, ou o `LED_BUILTIN` que a placa definir) pisca por 200 ms no início do `setup()`, sinal visual de que o programa começou.

## Diferenças entre a versão PlatformIO e a versão Arduino CLI

As duas versões fazem a mesma coisa, mas usam bibliotecas micro-ROS diferentes, e a função que configura o Wi-Fi recebe o IP do agente de formas diferentes:

| | Arduino CLI | PlatformIO |
| --- | --- | --- |
| Arquivo | [microros_ping_node.ino](../exemplos/microros_ping_node/microros_ping_node.ino) | [src/main.cpp](../exemplos/microros_ping_platformio/src/main.cpp) |
| Biblioteca | `micro_ros_arduino` (micro-ROS já compilado) | `micro_ros_platformio` (compila o micro-ROS no primeiro build) |
| Cabeçalho | `micro_ros_arduino.h` | `micro_ros_platformio.h` e `Arduino.h` |
| Credenciais | `char ssid[]`, `char password[]` | `const char *ssid`, `const char *password` |
| IP do agente | texto (`char agent_ip[]`) | objeto `IPAddress`, convertido do texto com `agent_ip.fromString(agent_ip_str)` |
| Chamada | `set_microros_wifi_transports(ssid, password, agent_ip, agent_port)` | `set_microros_wifi_transports((char*)ssid, (char*)password, agent_ip, agent_port)` |

Na versão PlatformIO, o arquivo é `.cpp` e não `.ino`, então ele inclui `Arduino.h` explicitamente (o Arduino CLI faz isso sozinho nos sketches).

## O nó pong no computador

O [pong.py](../exemplos/pong_reply_node/pong_reply_node/pong.py) é um nó ROS 2 em Python, dentro do pacote `pong_reply_node`:

- cria o nó `pong_node`;
- assina `/ping` e publica em `/pong`, os dois com fila de 10 mensagens;
- a cada ping recebido, registra `Received: <texto>` no log e publica `pong #N to "<texto do ping>"`.

Para compilar e rodar, copie o pacote para o `src/` de um workspace ROS 2:

```bash
mkdir -p ~/ros2_ws/src
cp -r ~/micro-ros/exemplos/pong_reply_node ~/ros2_ws/src/
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select pong_reply_node
source install/setup.bash
ros2 run pong_reply_node pong
```

O nó começa imprimindo `[INFO] [<horário>] [pong_node]: ROS2 PongNode initialized` e fica esperando pings.

O pacote traz os testes de estilo padrão do ROS 2 (flake8 e pep257; o de copyright está desativado porque os arquivos não têm cabeçalho de copyright). Para rodá-los:

```bash
cd ~/ros2_ws
colcon test --packages-select pong_reply_node
colcon test-result --verbose
```

## Como rodar tudo

A ordem importa. O ESP32 envia o `ping #1` uma única vez, no fim do `setup()`. Se o `pong_node` ainda não estiver rodando nesse momento, ninguém responde, nenhum pong chega e o ciclo nunca começa.

1. **Terminal 1, o agente:**

   ```bash
   cd ~/microros_ws
   source install/local_setup.bash
   ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
   ```

2. **Terminal 2, o nó pong:**

   ```bash
   cd ~/ros2_ws
   source install/setup.bash
   ros2 run pong_reply_node pong
   ```

3. **O ESP32:** com o firmware já gravado, ligue a placa ou aperte EN para reiniciá-la. Se quiser acompanhar as mensagens, abra antes um monitor serial a 115200 bauds, como o `pio device monitor -b 115200` ou o que o `flash_tool.py` oferece logo depois de gravar.

Os terminais 1 e 2 precisam do mesmo `ROS_DOMAIN_ID` (se você não mexeu nessa variável, os dois usam o padrão, 0). Com valores diferentes, o nó pong não enxerga os tópicos que o agente publica.

## Como verificar se deu certo

**No monitor serial do ESP32**, a sequência esperada é a abaixo. Ela foi montada a partir das mensagens `Serial.print` do código, e não é uma captura real: os IPs dependem da sua rede, e a quantidade de `...` e de `We exited the setup` varia.

```text
[WIFI] Connecting to SSID: nome-da-rede
......
[WIFI] Connected. IP Address: 192.168.1.60
[MICROROS] Pinging agent at 192.168.1.50:8888
[MICROROS] Agent found!
 Agent is up!
Node initialized
Success publisher
Success subscriber
Success excecutor
[ESP32] Sending initial PING: 'ping #1'
First ping sent
We exited the setup
[ESP32] pong_callback triggered
[ESP32] Got PONG: 'pong #1 to "ping #1"'
[ESP32] Sending PING: 'ping #2'
```

**No terminal do agente**, aparecem novas linhas quando o ESP32 se conecta, entre elas uma com `session established`.

**No terminal do nó pong**, uma linha por ping:

```text
[INFO] [<horário>] [pong_node]: Received: ping #1
[INFO] [<horário>] [pong_node]: Received: ping #2
```

**Com as ferramentas do ROS 2**, num terceiro terminal (depois de `source /opt/ros/humble/setup.bash`):

```bash
ros2 node list          # deve listar /esp32_ping_node e /pong_node
ros2 topic echo /pong   # mostra cada pong, com o texto pong #N to "ping #N"
ros2 topic hz /ping     # taxa dos pings
```

O `ros2 topic hz /ping` deve mostrar algo perto de 1 Hz, um pouco abaixo. A conta vem do código: entre um ping e o seguinte há o `delay(1000)` do callback, mais o tempo da mensagem ir e voltar pela rede, então o intervalo fica um pouco acima de 1 s.

## Erros comuns

**O monitor mostra `[WIFI] Connect timeout` e depois `[SETUP] WiFi failed, halting.`** O ESP32 não conseguiu entrar na rede em 15 segundos e parou. Confira o nome e a senha no `secrets.h` e se a rede é de 2,4 GHz (o ESP32 não conecta em 5 GHz). Depois, grave o firmware de novo.

**O monitor fica em `[MICROROS] Pinging agent at ...` com pontos sem fim.** O ESP32 não alcança o agente. Veja os [erros comuns do agente](02-agente.md#erros-comuns): IP errado, redes diferentes ou firewall.

**`We exited the setup` se repete sem parar e nenhum pong chega.** O `ping #1` saiu sem ninguém para responder. Normalmente o `pong_node` foi iniciado depois do ESP32, ou está com outro `ROS_DOMAIN_ID`. Com o nó pong rodando, aperte EN no ESP32 para reiniciar o ciclo.

**O texto recebido chega cortado ou com caracteres estranhos.** O buffer da mensagem não foi configurado (`data.data`, `capacity` e `size`) ou é pequeno demais para o texto. Veja [Mensagens com memória própria](#mensagens-com-memória-própria).

## Limitações do exemplo

O exemplo foi feito para ensinar o básico, e algumas escolhas dele não serviriam num robô de verdade:

- **O primeiro ping não é repetido.** Se ele se perder, o ciclo não começa até a placa ser reiniciada. Um timer que reenviasse o ping enquanto nenhum pong chega resolveria.
- **O `delay(1000)` dentro do callback trava o executor** por 1 segundo a cada troca. Nesse tempo, nenhuma outra mensagem é processada. O ritmo poderia vir de um timer do próprio executor, como no [capítulo de timers](05-timers-executores.md).
- **Não há reconexão.** O agente só é procurado no `setup()`. Se o agente reiniciar, o ESP32 continua publicando para uma sessão que não existe mais, até ser reiniciado.
- **Os códigos de retorno não são conferidos.** As funções `rclc_*` retornam um código de erro que o exemplo ignora, então mensagens como `Success publisher` aparecem mesmo se a criação falhar.

---

Anterior: [Compilar e gravar o firmware no ESP32](03-firmware-esp32.md) · [Voltar ao README](../README.md) · Próximo: [Timers e executores](05-timers-executores.md)
