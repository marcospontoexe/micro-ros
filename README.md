# micro-ROS no ESP32

Estudo prático de micro-ROS, a versão do ROS 2 para microcontroladores. Aqui um ESP32 vira um nó ROS 2 que troca mensagens pelo Wi-Fi com um computador, em dois exemplos que rodaram numa placa real: um ping-pong de mensagens e um robô de duas rodas comandado pelo tópico `/cmd_vel`. O repositório traz o código completo e um guia, em português, para reproduzir tudo do zero.

## Índice

- [Resumo](#resumo)
- [Como funciona](#como-funciona)
- [Exemplos](#exemplos)
- [Estrutura do repositório](#estrutura-do-repositório)
- [Como reproduzir](#como-reproduzir)
- [Documentação](#documentação)
- [Pontos técnicos](#pontos-técnicos)
- [Limitações conhecidas](#limitações-conhecidas)
- [Projetos relacionados](#projetos-relacionados)
- [Créditos e licença](#créditos-e-licença)

## Resumo

| Parte | Tecnologia |
| --- | --- |
| Microcontrolador | ESP32-WROOM-32, numa placa no estilo NodeMCU |
| Computador | Linux com ROS 2 Humble |
| Comunicação | micro-ROS (protocolo DDS-XRCE) por UDP no Wi-Fi, porta 8888 |
| Firmware | C++ no framework Arduino, com a API `rclc` do micro-ROS |
| Nó do computador | Python (`rclpy`), pacote `ament_python` |
| Ferramentas | PlatformIO, Arduino CLI, esptool, colcon |

## Como funciona

Um microcontrolador não tem a memória nem o sistema operacional que o ROS 2 completo exige. O micro-ROS divide o trabalho: o ESP32 roda um cliente enxuto, e um programa no computador, o agente, faz a ponte com o resto do sistema ROS 2.

```mermaid
flowchart LR
    subgraph esp["ESP32"]
        fw["Firmware com rclc"]
    end
    subgraph pc["Computador com ROS 2"]
        ag["micro_ros_agent"]
        nos["Nós ROS 2: pong_node, teleop, ros2 topic"]
    end
    fw -- "DDS-XRCE por UDP, porta 8888" --> ag
    ag -- "DDS" --> nos
```

Leia da esquerda para a direita. O firmware publica e assina tópicos com a API `rclc`. O agente recebe essas mensagens pelo Wi-Fi, no protocolo DDS-XRCE, e as repassa no DDS, o protocolo que os nós ROS 2 usam entre si. Para os outros nós, o ESP32 é um nó ROS 2 como qualquer outro: aparece no `ros2 node list` e seus tópicos aparecem no `ros2 topic list`. A explicação completa, camada por camada, está em [Arquitetura do micro-ROS](docs/01-arquitetura.md).

## Exemplos

Os dois exemplos rodaram num ESP32 real, com o agente num computador na mesma rede Wi-Fi.

<!-- PENDENTE: adicionar foto ou vídeo do robô e um trecho real do monitor serial. -->

### Ping-pong

O ESP32 (nó `esp32_ping_node`) publica `ping #1` em `/ping`. Um nó Python no computador (`pong_node`) responde em `/pong` com `pong #1 to "ping #1"`, e cada pong faz o ESP32 mandar o ping seguinte, a cerca de uma troca por segundo (o ritmo vem de um `delay(1000)` no callback do ESP32). O exemplo existe em duas versões, uma para o PlatformIO e outra para o Arduino CLI, que usam bibliotecas micro-ROS diferentes.

Detalhes e código explicado: [Exemplo ping-pong](docs/04-exemplo-ping-pong.md).

### Robô com motores e LEDs

O ESP32 (nó `esp32_motor_control_node`) controla dois motores por um driver de ponte H e dois LEDs:

| Entrada | Tipo | Efeito |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | Anda para frente ou para trás, gira no lugar ou para |
| `/led_control` | `std_msgs/String` | Liga, desliga ou faz piscar o LED vermelho ou o verde (`red:blink`, `green:on`...) |
| Timer de 200 ms | — | Faz piscar os LEDs que estão no modo `blink` |

As duas assinaturas e o timer são atendidos pelo mesmo executor. Dá para dirigir o robô pelo teclado com o `teleop_twist_keyboard`.

Detalhes, ligações e testes: [Timers e executores](docs/05-timers-executores.md).

## Estrutura do repositório

| Caminho | Conteúdo |
| --- | --- |
| [docs/](docs/) | O guia completo, em cinco capítulos |
| [exemplos/microros_ping_platformio/](exemplos/microros_ping_platformio/) | Ping-pong para o PlatformIO (`platformio.ini` e `src/main.cpp`) |
| [exemplos/microros_ping_node/](exemplos/microros_ping_node/) | Ping-pong para o Arduino CLI |
| [exemplos/microros_motor_led_node/](exemplos/microros_motor_led_node/) | Robô com motores e LEDs, para o Arduino CLI |
| [exemplos/pong_reply_node/](exemplos/pong_reply_node/) | Pacote ROS 2 com o nó `pong_node` |
| [ferramentas/flash_tool.py](ferramentas/flash_tool.py) | Grava os binários no ESP32 pela USB, com o esptool |
| [ferramentas/arduino_prepare.sh](ferramentas/arduino_prepare.sh) | Configura o Arduino CLI e instala o core do ESP32 |
| [imagens/](imagens/) | Diagramas e capturas usados na documentação |

Cada pasta de firmware traz um `secrets.example.h`. O `secrets.h` de verdade, com o nome e a senha do Wi-Fi e o IP do agente, fica fora do git.

## Como reproduzir

Você vai precisar de:

- um computador com Ubuntu 22.04 e ROS 2 Humble;
- uma placa ESP32-WROOM-32 e um cabo USB que transmita dados;
- uma rede Wi-Fi de 2,4 GHz onde o computador e o ESP32 se enxerguem;
- para o robô: dois motores DC, um driver de ponte H dupla e dois LEDs.

Os passos, cada um com o seu capítulo:

1. Instalar e rodar o agente micro-ROS e descobrir o IP do computador: [capítulo 2](docs/02-agente.md).
2. Criar o `secrets.h`, compilar e gravar o firmware: [capítulo 3](docs/03-firmware-esp32.md).
3. Compilar e rodar o nó pong, ligar o ESP32 e verificar a troca de mensagens: [capítulo 4](docs/04-exemplo-ping-pong.md).
4. Montar o robô e testá-lo com `/cmd_vel` e `/led_control`: [capítulo 5](docs/05-timers-executores.md).

Quem já tem o repositório clonado em `~/micro-ros`, o agente instalado, o pacote `pong_reply_node` compilado no `~/ros2_ws` e o `include/secrets.h` preenchido pode rodar o ping-pong em três terminais, nesta ordem:

```bash
# Terminal 1: agente
cd ~/microros_ws && source install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

# Terminal 2: nó pong
cd ~/ros2_ws && source install/setup.bash
ros2 run pong_reply_node pong

# Terminal 3, o do PlatformIO no VS Code: grava o firmware e abre o monitor serial
cd ~/micro-ros/exemplos/microros_ping_platformio
pio run --target upload && pio device monitor -b 115200
```

> Os exemplos foram testados com o código original das anotações. A separação das credenciais no `secrets.h` veio depois, na organização deste repositório, e esta versão ainda não foi recompilada na placa.

## Documentação

1. [Arquitetura do micro-ROS](docs/01-arquitetura.md): por que o ROS 2 não cabe num microcontrolador, cliente e agente, as camadas do cliente.
2. [Instalar e rodar o agente micro-ROS](docs/02-agente.md): compilação com o `micro_ros_setup`, porta 8888, IP do computador.
3. [Compilar e gravar o firmware no ESP32](docs/03-firmware-esp32.md): porta serial, botões BOOT e EN, PlatformIO, Arduino CLI e `flash_tool.py`.
4. [Exemplo ping-pong](docs/04-exemplo-ping-pong.md): o código do cliente parte por parte, o nó pong, a ordem de execução e a verificação.
5. [Timers e executores](docs/05-timers-executores.md): o robô com motores e LEDs, o timer, o executor e o mapeamento de `/cmd_vel` para PWM.

## Pontos técnicos

O que o projeto exercita, com o lugar onde cada coisa aparece:

- **Divisão cliente e agente.** O ESP32 não roda DDS. Ele fala DDS-XRCE com o agente, que cria as entidades DDS em nome dele ([capítulo 1](docs/01-arquitetura.md#cliente-e-agente)).
- **Memória estática nas mensagens.** Cada `std_msgs/String` aponta para um buffer fixo, com `capacity` e `size` preenchidos antes de receber ou publicar ([capítulo 4](docs/04-exemplo-ping-pong.md#mensagens-com-memória-própria)).
- **Executor do `rclc` dimensionado à mão.** O número de handles reserva espaço para duas assinaturas e um timer, e um item a mais sem ajustar esse número deixaria de ser atendido ([capítulo 5](docs/05-timers-executores.md#o-executor)).
- **Dois fluxos de compilação.** O PlatformIO compila o micro-ROS a partir do código-fonte. O Arduino CLI usa o micro-ROS pré-compilado e gera binários que o `flash_tool.py` grava nos endereços `0x1000`, `0x8000` e `0x10000` ([capítulo 3](docs/03-firmware-esp32.md#qual-caminho-seguir)).
- **Comando de motores a partir do `/cmd_vel`.** Zona morta de 0,05, PWM limitado entre 150 e 215 e prioridade do movimento linear sobre o giro ([capítulo 5](docs/05-timers-executores.md#como-o-cmd_vel-vira-movimento)).
- **Credenciais fora do código.** Nome e senha do Wi-Fi e IP do agente ficam num `secrets.h` ignorado pelo git.

## Limitações conhecidas

Os exemplos são didáticos. Os capítulos [4](docs/04-exemplo-ping-pong.md#limitações-do-exemplo) e [5](docs/05-timers-executores.md#limitações-do-exemplo) detalham o que mudaria num robô de verdade. As principais limitações:

- O firmware procura o agente só ao iniciar. Se o agente reiniciar, o ESP32 precisa ser reiniciado também.
- No ping-pong, o primeiro ping não é repetido, e o `delay(1000)` dentro do callback trava o executor por 1 segundo a cada troca.
- No robô, os motores mantêm o último comando se a comunicação cair, e não há curvas: o robô anda reto ou gira no lugar.
- O firmware não confere os códigos de retorno das funções do micro-ROS.

## Projetos relacionados

- [comunication_serial](https://github.com/marcospontoexe/comunication_serial): ponte serial entre um ESP32 com FreeRTOS e o ROS 2, com confirmação de cada mensagem e parada de emergência quando o computador deixa de mandar heartbeats. Foi feita para um robô cujo ROS 2 usa o Zenoh (`rmw_zenoh_cpp`), que o micro-ROS não suporta.

## Créditos e licença

As anotações seguem um curso de micro-ROS da plataforma [The Construct](https://www.theconstruct.ai/). Os exemplos e o `flash_tool.py` partem do material do curso. A versão PlatformIO do ping-pong foi adaptada pelo autor, e a organização em arquivos, as credenciais no `secrets.h` e as correções do nó pong foram feitas na preparação deste repositório. O diagrama de arquitetura usado no capítulo 1 é do projeto [micro-ROS](https://micro.ros.org/).

Código sob a [licença MIT](LICENSE).
