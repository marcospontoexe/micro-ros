# Instalar e rodar o agente micro-ROS

Este passo a passo instala o agente micro-ROS num computador com Ubuntu e ROS 2 Humble e o deixa escutando o ESP32 pelo Wi-Fi. Ele é escrito para quem já tem o ROS 2 instalado e sabe usar um terminal Linux. Ao final, o agente estará rodando na porta UDP 8888 e você terá o endereço IP que o firmware do ESP32 precisa.

## Índice

- [Pré-requisitos](#pré-requisitos)
- [1. Criar o workspace do micro-ROS](#1-criar-o-workspace-do-micro-ros)
- [2. Instalar as dependências](#2-instalar-as-dependências)
- [3. Compilar as ferramentas de configuração](#3-compilar-as-ferramentas-de-configuração)
- [4. Criar e compilar o agente](#4-criar-e-compilar-o-agente)
- [5. Rodar o agente](#5-rodar-o-agente)
- [6. Descobrir o IP do computador](#6-descobrir-o-ip-do-computador)
- [Como verificar se deu certo](#como-verificar-se-deu-certo)
- [Erros comuns](#erros-comuns)

## Pré-requisitos

- **Ubuntu 22.04 com ROS 2 Humble.** Os exemplos usam a distribuição Humble do começo ao fim. Para instalar, siga o [guia oficial do ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).
- **colcon e rosdep**, as ferramentas de compilação e de dependências do ROS 2. Se ainda não tiver, instale com `sudo apt install python3-colcon-common-extensions python3-rosdep`. Na primeira vez que usar o rosdep no computador, rode também `sudo rosdep init`.
- **git**, para baixar o código: `sudo apt install git`.
- **O computador e o ESP32 na mesma rede Wi-Fi**, porque o ESP32 vai mandar mensagens UDP direto para o IP do computador.

Em todo terminal novo, carregue o ROS 2 antes de qualquer comando deste guia:

```bash
source /opt/ros/humble/setup.bash
```

Sem isso, os comandos `ros2` não existem e a variável `$ROS_DISTRO`, usada no passo 1, fica vazia.

## 1. Criar o workspace do micro-ROS

O agente é compilado a partir do código-fonte, com scripts do pacote `micro_ros_setup`. Esses scripts ficam num workspace próprio, separado do workspace onde você guarda seus pacotes (como o `~/ros2_ws`). Não crie esta pasta dentro de outro workspace: o colcon trataria os dois como um só.

```bash
mkdir -p ~/microros_ws
cd ~/microros_ws
git clone -b $ROS_DISTRO https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
```

O `-b $ROS_DISTRO` baixa a branch que corresponde à sua distribuição (`humble`). Ao terminar, existe a pasta `~/microros_ws/src/micro_ros_setup`.

## 2. Instalar as dependências

O `micro_ros_setup` depende de bibliotecas de comunicação, de compilação e de transporte. O rosdep lê as dependências declaradas no pacote e instala o que faltar:

```bash
cd ~/microros_ws
sudo apt update && rosdep update
rosdep install --from-paths src --ignore-src -y
```

O último comando termina com a mensagem `#All required rosdeps installed successfully`.

## 3. Compilar as ferramentas de configuração

Compile o workspace e carregue o resultado, para que os scripts do `micro_ros_setup` fiquem disponíveis como comandos `ros2 run`:

```bash
cd ~/microros_ws
colcon build
source install/local_setup.bash
```

## 4. Criar e compilar o agente

O script `create_agent_ws.sh` baixa, dentro do workspace atual, todo o código do agente: o executável `micro_ros_agent` e as bibliotecas de transporte, serialização e ponte com o DDS. Em seguida, `build_agent.sh` compila tudo:

```bash
cd ~/microros_ws
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
source install/local_setup.bash
```

A compilação do agente leva alguns minutos. Quando ela termina sem erros, o agente está instalado.

## 5. Rodar o agente

Inicie o agente escutando UDP sobre IPv4 na porta 8888:

```bash
cd ~/microros_ws
source install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

O terminal deve mostrar algo como o trecho abaixo (exemplo registrado nas anotações do curso; o número entre colchetes é o horário e muda a cada execução):

```text
[1679041670.087954] info     | UDPv4AgentLinux.cpp | init                     | running...             | port: 8888
[1679041670.088013] info     | Root.cpp            | set_verbose_level        | logger setup           | verbose_level: 4
```

A linha `running... | port: 8888` confirma que o agente está escutando. Deixe este terminal aberto: o agente precisa ficar rodando enquanto o ESP32 estiver ligado.

Por que UDP e por que 8888? O UDP manda mensagens sem abrir uma conexão e sem confirmar a entrega, o que o torna leve e rápido, adequado para leituras de sensor e comandos que se repetem o tempo todo. A porta pode ser qualquer porta UDP livre (de 0 a 65535). A 8888 é a usada nos exemplos de micro-ROS, e o firmware deste repositório espera exatamente ela (`agent_port = 8888`).

## 6. Descobrir o IP do computador

O ESP32 precisa de dois dados para encontrar o agente: o IP do computador na rede local e a porta (8888). Para ver o IP, rode num terminal do computador:

```bash
hostname -I
```

A saída lista os endereços IP do computador, como `192.168.1.50 172.17.0.1`. Use o que pertence à rede Wi-Fi onde o ESP32 vai se conectar, normalmente o que começa com `192.168.` ou `10.`. Endereços como `172.17.0.1` costumam ser de interfaces virtuais do Docker e não servem.

Anote esse IP. Ele vai no campo `AGENT_IP` do arquivo `secrets.h` do firmware, como mostra o capítulo [Compilar e gravar o firmware no ESP32](03-firmware-esp32.md#credenciais-o-arquivo-secretsh).

## Como verificar se deu certo

Com o agente rodando, abra outro terminal e confirme que há um processo escutando a porta UDP 8888:

```bash
ss -ulpn | grep 8888
```

Deve aparecer uma linha com `0.0.0.0:8888` e o nome `micro_ros_agent`. Quando um ESP32 se conectar, novas linhas aparecem no terminal do agente, entre elas uma com `session established`.

## Erros comuns

**`ros2: command not found` ou `Package 'micro_ros_setup' not found`.** O terminal não carregou o ROS 2 ou o workspace. Rode `source /opt/ros/humble/setup.bash` e, dentro de `~/microros_ws`, `source install/local_setup.bash`.

**`git clone` falha com `fatal: repository 'src/micro_ros_setup' does not exist`.** A variável `$ROS_DISTRO` estava vazia, então o `-b` recebeu o endereço do repositório como nome da branch, e o git tentou clonar a pasta de destino. Carregue o ROS 2 com `source /opt/ros/humble/setup.bash` e repita o clone.

**O agente roda, mas o ESP32 fica preso em `Pinging agent at ...`.** As causas mais comuns, nesta ordem:

1. O `AGENT_IP` do firmware não é o IP atual do computador. O roteador pode ter dado outro IP ao computador desde a última vez; confira com `hostname -I`.
2. O computador e o ESP32 estão em redes diferentes (por exemplo, o computador no cabo de outra rede ou numa rede de visitantes).
3. O firewall do computador bloqueia a porta. No Ubuntu com o `ufw` ativo, libere-a com `sudo ufw allow 8888/udp`.

---

Anterior: [Arquitetura do micro-ROS](01-arquitetura.md) · [Voltar ao README](../README.md) · Próximo: [Compilar e gravar o firmware no ESP32](03-firmware-esp32.md)
