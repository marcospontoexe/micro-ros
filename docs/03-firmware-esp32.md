# Compilar e gravar o firmware no ESP32

Este passo a passo leva o código de um exemplo até a memória do ESP32 por dois caminhos: o PlatformIO, que compila e grava direto do VS Code, e o Arduino CLI, que gera os binários para gravar depois com o script [flash_tool.py](../ferramentas/flash_tool.py). Ele é escrito para quem nunca gravou um ESP32. Ao final, a placa estará rodando o firmware e mostrando mensagens no monitor serial.

## Índice

- [Qual caminho seguir](#qual-caminho-seguir)
- [Antes de começar: a placa e a porta serial](#antes-de-começar-a-placa-e-a-porta-serial)
- [Credenciais: o arquivo secrets.h](#credenciais-o-arquivo-secretsh)
- [Caminho A: PlatformIO](#caminho-a-platformio)
- [Caminho B: Arduino CLI e flash_tool](#caminho-b-arduino-cli-e-flash_tool)
- [Como verificar se deu certo](#como-verificar-se-deu-certo)
- [Erros comuns](#erros-comuns)

## Qual caminho seguir

```mermaid
flowchart TD
    A["Código do exemplo"] --> B{"Onde você vai compilar?"}
    B -- "No computador ligado ao ESP32" --> C["Caminho A: PlatformIO compila e grava"]
    B -- "Em outra máquina, como a nuvem do curso" --> D["Caminho B: arduino-cli compila"]
    D --> E["Copiar bootloader, partições e firmware"]
    E --> F["flash_tool.py grava pela USB"]
    C --> G["ESP32 rodando o firmware"]
    F --> G
```

Leia o diagrama de cima para baixo. Se o ESP32 está ligado no mesmo computador onde você compila, o PlatformIO faz tudo de uma vez. O caminho B existe porque, no curso que originou estas anotações, a compilação acontecia numa máquina na nuvem: os binários eram baixados e gravados no computador local com o `flash_tool.py`, que roda em Linux, macOS e Windows.

Nem todo exemplo pode ser compilado pelos dois caminhos:

| Exemplo | Caminho A (PlatformIO) | Caminho B (Arduino CLI) |
| --- | --- | --- |
| Ping-pong | [exemplos/microros_ping_platformio](../exemplos/microros_ping_platformio) | [exemplos/microros_ping_node](../exemplos/microros_ping_node) |
| Robô com motores e LEDs | não compila (veja a nota abaixo) | [exemplos/microros_motor_led_node](../exemplos/microros_motor_led_node) |

O robô usa `ledcAttach`, uma função de PWM que só existe a partir da versão 3.0 do core Arduino do ESP32. O `platformio.ini` deste repositório usa a plataforma `espressif32` 6.x, que traz o core 2.x, então o sketch do robô só compila pelo caminho B, cujo script instala a versão mais recente do core.

## Antes de começar: a placa e a porta serial

### A placa

Os exemplos foram feitos para uma placa no estilo NodeMCU com o módulo ESP32-WROOM-32 (vendida como "ESP32-S NodeMCU WROOM" ou "NodeMCU-32S"). O PlatformIO a identifica como `denky32` e o Arduino CLI como `esp32:esp32:nodemcu-32s`. Os dois nomes descrevem placas com o mesmo módulo. Se a sua placa for diferente, troque pelo identificador dela.

### Reconhecer a porta serial

Quando você liga a placa no computador pelo cabo USB, o computador não fala direto com o ESP32. Na placa há um chip conversor USB-serial que faz a ponte, normalmente um destes:

- CP2102, da Silicon Labs;
- CH340G, da WCH.

O nome vem impresso no chip, perto do conector USB. Cada um pode precisar de driver: no Linux eles já vêm no kernel; no Windows, baixe o driver do fabricante se a placa não aparecer.

No Linux:

1. Ligue a placa com um cabo USB que transmita dados. Alguns cabos só carregam e não funcionam aqui.
2. Veja as últimas mensagens do kernel:

   ```bash
   sudo dmesg | tail -n 20
   ```

   Deve aparecer uma linha como `cp210x converter now attached to ttyUSB0` ou `ch341-uart converter now attached to ttyUSB0`. Ela diz qual conversor a placa tem e qual porta recebeu.
3. Dê ao seu usuário permissão para usar portas seriais, adicionando-o ao grupo `dialout`. Sem isso, só o `sudo` acessa `/dev/ttyUSB0`, e o `flash_tool.py` nem enxerga a porta.

   ```bash
   sudo usermod -a -G dialout $USER
   ```

4. Saia da sessão e entre de novo (ou reinicie) para a mudança de grupo valer.
5. Confirme que a porta existe:

   ```bash
   ls /dev/ttyUSB* /dev/ttyACM*
   ```

   A saída mostra a porta, normalmente `/dev/ttyUSB0`.

No Windows, abra o Gerenciador de Dispositivos e procure em "Portas (COM e LPT)" uma linha como "Silicon Labs CP210x USB to UART Bridge (COM4)" ou "USB-SERIAL CH340 (COM4)". O número no fim é a porta.

### Os botões BOOT e EN

A maioria das placas ESP32 tem dois botões ligados direto a pinos de controle do chip:

- **EN** (de *enable*, às vezes marcado RESET) reinicia o ESP32. Se a memória tiver um firmware válido, ele começa a rodar do zero. Use-o para reiniciar o programa depois da gravação ou quando a placa travar.
- **BOOT** (às vezes IO0 ou FLASH) está ligado ao pino GPIO0, que o ESP32 lê ao ligar para decidir o modo de inicialização. Se o BOOT estiver pressionado nesse momento, o chip entra no modo de gravação, em que aceita um firmware novo pela serial.

A maioria das placas entra no modo de gravação sozinha. Se a gravação ficar parada em `Connecting........`, coloque a placa no modo de gravação na mão:

1. Segure o BOOT.
2. Aperte e solte o EN.
3. Solte o BOOT.

## Credenciais: o arquivo secrets.h

Os comandos deste guia supõem que o repositório foi clonado em `~/micro-ros`. Se ainda não clonou:

```bash
git clone https://github.com/marcospontoexe/micro-ros.git ~/micro-ros
```

O firmware precisa de três dados que mudam de uma rede para outra: o nome da rede Wi-Fi, a senha e o IP do computador que roda o agente (o IP que você anotou no [passo 6 do capítulo do agente](02-agente.md#6-descobrir-o-ip-do-computador)). Eles ficam num arquivo `secrets.h`, que está no [.gitignore](../.gitignore), para a senha nunca ir parar no GitHub. Cada exemplo traz um modelo, o `secrets.example.h`:

| Exemplo | Onde criar o secrets.h |
| --- | --- |
| Ping-pong (PlatformIO) | `exemplos/microros_ping_platformio/include/` |
| Ping-pong (Arduino CLI) | `exemplos/microros_ping_node/` |
| Robô com motores e LEDs | `exemplos/microros_motor_led_node/` |

Para criar o arquivo, copie o modelo na pasta do exemplo e edite os três valores. Com o ping-pong do Arduino CLI, por exemplo:

```bash
cd ~/micro-ros/exemplos/microros_ping_node
cp secrets.example.h secrets.h
nano secrets.h
```

O arquivo fica assim, com os seus valores:

```c
#define WIFI_SSID "nome-da-rede"     // rede de 2,4 GHz: o ESP32 não conecta em 5 GHz
#define WIFI_PASSWORD "senha-da-rede"
#define AGENT_IP "192.168.1.50"      // IP do computador que roda o micro_ros_agent
```

> Os dois exemplos rodaram num ESP32 real com o código original das anotações. A separação das credenciais no `secrets.h` veio depois, na organização do repositório, e esta versão ainda não foi recompilada na placa.

## Caminho A: PlatformIO

O PlatformIO é uma extensão do VS Code para sistemas embarcados: ela baixa o compilador da placa, as bibliotecas e grava o firmware pela USB. A biblioteca [micro_ros_platformio](https://github.com/micro-ROS/micro_ros_platformio) compila o micro-ROS a partir do código-fonte na primeira compilação do projeto.

### Pré-requisitos do PlatformIO

- **VS Code com a extensão PlatformIO IDE.** Na aba de extensões do VS Code, procure "PlatformIO IDE" e instale.
- **Ferramentas que a `micro_ros_platformio` usa para compilar o micro-ROS:** git, CMake, pip e o módulo de ambientes virtuais do Python.

  ```bash
  sudo apt install -y git cmake python3-pip python3-venv
  ```

- **Um caminho sem espaços até o projeto.** A compilação do micro-ROS falha se o caminho tiver espaços. `~/micro-ros/exemplos/microros_ping_platformio` atende a isso.
- **O `secrets.h` criado** em `include/`, como mostra a seção [Credenciais](#credenciais-o-arquivo-secretsh).

### Passo a passo

1. Abra o projeto no VS Code:

   ```bash
   code ~/micro-ros/exemplos/microros_ping_platformio
   ```

   O PlatformIO reconhece o projeto pelo arquivo `platformio.ini` e mostra os botões dele na barra inferior.

2. Abra o terminal do PlatformIO (ícone de terminal na barra inferior) e compile:

   ```bash
   pio run
   ```

   Na primeira vez, o PlatformIO baixa a plataforma do ESP32 e compila a biblioteca micro-ROS, o que leva vários minutos. A compilação termina com uma linha `[SUCCESS]`.

3. Ligue o ESP32 na USB e grave:

   ```bash
   pio run --target upload
   ```

   O PlatformIO acha a porta sozinho. Se ficar parado em `Connecting........`, use o BOOT como explicado em [Os botões BOOT e EN](#os-botões-boot-e-en).

4. Abra o monitor serial para ver as mensagens do firmware:

   ```bash
   pio device monitor -b 115200
   ```

   O `-b 115200` é necessário porque o firmware fala a 115200 bauds (`Serial.begin(115200)`) e o monitor do PlatformIO usa 9600 se ninguém disser outra coisa. Para sair, use Ctrl+C.

O que cada linha do [platformio.ini](../exemplos/microros_ping_platformio/platformio.ini) define:

| Campo | Valor | Para que serve |
| --- | --- | --- |
| `platform` | `espressif32 @ ^6.12.0` | Plataforma do ESP32 no PlatformIO, versão 6.12 ou mais nova dentro da série 6 |
| `board` | `denky32` | Placa com o módulo ESP32-WROOM-32 |
| `framework` | `arduino` | Escrever o firmware em C++ no estilo Arduino (a outra opção, `espidf`, é o framework nativo da Espressif, em C) |
| `board_microros_distro` | `humble` | Distribuição do ROS 2; precisa ser a mesma do agente |
| `board_microros_transport` | `wifi` | Transporte até o agente: UDP pelo Wi-Fi |
| `lib_deps` | repositório da `micro_ros_platformio` | Biblioteca que o PlatformIO baixa e compila |

## Caminho B: Arduino CLI e flash_tool

O [Arduino CLI](https://arduino.github.io/arduino-cli/latest/installation/) é a ferramenta de linha de comando do Arduino: instala cores de placas e bibliotecas, compila e grava sketches. Para o ESP32, ele usa o core do ESP32 (o pacote da Espressif que traz `digitalWrite`, `WiFi` e o resto da base Arduino) e a biblioteca [micro_ros_arduino](https://github.com/micro-ROS/micro_ros_arduino), que traz o micro-ROS já compilado.

### Pré-requisitos do Arduino CLI

- **Arduino CLI instalado** na máquina que compila. Siga o [guia de instalação oficial](https://arduino.github.io/arduino-cli/latest/installation/).
- **git**, para baixar a biblioteca micro-ROS.
- **Python 3 com pip** na máquina que grava, com o `esptool` (o programa da Espressif que grava o ESP32) e o `pyserial` (acesso à porta serial pelo Python):

  ```bash
  python3 -m pip install "esptool<5" pyserial
  ```

  O `flash_tool.py` foi usado com o esptool 4.8.1, versão que aparece no log de gravação mais abaixo. A versão 5 mudou a interface de linha de comando, e fixar a série 4 evita surpresas.
- **O `secrets.h` criado** na pasta do sketch, como mostra a seção [Credenciais](#credenciais-o-arquivo-secretsh).

### 1. Preparar o Arduino CLI

O script [ferramentas/arduino_prepare.sh](../ferramentas/arduino_prepare.sh) cria um arquivo de configuração do Arduino CLI em `/tmp/cli.yaml`, aponta as pastas de dados para `/opt/arduino`, adiciona o endereço do índice de placas da Espressif (as placas ESP32 não vêm no Arduino CLI por padrão) e instala o core `esp32:esp32`.

Ele foi escrito para o ambiente do curso, onde `/opt/arduino` já era gravável. No seu computador, crie a pasta e passe-a para o seu usuário antes de rodar o script:

```bash
sudo mkdir -p /opt/arduino
sudo chown $USER /opt/arduino
bash ~/micro-ros/ferramentas/arduino_prepare.sh
```

O script termina com a mensagem `✅ Arduino CLI is ready.`. Como o arquivo de configuração fica em `/tmp`, ele some quando o computador reinicia. Depois de reiniciar, rode o script de novo antes de compilar.

### 2. Baixar a biblioteca micro_ros_arduino

A `micro_ros_arduino` reúne tudo o que o cliente micro-ROS precisa (rcl, rclc, rmw, cliente Micro XRCE-DDS, tipos de mensagem) num formato que o Arduino CLI entende. Ela não substitui o core do ESP32: funções como `digitalWrite()` continuam vindo dele.

Cada branch da biblioteca corresponde a uma distribuição do ROS 2, e a branch precisa ser a mesma do agente:

```bash
mkdir -p ~/microROS_Arduino/libraries
cd ~/microROS_Arduino/libraries
git clone -b humble https://github.com/micro-ROS/micro_ros_arduino.git
```

### 3. Compilar o sketch

Um sketch é um programa Arduino: uma pasta com um arquivo `.ino` de mesmo nome. Compile o do ping-pong:

```bash
cd ~/micro-ros/exemplos/microros_ping_node
arduino-cli compile \
  --config-file /tmp/cli.yaml \
  --fqbn esp32:esp32:nodemcu-32s \
  --libraries ~/microROS_Arduino/libraries \
  --output-dir ~/micro-ros/exemplos/microros_ping_node/build \
  ~/micro-ros/exemplos/microros_ping_node
```

O que cada opção faz:

- `--config-file` usa a configuração criada pelo `arduino_prepare.sh`.
- `--fqbn` (*fully qualified board name*) diz para qual placa compilar.
- `--libraries` inclui a pasta onde está a `micro_ros_arduino`.
- `--output-dir` define onde ficam os binários gerados.

Para o robô com motores e LEDs, repita o comando trocando `microros_ping_node` por `microros_motor_led_node` nos três caminhos.

### 4. Separar os binários

A compilação gera vários arquivos na pasta `build`:

![Pasta build do sketch microros_ping_node com os arquivos .ino.bin, .ino.bootloader.bin, .ino.elf, .ino.map, .ino.merged.bin e .ino.partitions.bin](../imagens/U2_workspace_structure_microrospingnode.png)

Três deles vão para o ESP32, e o `flash_tool.py` espera encontrá-los com nomes fixos:

| Arquivo gerado | Nome esperado | O que é |
| --- | --- | --- |
| `microros_ping_node.ino.bootloader.bin` | `bootloader.bin` | Programa que roda primeiro quando o ESP32 liga: inicializa o hardware, confere a memória flash e carrega a aplicação |
| `microros_ping_node.ino.partitions.bin` | `partitions.bin` | Tabela que divide a memória flash entre aplicação, atualizações OTA e armazenamento |
| `microros_ping_node.ino.bin` | `firmware.bin` | A aplicação: seu código, o micro-ROS e as demais bibliotecas |

Copie os três para uma pasta com o nome do projeto, já com os nomes novos:

```bash
mkdir -p ~/firmware/microros_ping_node
cd ~/micro-ros/exemplos/microros_ping_node/build
cp microros_ping_node.ino.bootloader.bin ~/firmware/microros_ping_node/bootloader.bin
cp microros_ping_node.ino.partitions.bin ~/firmware/microros_ping_node/partitions.bin
cp microros_ping_node.ino.bin ~/firmware/microros_ping_node/firmware.bin
```

Se você compilou em outra máquina, baixe os três arquivos para o computador ligado ao ESP32 e coloque-os, com esses nomes, numa pasta `firmware/microros_ping_node`.

### 5. Gravar com o flash_tool

O [flash_tool.py](../ferramentas/flash_tool.py) procura a pasta do projeto dentro da pasta onde você está quando o executa. Por isso, rode-o de dentro de `~/firmware`, passando o nome da pasta do projeto:

```bash
cd ~/firmware
python3 ~/micro-ros/ferramentas/flash_tool.py microros_ping_node
```

No Windows, o equivalente no PowerShell é (troque o caminho pelo lugar onde está o seu clone do repositório):

```powershell
cd $HOME\firmware
python C:\caminho\para\micro-ros\ferramentas\flash_tool.py microros_ping_node
```

Se você não passar o nome da pasta, o script pergunta por ele. Em seguida:

1. Ele procura as portas seriais. Se houver só uma, usa essa. Se houver várias, mostra a lista e pede o número:

   ```text
   Available serial ports:
     1: COM3
     2: COM5
   Select port number:
   ```

2. Ele apaga toda a memória flash e grava os três arquivos nos endereços que o ESP32 espera. Se ficar parado em `Connecting........`, use o BOOT como explicado em [Os botões BOOT e EN](#os-botões-boot-e-en).

   | Endereço | Arquivo |
   | --- | --- |
   | `0x1000` | `bootloader.bin` |
   | `0x8000` | `partitions.bin` |
   | `0x10000` | `firmware.bin` |

   Fonte: função `flash()` do `flash_tool.py`. São os endereços padrão do ESP32; um arquivo ausente ou no endereço errado pode impedir a placa de iniciar.

3. Uma gravação que deu certo termina assim. É o log registrado nas anotações originais, de uma gravação no Windows pela COM4; aqui ficaram de fora as linhas repetidas, algumas mensagens intermediárias do esptool e o endereço MAC da placa.

   ```text
   Auto-detected port: COM4
   Erasing flash…
   esptool.py v4.8.1
   Serial port COM4
   Connecting..............
   Chip is ESP32-D0WD-V3 (revision v3.1)
   Features: WiFi, BT, Dual Core, 240MHz, VRef calibration in efuse, Coding Scheme None
   Chip erase completed successfully in 1.6s
   Writing binaries:
     0x1000    bootloader.bin
     0x8000    partitions.bin
     0x10000   firmware.bin
   Wrote 23488 bytes (15080 compressed) at 0x00001000 in 1.5 seconds (effective 122.7 kbit/s)...
   Hash of data verified.
   Wrote 3072 bytes (146 compressed) at 0x00008000 in 0.1 seconds (effective 469.7 kbit/s)...
   Hash of data verified.
   Wrote 959040 bytes (619448 compressed) at 0x00010000 in 56.9 seconds (effective 134.9 kbit/s)...
   Hash of data verified.
   Hard resetting via RTS pin...
   Flash complete!
   ```

   Cada `Hash of data verified.` confirma que o arquivo gravado é igual ao original. Nesse log, o firmware do ping-pong tem 959.040 bytes (cerca de 937 KiB, ou 959.040 ÷ 1.024).

4. Por fim, o script pergunta se você quer abrir o monitor serial:

   ```text
   Launch serial monitor? [Y/n] (optionally: 'Y <baud_rate>'):
   ```

   Responda `Y` para ver as mensagens do ESP32 a 115200 bauds. Para sair, use Ctrl+C.

## Como verificar se deu certo

Logo depois da gravação, o ESP32 reinicia sozinho e:

- o LED da placa (no GPIO 2, nas placas NodeMCU) acende por 200 ms, sinal de que o programa começou;
- o monitor serial mostra a linha `[WIFI] Connecting to SSID:` com o nome da sua rede e, se a rede estiver certa, a linha `[WIFI] Connected. IP Address:` com o IP que o ESP32 recebeu.

Se nada aparecer no monitor, aperte EN para reiniciar a placa com o monitor já aberto. A conversa completa com o agente e com o computador é verificada no capítulo [Exemplo ping-pong](04-exemplo-ping-pong.md#como-verificar-se-deu-certo).

## Erros comuns

**`secrets.h: No such file or directory` na compilação.** Falta criar o arquivo de credenciais a partir do `secrets.example.h`. Veja [Credenciais](#credenciais-o-arquivo-secretsh).

**A gravação para em `Connecting........` e termina com `Failed to connect to ESP32`.** A placa não entrou no modo de gravação. Repita com a sequência do BOOT e do EN.

**O `flash_tool.py` diz `No serial ports found!`.** Em ordem de probabilidade:

1. O cabo só carrega e não transmite dados. Teste outro cabo.
2. No Linux, falta a permissão do grupo `dialout`. O script testa cada porta abrindo-a, e sem permissão a abertura falha e a porta é ignorada. Faça o passo 3 de [Reconhecer a porta serial](#reconhecer-a-porta-serial) e entre de novo na sessão.
3. No Windows, falta o driver do conversor (CP210x ou CH340).
4. No Windows, a placa recebeu a porta COM10 ou uma acima. O script testa as portas com `open('COMn')`, que o Windows só aceita até a COM9. No Gerenciador de Dispositivos, nas propriedades da porta, troque-a para um número de 1 a 9.

**O robô não compila no PlatformIO: `'ledcAttach' was not declared in this scope`.** O PlatformIO usa o core 2.x do ESP32, que não tem essa função. Compile o robô pelo caminho B.

**O ESP32 conecta no Wi-Fi, mas o agente nunca responde.** Confira se a branch da `micro_ros_arduino` (ou o `board_microros_distro` do PlatformIO) é a mesma distribuição do agente, e siga os [erros comuns do agente](02-agente.md#erros-comuns).

**O PlatformIO falha de formas estranhas depois de uma atualização.** Uma instalação do PlatformIO com restos de versões antigas pode quebrar a compilação da `micro_ros_platformio`. As anotações originais resolvem isso reinstalando do zero: feche o VS Code e rode os comandos abaixo, sendo o segundo dentro da pasta do projeto. Atenção: o primeiro apaga todas as plataformas e ferramentas que o PlatformIO já baixou, de todos os seus projetos.

```bash
rm -rf ~/.platformio
rm -rf .pio
python3 -m pip install --upgrade platformio
pio platform install espressif32
```

---

Anterior: [Instalar e rodar o agente micro-ROS](02-agente.md) · [Voltar ao README](../README.md) · Próximo: [Exemplo ping-pong](04-exemplo-ping-pong.md)
