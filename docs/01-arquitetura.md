# Arquitetura do micro-ROS

Este capítulo explica por que um microcontrolador não roda o ROS 2 completo e como o micro-ROS resolve isso, dividindo o trabalho entre um cliente no microcontrolador e um agente no computador. Ele é escrito para quem já conhece o básico do ROS 2 (nós, tópicos, mensagens) e nunca usou micro-ROS. Ao final, você vai saber o papel de cada camada da arquitetura e o caminho que uma mensagem percorre do ESP32 até um nó ROS 2 comum.

## Índice

- [O problema: ROS 2 não cabe num microcontrolador](#o-problema-ros-2-não-cabe-num-microcontrolador)
- [Cliente e agente](#cliente-e-agente)
- [As camadas do cliente](#as-camadas-do-cliente)
- [O agente](#o-agente)
- [O fluxo de trabalho com micro-ROS](#o-fluxo-de-trabalho-com-micro-ros)

## O problema: ROS 2 não cabe num microcontrolador

Um robô costuma ter duas camadas de computação:

- A de alto nível roda num PC ou num computador de placa única (Raspberry Pi, Jetson) e cuida de percepção, planejamento e decisão.
- A de baixo nível roda em microcontroladores (ESP32, STM32) e lida direto com o hardware: controle de motores, leitura de sensores, PWM (sinal digital que controla a potência de um motor ou o brilho de um LED), conversão analógico-digital e malhas de controle em tempo real.

Ligar essas duas camadas sempre deu trabalho. O caminho comum era inventar um protocolo serial próprio e escrever um nó ROS que traduzisse esse protocolo. Funciona, mas cada projeto tem o seu formato, e manter os dois lados sincronizados é fonte constante de erro.

Rodar o ROS 2 inteiro no microcontrolador não resolve, porque o ROS 2 espera coisas que a maioria dos microcontroladores não oferece (o ESP32 tem Wi-Fi com pilha IP, mas esbarra nos outros itens):

- um sistema operacional com várias threads;
- alocação dinâmica de memória à vontade;
- rede IP (Ethernet ou Wi-Fi com pilha completa);
- sistema de arquivos.

Para ter uma ideia da escala, o ESP32 usado nos exemplos tem 520 KB de RAM interna (segundo o datasheet da Espressif) e dois núcleos a 240 MHz (informação que o próprio `esptool` imprime ao gravar a placa). Um notebook com 16 GB de RAM tem cerca de 32 mil vezes mais memória (16 × 1024 × 1024 KB ÷ 520 KB ≈ 32.264).

O micro-ROS adapta a arquitetura do ROS 2 para caber nesse espaço. Ele reaproveita o máximo possível das camadas do ROS 2 e troca o que não cabe por versões enxutas.

## Cliente e agente

A ideia central é dividir o trabalho em duas partes:

- O **cliente** roda no microcontrolador. É o seu firmware, com nós, publicadores e assinantes escritos numa API em C parecida com a do ROS 2.
- O **agente** roda num computador com ROS 2 instalado. Ele conversa com o cliente e repassa tudo para o resto do sistema ROS 2.

Entre o cliente e o agente não circula DDS (Data Distribution Service), o protocolo que os nós ROS 2 usam entre si. O cliente fala **DDS-XRCE** (DDS for eXtremely Resource Constrained Environments), uma versão do DDS feita para dispositivos com pouca memória. O agente traduz DDS-XRCE para DDS e vice-versa.

```mermaid
flowchart LR
    subgraph esp["ESP32 (cliente)"]
        app["Código da aplicação"] --> rclc["rclc / rcl"]
        rclc --> xrce["Cliente Micro XRCE-DDS"]
    end
    subgraph pc["Computador (Ubuntu + ROS 2)"]
        agente["micro_ros_agent"] --> dds["DDS"]
        dds --> nos["Outros nós ROS 2"]
    end
    xrce -- "DDS-XRCE por UDP, serial ou USB" --> agente
```

Leia o diagrama da esquerda para a direita. O código da aplicação chama a API `rclc`/`rcl`, que entrega a mensagem ao cliente Micro XRCE-DDS. O cliente envia a mensagem ao agente pelo transporte escolhido (nos exemplos deste repositório, UDP pelo Wi-Fi), e o agente publica a mensagem no DDS, onde qualquer nó ROS 2 a recebe.

Do ponto de vista dos outros nós, o ESP32 é um nó ROS 2 como qualquer outro: ele aparece no `ros2 node list` e seus tópicos aparecem no `ros2 topic list`.

## As camadas do cliente

O diagrama abaixo é a arquitetura oficial do projeto micro-ROS. A coluna cinza da esquerda é o computador com o agente. As camadas do meio, empilhadas sobre a caixa "Microcontroller", são o cliente. A barra "Benchmarking", à direita, representa as ferramentas de medição de desempenho do projeto e não aparece nos exemplos.

![Arquitetura do micro-ROS: à esquerda, o agente ROS 2 num sistema operacional comum; à direita, o cliente no microcontrolador, com as camadas RTOS, middleware (Micro XRCE-DDS) e biblioteca cliente (rcl + rclc)](../imagens/U1_U2_micro-ROS_architecture.png)

De baixo para cima:

1. **RTOS.** Um sistema operacional de tempo real (FreeRTOS, Zephyr ou NuttX) fornece tarefas, temporizadores e drivers. No ESP32 com o framework Arduino, esse papel é do FreeRTOS que já vem embutido no core do ESP32. A caixa "micro-ROS arduino" do diagrama representa o micro-ROS empacotado para esse ambiente. As duas bibliotecas usadas nos exemplos, `micro_ros_arduino` e `micro_ros_platformio`, são desse tipo.
2. **Middleware.** O cliente Micro XRCE-DDS mantém a sessão com o agente e serializa as mensagens. Acima dele, o adaptador e a interface `rmw` (ROS Middleware Interface) fazem o resto do código enxergar esse cliente como se fosse um middleware ROS 2 comum.
3. **Biblioteca cliente.** A `rcl` é a mesma biblioteca em C que existe no ROS 2. A `rclc` acrescenta funções de conveniência para criar nós, publicadores, assinantes, timers e o executor. É com ela que o firmware dos exemplos é escrito.

Como a API segue a do ROS 2, o código do microcontrolador tem a mesma estrutura de um nó ROS 2 em C: inicializar o suporte, criar o nó, criar publicadores e assinantes, registrar callbacks num executor e girar o executor num laço.

## O agente

O agente é o programa `micro_ros_agent`, que roda num computador com ROS 2 completo. Ele fica escutando conexões de microcontroladores por um transporte:

- serial (UART, a porta serial do microcontrolador) ou USB;
- UDP sobre IPv4, usado com Wi-Fi ou Ethernet.

Quando um cliente se conecta, o agente cria, em nome dele, as entidades DDS correspondentes (participante, publicadores, assinantes). A partir daí, ele atua como procurador do microcontrolador no grafo ROS 2.

Essa divisão deixa cada lado com o que faz melhor. O computador cuida do comportamento de alto nível, e o microcontrolador cuida das reações rápidas e do contato direto com o hardware.

## O fluxo de trabalho com micro-ROS

Na prática, desenvolver com micro-ROS segue estes passos, e os próximos capítulos percorrem cada um deles:

1. Escrever o código da aplicação com a API `rclc`.
2. Configurar o transporte (aqui, Wi-Fi com UDP), o endereço do agente e a distribuição do ROS 2.
3. Compilar o firmware e gravá-lo no microcontrolador.
4. Rodar o agente no computador.
5. Interagir com o microcontrolador usando as ferramentas e os nós ROS 2 de sempre (`ros2 topic`, `ros2 node`, nós próprios).

---

[Voltar ao README](../README.md) · Próximo: [Instalar e rodar o agente micro-ROS](02-agente.md)
