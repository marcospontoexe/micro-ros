# Timers e executores: robô com motores e LEDs

Este capítulo usa um robô de duas rodas com dois LEDs para mostrar como o micro-ROS junta, num mesmo executor, assinaturas de tópicos e um timer. O ESP32 recebe comandos de velocidade em `/cmd_vel`, comandos de LED em `/led_control` e, a cada 200 ms, faz piscar os LEDs que estiverem no modo pisca. Ao final, você vai entender como o executor despacha cada evento e vai conseguir montar, gravar e testar o robô.

## Índice

- [O que o firmware faz](#o-que-o-firmware-faz)
- [Ligações](#ligações)
- [Timers](#timers)
- [O executor](#o-executor)
- [Como o /cmd_vel vira movimento](#como-o-cmd_vel-vira-movimento)
- [Compilar e gravar](#compilar-e-gravar)
- [Como testar](#como-testar)
- [Erros comuns](#erros-comuns)
- [Limitações do exemplo](#limitações-do-exemplo)

## O que o firmware faz

O código está em [microros_motor_led_node.ino](../exemplos/microros_motor_led_node/microros_motor_led_node.ino) e cria o nó `esp32_motor_control_node` com três fontes de eventos:

| Fonte | Tipo | O que faz |
| --- | --- | --- |
| Assinatura de `/cmd_vel` | `geometry_msgs/Twist` | Move o robô para frente, para trás, gira ou para |
| Assinatura de `/led_control` | `std_msgs/String` | Recebe comandos como `red:on`, `green:blink` ou `red:off` |
| Timer de 200 ms | — | Inverte o estado dos LEDs que estão no modo `blink` |

```mermaid
flowchart LR
    cmd["/cmd_vel"] --> ex
    led["/led_control"] --> ex
    tim["Timer de 200 ms"] --> ex
    subgraph ex["Executor (3 handles)"]
        c1["cmd_vel_callback"]
        c2["led_control_callback"]
        c3["led_timer_callback"]
    end
    c1 --> mot["Motores"]
    c2 --> modo["Modo de cada LED"]
    c3 --> pisca["LEDs piscando"]
```

Leia o diagrama da esquerda para a direita. Os dois tópicos e o timer entregam eventos ao executor, e ele chama o callback de cada um. O `led_control_callback` só guarda o modo de cada LED (ligado, desligado ou piscando). Quem faz o LED piscar é o callback do timer.

## Ligações

Os pinos vêm das constantes no início do código:

| Constante | GPIO do ESP32 | Ligar em |
| --- | --- | --- |
| `MOTOR1_ENA` | 4 | ENA do driver: PWM do motor 1 (comentado no código como direito) |
| `MOTOR1_IN1` | 16 | IN1 do driver: sentido do motor 1 |
| `MOTOR1_IN2` | 17 | IN2 do driver: sentido do motor 1 |
| `MOTOR2_ENB` | 19 | ENB do driver: PWM do motor 2 (comentado como esquerdo) |
| `MOTOR2_IN3` | 5 | IN3 do driver: sentido do motor 2 |
| `MOTOR2_IN4` | 18 | IN4 do driver: sentido do motor 2 |
| `RED_LED_PIN` | 32 | LED vermelho |
| `GREEN_LED_PIN` | 33 | LED verde |
| `LED_PIN` | 2 (`LED_BUILTIN`) | LED da própria placa |

Fonte: constantes declaradas no início de `microros_motor_led_node.ino`.

Os nomes ENA, ENB e IN1 a IN4 seguem o padrão dos drivers de ponte H dupla, o circuito que deixa um sinal fraco do ESP32 controlar o sentido e a potência de dois motores. Os motores são alimentados pelo driver, com fonte própria, e o GND do driver precisa estar ligado ao GND do ESP32 para os sinais terem a mesma referência. Cada LED vai com um resistor em série.

O PWM dos motores usa 30 kHz e 8 bits de resolução, ou seja, valores de 0 a 255 (`PWM_FREQ` e `PWM_RESOLUTION` no código).

> **Atenção:** logo depois de encontrar o agente, o firmware roda `testMotors()`, que move o robô para frente, para trás, à esquerda e à direita, cada movimento por 2 s com 0,5 s de pausa. São cerca de 10 s de movimento (4 × (2 s + 0,5 s)). Deixe as rodas suspensas ou o robô num lugar livre ao ligá-lo.

## Timers

Um timer agenda uma função para rodar a cada N milissegundos, sem travar o resto do programa. Enquanto ele espera, o executor continua livre para atender `/cmd_vel` e `/led_control`.

O timer é criado no `setup()` com período de 200 ms e recebe o callback que vai rodar a cada disparo:

```cpp
rclc_timer_init_default(&led_timer, &support, RCL_MS_TO_NS(200),
                        led_timer_callback);
```

O callback:

```cpp
void led_timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
  (void)last_call_time;
  if (timer == NULL)
    return;

  if (red_led_mode == BLINK) {
    red_led_state = !red_led_state;
    digitalWrite(RED_LED_PIN, red_led_state ? HIGH : LOW);
  }

  if (green_led_mode == BLINK) {
    green_led_state = !green_led_state;
    digitalWrite(GREEN_LED_PIN, green_led_state ? HIGH : LOW);
  }
}
```

- Você nunca chama essa função: o executor a chama a cada disparo do timer.
- `(void)last_call_time;` diz ao compilador que o parâmetro não é usado, o que evita um aviso. Ele serviria para medir o tempo desde a chamada anterior.
- `if (timer == NULL) return;` é só uma verificação de segurança.
- Cada LED em modo `BLINK` inverte de estado a cada disparo. Fica 200 ms aceso e 200 ms apagado, um ciclo de 400 ms, o que dá 2,5 piscadas por segundo (1000 ms ÷ 400 ms).

## O executor

O executor é o despachante de eventos do micro-ROS: ele espera mensagens, disparos de timer ou chamadas de serviço e, quando algo acontece, chama a função certa. Antes de usá-lo, você diz quantos itens ele vai gerenciar:

```cpp
rclc_executor_init(&executor, &support.context, num_handles, &allocator);
```

| Parâmetro | Significado |
| --- | --- |
| `&executor` | O executor declarado no início do código |
| `&support.context` | O contexto de execução do micro-ROS, criado por `rclc_support_init` |
| `num_handles` | Quantos itens o executor vai monitorar: 2 assinaturas + 1 timer = 3 |
| `&allocator` | A estratégia de alocação de memória (a padrão serve na maioria dos casos) |

O código conta os itens à medida que os cria (`num_handles += 1` depois de cada um). Esse número reserva espaço: se você acrescentar um quarto item sem aumentá-lo, a chamada que adiciona o item falha e o callback dele nunca roda.

Depois, cada item é registrado com o callback correspondente:

```cpp
rclc_executor_add_subscription(&executor, &cmd_vel_sub, &cmd_vel_msg,
                               cmd_vel_callback, ON_NEW_DATA);
rclc_executor_add_subscription(&executor, &led_sub, &led_msg,
                               led_control_callback, ON_NEW_DATA);
rclc_executor_add_timer(&executor, &led_timer);
```

Em palavras: "quando chegar uma mensagem em `/cmd_vel`, coloque-a em `cmd_vel_msg` e chame `cmd_vel_callback()`"; o mesmo para `/led_control`; e "chame o callback do `led_timer` a cada disparo". A mensagem de `/led_control` é uma string, então, como no [ping-pong](04-exemplo-ping-pong.md#mensagens-com-memória-própria), ela recebe um buffer próprio (`control_buf`, de 64 caracteres) antes de ser registrada.

O `loop()` mantém o executor girando:

```cpp
void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
  delay(10);
}
```

`rclc_executor_spin_some` processa as mensagens que chegaram e os timers que venceram, esperando no máximo 100 ms por algo novo. Se nada chegar nesse tempo, a função retorna e o laço continua.

## Como o /cmd_vel vira movimento

O `cmd_vel_callback` usa só dois campos da mensagem `Twist`: `linear.x` (velocidade para frente, positiva, ou para trás, negativa) e `angular.z` (giro, positivo para a esquerda, como manda a convenção do ROS). As regras, na ordem em que o código as aplica:

1. Valores com módulo abaixo de 0,05 viram 0. É uma zona morta que ignora ruído e comandos residuais.
2. O PWM é calculado como `constrain(|valor| × 255, 150, 215)` e convertido para inteiro: o valor sobe para 150 se ficar abaixo e desce para 215 se passar. Abaixo de 150 os motores não giram (`MIN_SPEED`), e 215 é a velocidade máxima usada (`MAX_SPEED`).
3. O `linear.x` tem prioridade. Se ele não for zero, o robô anda para frente ou para trás e o `angular.z` é ignorado. Só com `linear.x` igual a zero o robô gira.
4. Com os dois iguais a zero, os motores param.

A tabela aplica essas regras a alguns comandos:

| `linear.x` | `angular.z` | Ação | PWM |
| --- | --- | --- | --- |
| 0,03 | 0 | Para (0,03 está na zona morta) | 0 |
| 0,3 | qualquer | Frente | 150 (0,3 × 255 = 76,5, sobe para o mínimo) |
| 0,7 | qualquer | Frente | 178 (0,7 × 255 = 178,5, sem a parte decimal) |
| 1,0 | qualquer | Frente | 215 (1,0 × 255 = 255, desce para o máximo) |
| −0,5 | qualquer | Ré | 150 (0,5 × 255 = 127,5, sobe para o mínimo) |
| 0 | 0,5 | Gira à esquerda (`turnLeft`) | 150 (127,5, sobe para o mínimo) |
| 0 | −1,0 | Gira à direita (`turnRight`) | 215 (255, desce para o máximo) |

Fonte: `cmd_vel_callback` e `setMotor` em `microros_motor_led_node.ino`. PWM = `constrain(|valor| × 255, 150, 215)`, convertido para inteiro (a parte decimal é descartada).

## Compilar e gravar

Este exemplo só compila pelo caminho do Arduino CLI. Ele usa `ledcAttach`, que só existe a partir do core 3.0 do ESP32, e o PlatformIO configurado neste repositório traz o core 2.x. O passo a passo está em [Caminho B: Arduino CLI e flash_tool](03-firmware-esp32.md#caminho-b-arduino-cli-e-flash_tool); troque `microros_ping_node` por `microros_motor_led_node` nos comandos e crie o `secrets.h` na pasta `exemplos/microros_motor_led_node/`.

## Como testar

Com o agente rodando (veja [Instalar e rodar o agente](02-agente.md#5-rodar-o-agente)), ligue o ESP32 com o monitor serial aberto. A inicialização mostra a sequência abaixo, montada a partir das mensagens `Serial.print` do código (os IPs dependem da sua rede):

```text
[WIFI] Connecting to SSID: nome-da-rede
.....
[WIFI] Connected. IP: 192.168.1.61
[MICROROS] Pinging agent at 192.168.1.50:8888
[MICROROS] Agent found!
micro-ROS agent ready
Motors initialized
[TEST] Starting motor test...
→ Forward
→ Backward
→ Turn Left
→ Turn Right
[TEST] Motor test complete.
LEDs initialized
[SETUP] Initialization complete. Robot ready. Entering loop.
```

Depois disso, mande comandos de outro terminal, com o ROS 2 carregado (`source /opt/ros/humble/setup.bash`):

```bash
# LED vermelho piscando, LED verde aceso
ros2 topic pub --once /led_control std_msgs/msg/String "{data: 'red:blink'}"
ros2 topic pub --once /led_control std_msgs/msg/String "{data: 'green:on'}"

# Andar para frente com linear.x = 0.5 (PWM 150) e depois parar
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

Para cada comando, o monitor serial mostra o que o ESP32 recebeu. O primeiro comando de movimento, por exemplo, gera:

```text
[ROS] cmd_vel_callback triggered
Received: linear=0.500 angular=0.000
Moving forward
```

Para dirigir pelo teclado, instale e rode o `teleop_twist_keyboard`, que publica em `/cmd_vel`:

```bash
sudo apt install ros-humble-teleop-twist-keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Com as velocidades iniciais dele (0,5 para frente e 1,0 de giro), a tecla `i` anda para frente com PWM 150 e a tecla `j` gira com PWM 215, pelas regras da [seção anterior](#como-o-cmd_vel-vira-movimento).

## Erros comuns

**O robô se mexe sozinho logo que liga.** É o teste dos motores, que roda por cerca de 10 s depois de o ESP32 encontrar o agente. Veja o aviso em [Ligações](#ligações).

**Comandos pequenos não deixam o robô mais lento.** Qualquer velocidade fora da zona morta vira pelo menos PWM 150, então de 0,05 a 0,58 o robô anda sempre na mesma velocidade (0,58 × 255 ≈ 148, ainda abaixo de 150).

**O robô gira para o lado contrário.** Pelo código, `turnLeft` manda o motor 1 (comentado como direito) para trás e o motor 2 (comentado como esquerdo) para frente. Num robô de duas rodas, isso gira para a direita se o motor 1 estiver mesmo do lado direito. Se o seu robô girar ao contrário do comando, inverta os fios de um dos motores ou troque o lado em que cada motor está ligado no driver.

**Os comandos de LED são ignorados.** O texto precisa ser exatamente `red` ou `green`, dois-pontos e `on`, `off` ou `blink`, tudo em minúsculas. Qualquer outro formato é descartado sem mensagem de erro. Se você acrescentou itens ao executor, confira também se o `num_handles` acompanha a quantidade.

**`'ledcAttach' was not declared in this scope` na compilação.** O core do ESP32 é anterior ao 3.0. Compile pelo Arduino CLI, como em [Compilar e gravar](#compilar-e-gravar).

## Limitações do exemplo

- **Não há curvas.** O `linear.x` e o `angular.z` nunca são combinados: ou o robô anda reto, ou gira no lugar.
- **A faixa de velocidade é estreita.** O PWM vai só de 150 a 215, e qualquer `linear.x` de 0,05 a 0,58 vira a mesma velocidade. O código também não converte m/s em PWM: o valor do `/cmd_vel` é só multiplicado por 255.
- **O robô não para sozinho se a comunicação cair.** Os motores mantêm o último comando até chegar outro. Se o computador travar ou o Wi-Fi cair com o robô andando, ele continua andando. Um robô de verdade precisaria de um tempo limite que parasse os motores quando os comandos deixassem de chegar. O projeto [comunication_serial](https://github.com/marcospontoexe/comunication_serial) resolve isso com mensagens de heartbeat entre o computador e o ESP32.
- **Os códigos de retorno não são conferidos.** Se a criação de uma assinatura ou do timer falhar, o firmware segue em frente sem avisar.

---

Anterior: [Exemplo ping-pong](04-exemplo-ping-pong.md) · [Voltar ao README](../README.md)
