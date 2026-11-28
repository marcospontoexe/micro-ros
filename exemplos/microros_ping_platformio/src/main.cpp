#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <WiFi.h>
#include <IPAddress.h>
#include <std_msgs/msg/string.h>

// WIFI_SSID, WIFI_PASSWORD e AGENT_IP ficam em include/secrets.h, fora do git.
// Crie o arquivo copiando include/secrets.example.h.
#include "secrets.h"

// 'const char*' porque são textos fixos; evita avisos do compilador.
const char *ssid = WIFI_SSID;
const char *password = WIFI_PASSWORD;
const char *agent_ip_str = AGENT_IP; // IP do agente como texto
uint32_t agent_port = 8888;          // porta UDP do agente micro-ROS

// Na biblioteca micro_ros_platformio, o IP do agente é passado como IPAddress
IPAddress agent_ip;

rcl_node_t node;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_publisher_t ping_pub;
rcl_subscription_t pong_sub;
rclc_executor_t executor;

std_msgs__msg__String ping_msg;
std_msgs__msg__String pong_msg;

char ping_data[64];
char data_buf[128];
int ping_count = 0;

#if defined(LED_BUILTIN)
#define LED_PIN LED_BUILTIN
#else
#define LED_PIN 2
#endif

// --- Funções auxiliares -----------------------------------------

bool connectWiFi(unsigned long timeout_ms = 15000) {
  Serial.print("[WIFI] Connecting to SSID: ");
  Serial.println(ssid);
  WiFi.begin(ssid, password);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - start > timeout_ms) {
      Serial.println("\n[WIFI] Connect timeout");
      return false;
    }
    Serial.print("...");
    delay(500);
  }
  Serial.println();
  Serial.print("[WIFI] Connected. IP Address: ");
  Serial.println(WiFi.localIP());
  return true;
}

void pingAgent(unsigned long ping_interval_ms = 1000) {
  Serial.print("[MICROROS] Pinging agent at ");
  Serial.print(agent_ip_str); // Imprime a string para visualização
  Serial.print(":");
  Serial.print(agent_port);
  Serial.print(" ");
  // tenta de novo a cada ping_interval_ms até o agente responder
  while (rmw_uros_ping_agent(ping_interval_ms, 1) != RMW_RET_OK) {
    Serial.print("...");
    delay(200);
  }
  Serial.println("\n[MICROROS] Agent found!");
}

// --- Callbacks --------------------------------------------------

void pong_callback(const void *msgin) {
  Serial.println("[ESP32] pong_callback triggered");
  const std_msgs__msg__String *pong = (const std_msgs__msg__String *)msgin;
  Serial.printf("[ESP32] Got PONG: '%s'\n", pong->data.data);

  // Envia o próximo ping
  ping_count++;
  snprintf(ping_data, sizeof(ping_data), "ping #%d", ping_count);
  ping_msg.data.data = ping_data;
  ping_msg.data.size = strlen(ping_data);
  ping_msg.data.capacity = sizeof(ping_data);

  Serial.printf("[ESP32] Sending PING: '%s'\n", ping_data);
  rcl_publish(&ping_pub, &ping_msg, NULL);
  delay(1000);
}

// --- setup() e loop() -------------------------------------------

void setup() {
  Serial.begin(115200);
  delay(500);

  // Pisca o LED da placa para mostrar que o programa começou
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  delay(200);
  digitalWrite(LED_PIN, LOW);

  // Conecta ao Wi-Fi; sem rede, o programa para aqui
  if (!connectWiFi()) {
    Serial.println("[SETUP] WiFi failed, halting.");
    while (true) {
      delay(1000);
    }
  }

  // Converte o IP em texto para IPAddress
  agent_ip.fromString(agent_ip_str);

  // Configura o transporte UDP do micro-ROS e espera o agente responder
  set_microros_wifi_transports((char*)ssid, (char*)password, agent_ip, agent_port);
  pingAgent();
  Serial.println(" Agent is up!");

  // Inicializa o micro-ROS e cria o nó esp32_ping_node
  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "esp32_ping_node", "", &support);
  Serial.println("Node initialized");

  // Publicador de /ping e assinante de /pong
  rclc_publisher_init_default(
      &ping_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
      "/ping");
  Serial.println("Success publisher");

  std_msgs__msg__String__init(&pong_msg);
  // Mensagem de entrada (pong): o micro-ROS não aloca memória para ela,
  // então ela recebe um buffer próprio antes de entrar no executor
  pong_msg.data.data = data_buf;
  pong_msg.data.capacity = sizeof(data_buf);
  pong_msg.data.size = 0;

  rclc_subscription_init_default(
      &pong_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
      "/pong");
  Serial.println("Success subscriber");

  // Mensagem de saída (ping): também usa um buffer próprio
  std_msgs__msg__String__init(&ping_msg);
  ping_msg.data.data = ping_data;
  ping_msg.data.capacity = sizeof(ping_data);
  ping_msg.data.size = 0;

  // Executor com 1 handle: só a assinatura de /pong
  rclc_executor_init(&executor, &support.context, 1, &allocator);
  rclc_executor_add_subscription(&executor, &pong_sub, &pong_msg,
                                 &pong_callback, ON_NEW_DATA);
  Serial.println("Success excecutor");

  // Envia o primeiro ping; os seguintes saem do pong_callback
  ping_count = 1;
  snprintf(ping_data, sizeof(ping_data), "ping #%d", ping_count);
  ping_msg.data.data = ping_data; // a mensagem precisa apontar para o buffer
  ping_msg.data.size = strlen(ping_data);
  ping_msg.data.capacity = sizeof(ping_data);
  Serial.printf("[ESP32] Sending initial PING: '%s'\n", ping_data);
  rcl_publish(&ping_pub, &ping_msg, NULL);

  Serial.println("First ping sent");
}

void loop() {
  // Só para depuração: repete a mensagem até chegar o primeiro pong
  if (ping_count == 1) {
    Serial.println("We exited the setup");
  }
  // Processa o que chegou, esperando no máximo 100 ms, e chama os callbacks
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
}
