// Modelo das credenciais usadas pelo firmware.
// 1. Copie este arquivo para secrets.h, nesta mesma pasta (include/).
// 2. Troque os três valores pelos da sua rede e do computador que roda o agente.
// O secrets.h está no .gitignore, então a senha do Wi-Fi não vai para o GitHub.
#pragma once

#define WIFI_SSID "nome-da-rede"     // rede de 2,4 GHz: o ESP32 não conecta em 5 GHz
#define WIFI_PASSWORD "senha-da-rede"
#define AGENT_IP "192.168.1.50"      // IP do computador que roda o micro_ros_agent
