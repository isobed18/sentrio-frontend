// ────────────────────────────────────────────────────────────────────────────
// SENTRIO V2 — WiFi & micro-ROS Agent Konfigurasyonu
// ────────────────────────────────────────────────────────────────────────────
// Robot acildiginda ESP32 bu SSID/PASS ile baglanir, sonra AGENT_IP:AGENT_PORT
// adresine UDP uzerinden micro-ROS oturumu acar.
//
// AGENT_IP = WSL Linux IP'si (`hostname -I`).  Modemi degistirirsen veya WSL
// IP'si degisirse buradan guncelle ve firmware'i yeniden upload et.
// ────────────────────────────────────────────────────────────────────────────
#ifndef WIFI_CONFIG_H
#define WIFI_CONFIG_H

#define WIFI_SSID  "İshak iPhone'u"
#define WIFI_PASS  "ishak123"
#define AGENT_IP   "172.20.10.5"
#define AGENT_PORT 8888

#endif
