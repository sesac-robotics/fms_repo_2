#pragma once

// 이 파일을 farmmate_config.h 로 복사한 뒤 값을 채운다. farmmate_config.h 는 git에 올리지 않는다.
// FARM_AGENT_IP 는 micro-ROS agent를 실행하는 노트북의 Wi-Fi IPv4 (127.0.0.1 아님).
#define FARM_WIFI_SSID "YOUR_WIFI_SSID"
#define FARM_WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#define FARM_AGENT_IP "192.168.0.100"
#define FARM_AGENT_PORT 8888
// ROS 2 도메인. 로컬 시험 20, FMS 연결 시 FMS와 같은 번호(10). agent·브리지도 같은 번호로 맞춘다.
#define FARM_DOMAIN_ID 20

// 지붕 서보: 이번 범위 밖. 0(잠금) 그대로 둔다. 보정 전에는 서보에 PWM을 내보내지 않는다.
#define ROOF_MOTORS_ENABLED 0
#define ROOF_LEFT_CLOSED_DEG 90
#define ROOF_LEFT_OPEN_DEG 70
#define ROOF_RIGHT_CLOSED_DEG 90
#define ROOF_RIGHT_OPEN_DEG 110
