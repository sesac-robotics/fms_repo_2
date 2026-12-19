#pragma once

// 이 파일을 farmmate_config.h 로 복사한 뒤 값을 채운다. farmmate_config.h 는 git에 올리지 않는다.
// FARM_AGENT_IP 는 micro-ROS agent를 실행하는 노트북의 Wi-Fi IPv4 (127.0.0.1 아님).
#define FARM_WIFI_SSID "YOUR_WIFI_SSID"
#define FARM_WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#define FARM_AGENT_IP "192.168.0.100"
#define FARM_AGENT_PORT 8888
// ROS 2 도메인. main의 FMS(fms.sh)·로봇과 같은 10. agent는 이 값을 따르고, 브리지는 ROS_DOMAIN_ID=10으로 켠다.
#define FARM_DOMAIN_ID 10

// 지붕 서보 2개: 문 한 짝의 양쪽 끝에 하나씩 달려 같이 연다(안정적으로 열리게). 마주 보고 달려서
// 각도는 서로 반대로 돌지만 문은 한 방향으로 움직인다. 두 서보는 항상 같은 %로 같이 움직인다.
// 0(잠금)이면 서보에 PWM을 내보내지 않는다. 배선 · 전원 확인 후 기구와 떼어 놓고 1로 바꿔 시험한다.
#define ROOF_MOTORS_ENABLED 0
// 안전 범위: 어떤 명령이 와도 서보는 이 범위 밖으로 가지 않는다 (펌웨어가 마지막에 자른다).
#define ROOF_SAFE_MIN_DEG 90
#define ROOF_SAFE_MAX_DEG 150
// 지붕 0% = 닫힘 각도, 100% = 열림 각도. 모두 안전 범위 안이어야 한다 (밖이면 컴파일 오류).
// 서보1(문 왼쪽 끝, D25): 90 -> 150,  서보2(문 오른쪽 끝, D26): 150 -> 90 (거울).
// 기구에 달아 본 뒤 좁혀도 되지만, 두 서보가 움직이는 폭(|열림-닫힘|)은 같게 둔다. 다르면 문이 비틀린다.
#define ROOF_LEFT_CLOSED_DEG 90
#define ROOF_LEFT_OPEN_DEG 150
#define ROOF_RIGHT_CLOSED_DEG 150
#define ROOF_RIGHT_OPEN_DEG 90
