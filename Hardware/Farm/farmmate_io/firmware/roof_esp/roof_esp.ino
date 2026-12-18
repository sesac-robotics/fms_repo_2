// ESP3: 지붕 서보 2개 전용. /farmmate/roof/set_percent (0~100 %) 를 받아 문 한 짝을 연다.
// 서보1(D25) · 서보2(D26)는 문 한 짝의 양쪽 끝에 마주 보고 달려서, 각도는 반대로 돌고 문은 한 방향으로 움직인다.
// 200ms 마다 ROOF_STEP_PERCENT 씩 움직인다 (지금 100 = 한 번에). 각도는 소수(µs 단위 펄스)로 보낸다.
// ESP32 Arduino core 2.0.2 + micro_ros_arduino 2.0.8-jazzy. 설정은 farmmate_config.h (git 제외, example 복사).
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/int16.h>
#include "farmmate_config.h"

static_assert(ROOF_SAFE_MIN_DEG >= 0 && ROOF_SAFE_MIN_DEG < ROOF_SAFE_MAX_DEG && ROOF_SAFE_MAX_DEG <= 180, "ROOF_SAFE_*_DEG 범위가 잘못됨");
#define ROOF_IN_SAFE(d) ((d) >= ROOF_SAFE_MIN_DEG && (d) <= ROOF_SAFE_MAX_DEG)
static_assert(ROOF_IN_SAFE(ROOF_LEFT_CLOSED_DEG) && ROOF_IN_SAFE(ROOF_LEFT_OPEN_DEG) &&
              ROOF_IN_SAFE(ROOF_RIGHT_CLOSED_DEG) && ROOF_IN_SAFE(ROOF_RIGHT_OPEN_DEG),
              "ROOF_*_CLOSED/OPEN_DEG 는 ROOF_SAFE_MIN_DEG ~ ROOF_SAFE_MAX_DEG 안이어야 함");

constexpr int SERVO1_PIN = 25, SERVO2_PIN = 26;
#ifndef ROOF_STEP_PERCENT
#define ROOF_STEP_PERCENT 100             // 100 = 나눠 가지 않고 목표 각도로 한 번에 (서보 자체 속도로 움직임)
#endif
static_assert(ROOF_STEP_PERCENT >= 1 && ROOF_STEP_PERCENT <= 100, "ROOF_STEP_PERCENT 는 1 ~ 100");
constexpr unsigned long STEP_MS = 200;   // 200ms 마다 한 번 (임시값, 시험하며 정함)
constexpr float STEP_PERCENT = ROOF_STEP_PERCENT;   // 한 번에 ROOF_STEP_PERCENT %, 0 -> 100% 는 100/ROOF_STEP_PERCENT 번

rcl_subscription_t roof_sub;
rcl_publisher_t roof_pub;
std_msgs__msg__Int16 roof_message, roof_status;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
unsigned long last_step_ms = 0, last_status_ms = 0, last_ping_ms = 0;
bool servo_started = false;
float roof_percent = 0;
int roof_target = 0;
enum class Link { WAITING_AGENT, AGENT_AVAILABLE, CONNECTED, DISCONNECTED };
Link link_state = Link::WAITING_AGENT;
#define TRY(call) do { if ((call) != RCL_RET_OK) return false; } while (0)

void write_servo(int channel, float angle) {
  angle = constrain(angle, (float)ROOF_SAFE_MIN_DEG, (float)ROOF_SAFE_MAX_DEG);   // 마지막 안전장치
  const float pulse_us = 500.0f + angle * 2000.0f / 180.0f;                      // 소수 각도 그대로 µs 로
  ledcWrite(channel, (uint32_t)(pulse_us * 65535.0f / 20000.0f));
}
// 지붕 % -> 각도. 두 서보는 같은 % 로 같은 순간에 같이 움직여서 서로 버티지 않게 한다.
void write_roof() {
  write_servo(0, ROOF_LEFT_CLOSED_DEG + (ROOF_LEFT_OPEN_DEG - ROOF_LEFT_CLOSED_DEG) * roof_percent / 100.0f);
  write_servo(1, ROOF_RIGHT_CLOSED_DEG + (ROOF_RIGHT_OPEN_DEG - ROOF_RIGHT_CLOSED_DEG) * roof_percent / 100.0f);
}
void receive_roof(const void *data) {
  const int target = static_cast<const std_msgs__msg__Int16 *>(data)->data;
  if (target < 0 || target > 100) { Serial.printf("[roof] ignore %d (0~100 only)\n", target); return; }
  if (!ROOF_MOTORS_ENABLED) { Serial.printf("[roof] locked, ignore %d%%\n", target); return; }
  if (!servo_started) {
    // 처음 명령: PWM 을 켜고 닫힘(0%) 각도로 먼저 간다. 문은 닫힘 위치에 두고 켠다.
    ledcSetup(0, 50, 16); ledcSetup(1, 50, 16);
    ledcAttachPin(SERVO1_PIN, 0); ledcAttachPin(SERVO2_PIN, 1);
    roof_percent = 0; write_roof(); servo_started = true;
    Serial.println("[roof] servo PWM on, at 0% (closed)");
  }
  roof_target = target;
  Serial.printf("[roof] target %d%%\n", target);
}
bool create_entities() {
  allocator = rcl_get_default_allocator();
  rcl_init_options_t options = rcl_get_zero_initialized_init_options();
  TRY(rcl_init_options_init(&options, allocator));
  TRY(rcl_init_options_set_domain_id(&options, FARM_DOMAIN_ID));
  rcl_ret_t ret = rclc_support_init_with_options(&support, 0, NULL, &options, &allocator);
  rcl_init_options_fini(&options);
  TRY(ret);
  TRY(rclc_node_init_default(&node, "farmmate_roof_esp", "", &support));
  TRY(rclc_subscription_init_default(&roof_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16), "/farmmate/roof/set_percent"));
  TRY(rclc_publisher_init_best_effort(&roof_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16), "/farmmate/roof/output_percent"));
  executor = rclc_executor_get_zero_initialized_executor();
  TRY(rclc_executor_init(&executor, &support.context, 1, &allocator));
  TRY(rclc_executor_add_subscription(&executor, &roof_sub, &roof_message, receive_roof, ON_NEW_DATA));
  return true;
}
void destroy_entities() {
  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  (void)rcl_subscription_fini(&roof_sub, &node);
  (void)rcl_publisher_fini(&roof_pub, &node);
  (void)rclc_executor_fini(&executor);
  (void)rcl_node_fini(&node);
  (void)rclc_support_fini(&support);
}

void setup() {
  Serial.begin(115200); delay(300);
  Serial.printf("[roof] motors %s, servo1 %d->%d, servo2 %d->%d, safe %d~%d\n", ROOF_MOTORS_ENABLED ? "ENABLED" : "locked",
                ROOF_LEFT_CLOSED_DEG, ROOF_LEFT_OPEN_DEG, ROOF_RIGHT_CLOSED_DEG, ROOF_RIGHT_OPEN_DEG, ROOF_SAFE_MIN_DEG, ROOF_SAFE_MAX_DEG);
  Serial.println("[roof] Connecting to WiFi (2.4 GHz)");
  set_microros_wifi_transports(FARM_WIFI_SSID, FARM_WIFI_PASSWORD, FARM_AGENT_IP, FARM_AGENT_PORT);
  WiFi.setAutoReconnect(true);
  Serial.printf("[roof] WiFi ok, agent %s:%d, domain %d\n", FARM_AGENT_IP, FARM_AGENT_PORT, FARM_DOMAIN_ID);
}

void loop() {
  const unsigned long now = millis();
  switch (link_state) {
    case Link::WAITING_AGENT:
      if (now - last_ping_ms >= 1000) {
        last_ping_ms = now;
        if (rmw_uros_ping_agent(200, 1) == RMW_RET_OK) link_state = Link::AGENT_AVAILABLE;
      }
      break;
    case Link::AGENT_AVAILABLE:
      if (create_entities()) { link_state = Link::CONNECTED; Serial.println("[roof] connected"); }
      else { destroy_entities(); link_state = Link::WAITING_AGENT; }
      break;
    case Link::CONNECTED:
      if (now - last_ping_ms >= 1000) {
        last_ping_ms = now;
        if (rmw_uros_ping_agent(200, 3) != RMW_RET_OK) { link_state = Link::DISCONNECTED; break; }
      }
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
      if (millis() - last_status_ms >= 1000) {
        roof_status.data = servo_started ? (int)lroundf(roof_percent) : -1;   // 서보에 보낸 목표값 (실제 위치 측정값 아님), 잠금이면 -1
        rcl_ret_t result = rcl_publish(&roof_pub, &roof_status, NULL); (void)result;
        last_status_ms = millis();
      }
      break;
    case Link::DISCONNECTED:
      destroy_entities();
      Serial.println("[roof] agent lost, waiting");
      link_state = Link::WAITING_AGENT;
      break;
  }
  // 연결이 끊겨도 마지막 목표까지만 천천히 가고 멈춘다. 200ms 마다 한 칸씩.
  if (servo_started && roof_percent != roof_target && millis() - last_step_ms >= STEP_MS) {
    const float t = roof_target;
    roof_percent = t > roof_percent ? fminf(roof_percent + STEP_PERCENT, t) : fmaxf(roof_percent - STEP_PERCENT, t);
    write_roof(); last_step_ms = millis();
  }
  delay(2);
}
