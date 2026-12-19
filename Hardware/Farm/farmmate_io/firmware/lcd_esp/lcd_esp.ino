#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/string.h>
#include <std_msgs/msg/int16.h>
#include <LiquidCrystal.h>
#include "farmmate_config.h"

// 지붕 서보 안전 범위 (예전 설정 파일에 없으면 90 ~ 150도)
#ifndef ROOF_SAFE_MIN_DEG
#define ROOF_SAFE_MIN_DEG 90
#endif
#ifndef ROOF_SAFE_MAX_DEG
#define ROOF_SAFE_MAX_DEG 150
#endif
static_assert(ROOF_SAFE_MIN_DEG >= 0 && ROOF_SAFE_MIN_DEG < ROOF_SAFE_MAX_DEG && ROOF_SAFE_MAX_DEG <= 180, "ROOF_SAFE_*_DEG 범위가 잘못됨");
#define ROOF_IN_SAFE(d) ((d) >= ROOF_SAFE_MIN_DEG && (d) <= ROOF_SAFE_MAX_DEG)
static_assert(ROOF_IN_SAFE(ROOF_LEFT_CLOSED_DEG) && ROOF_IN_SAFE(ROOF_LEFT_OPEN_DEG) &&
              ROOF_IN_SAFE(ROOF_RIGHT_CLOSED_DEG) && ROOF_IN_SAFE(ROOF_RIGHT_OPEN_DEG),
              "ROOF_*_CLOSED/OPEN_DEG 는 ROOF_SAFE_MIN_DEG ~ ROOF_SAFE_MAX_DEG 안이어야 함");

// ESP32 Arduino core 2.x: LCD RS/E/D4/D5/D6/D7; servo signals GPIO25/26.
LiquidCrystal lcd(21, 22, 23, 27, 32, 33);
rcl_subscription_t lcd_sub, roof_sub;
rcl_publisher_t roof_pub;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
std_msgs__msg__String lcd_message;
std_msgs__msg__Int16 roof_message, roof_status;
char buffer[65];
unsigned long last_lcd_ms = 0, last_step_ms = 0, last_status_ms = 0;
bool have_lcd = false, servo_started = false;
int roof_percent = 0, roof_target = 0;
// agent(노트북 · FMS PC)가 늦게 켜지거나 재시작돼도 스스로 다시 붙는다 (micro-ROS 재접속 방식).
enum class Link { WAITING_AGENT, AGENT_AVAILABLE, CONNECTED, DISCONNECTED };
Link link_state = Link::WAITING_AGENT;
unsigned long last_ping_ms = 0;
#define TRY(call) do { if ((call) != RCL_RET_OK) return false; } while (0)

void show(const char *line1, const char *line2 = "") {
  lcd.clear(); lcd.print(line1); lcd.setCursor(0, 1); lcd.print(line2);
}

void receive_lcd(const void *data) {
  const auto *m = static_cast<const std_msgs__msg__String *>(data);
  if (m->data.size != 33 || m->data.data[16] != '|') return;
  for (int row = 0; row < 2; ++row) {
    lcd.setCursor(0, row);
    for (int col = 0; col < 16; ++col) lcd.write((uint8_t)m->data.data[row * 17 + col]);
  }
  last_lcd_ms = millis(); have_lcd = true;
}
void write_servo(int channel, int angle) {
  angle = constrain(angle, ROOF_SAFE_MIN_DEG, ROOF_SAFE_MAX_DEG);   // 마지막 안전장치: 어떤 값이 와도 안전 범위 안으로
  const uint32_t pulse_us = map(angle, 0, 180, 500, 2500);
  ledcWrite(channel, pulse_us * 65535UL / 20000UL);
}
// 지붕 % -> 각도. 서보1 · 서보2는 문 한 짝의 양쪽 끝에 마주 보고 달려서 각도는 반대로, 문은 한 방향으로 움직인다.
// 같은 % 로 같은 순간에 같이 움직여서 두 서보가 서로 버티지 않게 한다.
void write_roof() {
  write_servo(0, map(roof_percent, 0, 100, ROOF_LEFT_CLOSED_DEG, ROOF_LEFT_OPEN_DEG));
  write_servo(1, map(roof_percent, 0, 100, ROOF_RIGHT_CLOSED_DEG, ROOF_RIGHT_OPEN_DEG));
}
void receive_roof(const void *data) {
  const int target = static_cast<const std_msgs__msg__Int16 *>(data)->data;
  if (!ROOF_MOTORS_ENABLED || target < 0 || target > 100) return;
  if (!servo_started) {
    // Calibration prerequisite: mechanism manually positioned at the closed endpoints.
    ledcSetup(0, 50, 16); ledcSetup(1, 50, 16);
    ledcAttachPin(25, 0); ledcAttachPin(26, 1);
    roof_percent = 0; write_roof(); servo_started = true;
  }
  roof_target = target;
}
bool create_entities() {
  allocator = rcl_get_default_allocator();
  rcl_init_options_t options = rcl_get_zero_initialized_init_options();
  TRY(rcl_init_options_init(&options, allocator));
  TRY(rcl_init_options_set_domain_id(&options, FARM_DOMAIN_ID));
  rcl_ret_t ret = rclc_support_init_with_options(&support, 0, NULL, &options, &allocator);
  rcl_init_options_fini(&options);
  TRY(ret);
  TRY(rclc_node_init_default(&node, "farmmate_lcd_esp", "", &support));
  TRY(rclc_subscription_init_default(&lcd_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/farmmate/display/lcd"));
  TRY(rclc_subscription_init_default(&roof_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16), "/farmmate/roof/set_percent"));
  TRY(rclc_publisher_init_best_effort(&roof_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16), "/farmmate/roof/output_percent"));
  lcd_message.data.data = buffer; lcd_message.data.size = 0; lcd_message.data.capacity = sizeof(buffer);
  executor = rclc_executor_get_zero_initialized_executor();
  TRY(rclc_executor_init(&executor, &support.context, 2, &allocator));
  TRY(rclc_executor_add_subscription(&executor, &lcd_sub, &lcd_message, receive_lcd, ON_NEW_DATA));
  TRY(rclc_executor_add_subscription(&executor, &roof_sub, &roof_message, receive_roof, ON_NEW_DATA));
  return true;
}

void destroy_entities() {
  // agent 가 이미 없으므로 세션 정리를 기다리지 않는다
  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  (void)rcl_subscription_fini(&lcd_sub, &node);
  (void)rcl_subscription_fini(&roof_sub, &node);
  (void)rcl_publisher_fini(&roof_pub, &node);
  (void)rclc_executor_fini(&executor);
  (void)rcl_node_fini(&node);
  (void)rclc_support_fini(&support);
}

void setup() {
  lcd.begin(16, 2); show("CONNECTING WIFI");
  // Wi-Fi 연결 (2.4 GHz) 후 agent 로 가는 UDP 통로를 정한다. agent 접속은 loop 에서 계속 시도
  set_microros_wifi_transports(FARM_WIFI_SSID, FARM_WIFI_PASSWORD, FARM_AGENT_IP, FARM_AGENT_PORT);
  WiFi.setAutoReconnect(true);
  show("WAITING FOR PC");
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
      if (create_entities()) link_state = Link::CONNECTED;
      else { destroy_entities(); link_state = Link::WAITING_AGENT; }
      break;
    case Link::CONNECTED:
      if (now - last_ping_ms >= 1000) {
        last_ping_ms = now;
        if (rmw_uros_ping_agent(200, 3) != RMW_RET_OK) { link_state = Link::DISCONNECTED; break; }
      }
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(20));
      if (now - last_status_ms >= 1000) {
        roof_status.data = servo_started ? roof_percent : -1; // PWM setpoint, not measured position.
        rcl_ret_t result = rcl_publish(&roof_pub, &roof_status, NULL); (void)result;
        last_status_ms = now;
      }
      if (have_lcd && millis() - last_lcd_ms > 5000) { show("PC LINK LOST"); have_lcd = false; }
      break;
    case Link::DISCONNECTED:
      destroy_entities(); have_lcd = false;
      show("PC LINK LOST", "WAITING FOR PC");
      link_state = Link::WAITING_AGENT;
      break;
  }
  // 지붕 서보: ROOF_MOTORS_ENABLED=0 이면 servo_started 가 false 라 움직이지 않는다. 연결이 끊겨도 마지막 목표까지만 천천히 간다
  if (servo_started && roof_percent != roof_target && now - last_step_ms >= 100) {
    roof_percent += roof_target > roof_percent ? 1 : -1;
    write_roof(); last_step_ms = now;
  }
  delay(10);
}
