// ESP2 lcd_esp: 브리지가 보낸 두 줄 글자를 1602 LCD에 표시한다.
// 구독 /farmmate/display/lcd (std_msgs/String, 16자 + '|' + 16자 = 33자). 배선 · 설정은 README 참고.
// ESP32 Arduino core 2.0.2 + micro_ros_arduino 2.0.8-jazzy. 설정은 farmmate_config.h (git 제외, example 복사).
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/string.h>
#include <LiquidCrystal.h>
#include "farmmate_config.h"

// LCD 핀: RS, E, D4, D5, D6, D7 (GPIO)
LiquidCrystal lcd(21, 22, 23, 27, 32, 33);
rcl_subscription_t lcd_sub;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
std_msgs__msg__String lcd_message;
char buffer[65];
unsigned long last_lcd_ms = 0;
bool have_lcd = false;
// agent(노트북 · FMS PC)가 늦게 켜지거나 재시작돼도 스스로 다시 붙는다 (micro-ROS 재접속 방식).
enum class Link { WAITING_AGENT, AGENT_AVAILABLE, CONNECTED, DISCONNECTED };
Link link_state = Link::WAITING_AGENT;
unsigned long last_ping_ms = 0;
#define TRY(call)                           \
  do {                                      \
    if ((call) != RCL_RET_OK) return false; \
  } while (0)

void show(const char* line1, const char* line2 = "") {
  lcd.clear();
  lcd.print(line1);
  lcd.setCursor(0, 1);
  lcd.print(line2);
}

void receive_lcd(const void* data) {
  const auto* m = static_cast<const std_msgs__msg__String*>(data);
  if (m->data.size != 33 || m->data.data[16] != '|') return;
  for (int row = 0; row < 2; ++row) {
    lcd.setCursor(0, row);
    for (int col = 0; col < 16; ++col) lcd.write((uint8_t)m->data.data[row * 17 + col]);
  }
  last_lcd_ms = millis();
  have_lcd = true;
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
  TRY(rclc_subscription_init_default(&lcd_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
                                     "/farmmate/display/lcd"));
  lcd_message.data.data = buffer;
  lcd_message.data.size = 0;
  lcd_message.data.capacity = sizeof(buffer);
  executor = rclc_executor_get_zero_initialized_executor();
  TRY(rclc_executor_init(&executor, &support.context, 1, &allocator));
  TRY(rclc_executor_add_subscription(&executor, &lcd_sub, &lcd_message, receive_lcd, ON_NEW_DATA));
  return true;
}

void destroy_entities() {
  // agent 가 이미 없으므로 세션 정리를 기다리지 않는다
  rmw_context_t* rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  (void)rcl_subscription_fini(&lcd_sub, &node);
  (void)rclc_executor_fini(&executor);
  (void)rcl_node_fini(&node);
  (void)rclc_support_fini(&support);
}

void setup() {
  lcd.begin(16, 2);
  show("CONNECTING WIFI");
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
      if (create_entities())
        link_state = Link::CONNECTED;
      else {
        destroy_entities();
        link_state = Link::WAITING_AGENT;
      }
      break;
    case Link::CONNECTED:
      if (now - last_ping_ms >= 1000) {
        last_ping_ms = now;
        if (rmw_uros_ping_agent(200, 3) != RMW_RET_OK) {
          link_state = Link::DISCONNECTED;
          break;
        }
      }
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(20));
      if (have_lcd && millis() - last_lcd_ms > 5000) {
        show("PC LINK LOST");
        have_lcd = false;
      }
      break;
    case Link::DISCONNECTED:
      destroy_entities();
      have_lcd = false;
      show("PC LINK LOST", "WAITING FOR PC");
      link_state = Link::WAITING_AGENT;
      break;
  }
  delay(10);
}
