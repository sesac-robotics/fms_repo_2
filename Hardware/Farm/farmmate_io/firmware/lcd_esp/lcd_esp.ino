#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/string.h>
#include <std_msgs/msg/int16.h>
#include <LiquidCrystal.h>
#include "farmmate_config.h"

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
#define CHECK(call) do { if ((call) != RCL_RET_OK) { lcd.clear(); lcd.print("ROS INIT ERROR"); while (true) delay(1000); } } while (0)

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
  const uint32_t pulse_us = map(angle, 0, 180, 500, 2500);
  ledcWrite(channel, pulse_us * 65535UL / 20000UL);
}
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
void setup() {
  lcd.begin(16, 2); lcd.print("WAITING FOR PC");
  set_microros_wifi_transports(FARM_WIFI_SSID, FARM_WIFI_PASSWORD, FARM_AGENT_IP, FARM_AGENT_PORT);
  delay(2000); allocator = rcl_get_default_allocator();
  rcl_init_options_t options = rcl_get_zero_initialized_init_options();
  CHECK(rcl_init_options_init(&options, allocator));
  CHECK(rcl_init_options_set_domain_id(&options, FARM_DOMAIN_ID));
  CHECK(rclc_support_init_with_options(&support, 0, NULL, &options, &allocator));
  CHECK(rcl_init_options_fini(&options));
  CHECK(rclc_node_init_default(&node, "farmmate_lcd_esp", "", &support));
  CHECK(rclc_subscription_init_default(&lcd_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/farmmate/display/lcd"));
  CHECK(rclc_subscription_init_default(&roof_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16), "/farmmate/roof/set_percent"));
  CHECK(rclc_publisher_init_best_effort(&roof_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16), "/farmmate/roof/output_percent"));
  lcd_message.data.data = buffer; lcd_message.data.size = 0; lcd_message.data.capacity = sizeof(buffer);
  CHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  CHECK(rclc_executor_add_subscription(&executor, &lcd_sub, &lcd_message, receive_lcd, ON_NEW_DATA));
  CHECK(rclc_executor_add_subscription(&executor, &roof_sub, &roof_message, receive_roof, ON_NEW_DATA));
}
void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(20));
  unsigned long now = millis();
  if (servo_started && roof_percent != roof_target && now - last_step_ms >= 100) {
    roof_percent += roof_target > roof_percent ? 1 : -1;
    write_roof(); last_step_ms = now;
  }
  if (now - last_status_ms >= 1000) {
    roof_status.data = servo_started ? roof_percent : -1; // PWM setpoint, not measured position.
    rcl_ret_t result = rcl_publish(&roof_pub, &roof_status, NULL); (void)result;
    last_status_ms = now;
  }
  if (have_lcd && now - last_lcd_ms > 5000) {
    lcd.clear(); lcd.print("PC LINK LOST"); have_lcd = false;
  }
  delay(10);
}
