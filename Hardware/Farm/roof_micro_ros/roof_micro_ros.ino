#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <esp_arduino_version.h>

constexpr int MOTOR1_PIN = 23;
constexpr int MOTOR2_PIN = 22;

int targetAngle = -1;
bool enabled = false;

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_subscription_t subscriber;
rcl_publisher_t publisher;
rclc_executor_t executor;

std_msgs__msg__Int32 command;
std_msgs__msg__Int32MultiArray status;
int32_t statusData[3];

void setPWM(int pin, int angle) {
  int pulse = map(constrain(angle, 0, 180),
                  0, 180, 1000, 2000);

  uint32_t duty = (uint32_t)pulse *
                  65536UL / 20000UL;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(pin == MOTOR1_PIN ? 0 : 1, duty);
#endif
}

void stopPWM() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR1_PIN, 0);
  ledcWrite(MOTOR2_PIN, 0);
#else
  ledcWrite(0, 0);
  ledcWrite(1, 0);
#endif
  enabled = false;
}

void publishStatus() {
  statusData[0] = targetAngle;
  statusData[1] = targetAngle;
  statusData[2] = enabled ? 1 : 0;

  rcl_publish(&publisher, &status, NULL);
}

void receiveCommand(const void *msg) {
  int angle =
    ((const std_msgs__msg__Int32 *)msg)->data;

  if (angle == -1) {
    stopPWM();
    publishStatus();
    return;
  }

  if (angle < 0 || angle > 180) return;

  targetAngle = angle;
  setPWM(MOTOR1_PIN, angle);
  setPWM(MOTOR2_PIN, angle);
  enabled = true;

  publishStatus();
}

void fatal() {
  stopPWM();
  delay(100);
  ESP.restart();
}

#define CHECK(call) \
  if ((call) != RCL_RET_OK) { fatal(); return; }

void setup() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ledcAttach(MOTOR1_PIN, 50, 16) ||
      !ledcAttach(MOTOR2_PIN, 50, 16)) {
    while (true) delay(1000);
  }
#else
  ledcSetup(0, 50, 16);
  ledcSetup(1, 50, 16);
  ledcAttachPin(MOTOR1_PIN, 0);
  ledcAttachPin(MOTOR2_PIN, 1);
#endif

  stopPWM();
  set_microros_transports();

  while (rmw_uros_ping_agent(100, 1)
         != RMW_RET_OK) {
    delay(100);
  }

  allocator = rcl_get_default_allocator();

  CHECK(rclc_support_init(
    &support, 0, NULL, &allocator));

  CHECK(rclc_node_init_default(
    &node, "roof_controller", "", &support));

  CHECK(rclc_subscription_init_default(
    &subscriber, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
    "/roof/command"));

  CHECK(rclc_publisher_init_default(
    &publisher, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(
      std_msgs, msg, Int32MultiArray),
    "/roof/status"));

  status.data.data = statusData;
  status.data.size = 3;
  status.data.capacity = 3;

  CHECK(rclc_executor_init(
    &executor, &support.context, 1, &allocator));

  CHECK(rclc_executor_add_subscription(
    &executor, &subscriber, &command,
    &receiveCommand, ON_NEW_DATA));
}

void loop() {
  rclc_executor_spin_some(
    &executor, RCL_MS_TO_NS(10));

  static uint32_t lastStatus = 0;
  static uint32_t lastPing = 0;

  if (millis() - lastStatus >= 200) {
    publishStatus();
    lastStatus = millis();
  }

  if (millis() - lastPing >= 500) {
    lastPing = millis();

    if (rmw_uros_ping_agent(50, 1)
        != RMW_RET_OK) {
      fatal();
    }
  }
}
