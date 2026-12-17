#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/float32.h>
#include "farmmate_config.h"

// Classic ESP32: DHT11 DATA=4, CdS divider ADC1=34.
constexpr uint8_t DHT_PIN = 4, LIGHT_PIN = 34;
rcl_publisher_t pubs[3];
rcl_timer_t timer;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
#define CHECK(call) do { if ((call) != RCL_RET_OK) while (true) delay(1000); } while (0)

bool read_dht11(float &temperature, float &humidity) {
  uint8_t data[5] = {};
  pinMode(DHT_PIN, OUTPUT); digitalWrite(DHT_PIN, LOW); delay(20);
  digitalWrite(DHT_PIN, HIGH); delayMicroseconds(30); pinMode(DHT_PIN, INPUT_PULLUP);
  if (!pulseIn(DHT_PIN, LOW, 120) || !pulseIn(DHT_PIN, HIGH, 120)) return false;
  for (int bit = 0; bit < 40; ++bit) {
    if (!pulseIn(DHT_PIN, LOW, 120)) return false;
    unsigned long high = pulseIn(DHT_PIN, HIGH, 120);
    if (!high) return false;
    data[bit / 8] = (data[bit / 8] << 1) | (high > 45);
  }
  if (uint8_t(data[0] + data[1] + data[2] + data[3]) != data[4]) return false;
  humidity = data[0] + data[1] * 0.1f;
  temperature = ((data[2] & 0x7F) + data[3] * 0.1f) * ((data[2] & 0x80) ? -1 : 1);
  return true;
}

void publish_sensor(rcl_timer_t *t, int64_t) {
  if (!t) return;
  float values[3] = {};
  bool valid = read_dht11(values[0], values[1]);
  values[2] = analogRead(LIGHT_PIN); // raw ADC count, not lux
  for (int i = valid ? 0 : 2; i < 3; ++i) {
    std_msgs__msg__Float32 msg = {}; msg.data = values[i];
    rcl_ret_t result = rcl_publish(&pubs[i], &msg, nullptr); (void)result;
  }
}

void setup() {
  pinMode(LIGHT_PIN, INPUT); analogReadResolution(12); pinMode(DHT_PIN, INPUT_PULLUP);
  set_microros_wifi_transports(FARM_WIFI_SSID, FARM_WIFI_PASSWORD, FARM_AGENT_IP, FARM_AGENT_PORT);
  delay(2000); allocator = rcl_get_default_allocator();
  CHECK(rclc_support_init(&support, 0, nullptr, &allocator));
  CHECK(rclc_node_init_default(&node, "farmmate_sensor_esp", "", &support));
  const char *topics[] = {"/farmmate/sensor/temperature_c", "/farmmate/sensor/humidity_percent", "/farmmate/sensor/light_raw"};
  for (int i = 0; i < 3; ++i)
    CHECK(rclc_publisher_init_best_effort(&pubs[i], &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), topics[i]));
  CHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(2500), publish_sensor));
  CHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  CHECK(rclc_executor_add_timer(&executor, &timer));
}
void loop() { rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)); delay(10); }
