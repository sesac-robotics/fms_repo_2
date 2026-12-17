#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/ping.h>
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

// Wait for a pulse to end without skipping an already-started pulse.
bool wait_level(uint8_t level, uint32_t timeout_us = 150) {
  const uint32_t start = micros();
  while (digitalRead(DHT_PIN) == level) {
    if (micros() - start >= timeout_us) return false;
  }
  return true;
}
bool read_dht11(float &temperature, float &humidity) {
  uint8_t data[5] = {};
  pinMode(DHT_PIN, OUTPUT); digitalWrite(DHT_PIN, LOW); delay(20);
  pinMode(DHT_PIN, INPUT_PULLUP); // release the line for the sensor response
  noInterrupts();
  bool ok = wait_level(HIGH) && wait_level(LOW) && wait_level(HIGH);
  for (int bit = 0; bit < 40 && ok; ++bit) {
    ok = wait_level(LOW);
    uint32_t start = micros();
    if (ok) ok = wait_level(HIGH);
    data[bit / 8] = (data[bit / 8] << 1) | (micros() - start > 45);
  }
  interrupts();
  if (!ok || uint8_t(data[0] + data[1] + data[2] + data[3]) != data[4]) return false;
  humidity = data[0] + data[1] * 0.1f;
  temperature = ((data[2] & 0x7F) + data[3] * 0.1f) * ((data[2] & 0x80) ? -1 : 1);
  return true;
}

void publish_sensor(rcl_timer_t *t, int64_t) {
  if (!t) return;
  float values[3] = {};
  bool valid = read_dht11(values[0], values[1]);
  values[2] = analogRead(LIGHT_PIN); // raw ADC count, not lux
  if (valid) Serial.printf("[farm] T=%.1f C H=%.1f %% Light ADC=%.0f\n", values[0], values[1], values[2]);
  else Serial.printf("[farm] DHT11 read failed, Light ADC=%.0f\n", values[2]);
  for (int i = valid ? 0 : 2; i < 3; ++i) {
    std_msgs__msg__Float32 msg = {}; msg.data = values[i];
    rcl_ret_t result = rcl_publish(&pubs[i], &msg, nullptr); (void)result;
  }
}

void setup() {
  pinMode(LIGHT_PIN, INPUT); analogReadResolution(12); pinMode(DHT_PIN, INPUT_PULLUP);
  Serial.begin(115200); delay(500);
  Serial.println("[farm] Connecting to WiFi (2.4 GHz required)");
  WiFi.mode(WIFI_STA); WiFi.begin(FARM_WIFI_SSID, FARM_WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    Serial.printf("[farm] WiFi status: %d\n", (int)WiFi.status()); delay(2000);
  }
  Serial.print("[farm] WiFi connected, ESP IP: "); Serial.println(WiFi.localIP());
  // Same UDP transport as set_microros_wifi_transports, registered after diagnostic connection.
  static micro_ros_agent_locator locator;
  if (!locator.address.fromString(FARM_AGENT_IP)) { Serial.println("[farm] Invalid agent IP"); while (true) delay(1000); }
  locator.port = FARM_AGENT_PORT;
  rmw_uros_set_custom_transport(false, &locator, arduino_wifi_transport_open,
      arduino_wifi_transport_close, arduino_wifi_transport_write, arduino_wifi_transport_read);
  while (rmw_uros_ping_agent(1000, 1) != RMW_RET_OK) {
    Serial.println("[farm] Agent unreachable; check PC IP, UDP port and network isolation"); delay(2000);
  }
  Serial.printf("[farm] Agent reachable, ROS domain %d\n", FARM_DOMAIN_ID);
  allocator = rcl_get_default_allocator();
  rcl_init_options_t options = rcl_get_zero_initialized_init_options();
  CHECK(rcl_init_options_init(&options, allocator));
  CHECK(rcl_init_options_set_domain_id(&options, FARM_DOMAIN_ID));
  CHECK(rclc_support_init_with_options(&support, 0, nullptr, &options, &allocator));
  CHECK(rcl_init_options_fini(&options));
  CHECK(rclc_node_init_default(&node, "farmmate_sensor_esp", "", &support));
  const char *topics[] = {"/farmmate/sensor/temperature_c", "/farmmate/sensor/humidity_percent", "/farmmate/sensor/light_raw"};
  for (int i = 0; i < 3; ++i)
    CHECK(rclc_publisher_init_best_effort(&pubs[i], &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), topics[i]));
  CHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(2500), publish_sensor));
  CHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  CHECK(rclc_executor_add_timer(&executor, &timer));
  Serial.println("[farm] Sensor publishers started");
}
void loop() { rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)); delay(10); }
