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
// agent(노트북 · FMS PC)가 늦게 켜지거나 재시작돼도 스스로 다시 붙는다 (micro-ROS 재접속 방식).
enum class Link { WAITING_AGENT, AGENT_AVAILABLE, CONNECTED, DISCONNECTED };
Link link_state = Link::WAITING_AGENT;
unsigned long last_ping_ms = 0, last_wait_log_ms = 0;
#define TRY(call) do { if ((call) != RCL_RET_OK) return false; } while (0)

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

bool create_entities() {
  allocator = rcl_get_default_allocator();
  rcl_init_options_t options = rcl_get_zero_initialized_init_options();
  TRY(rcl_init_options_init(&options, allocator));
  TRY(rcl_init_options_set_domain_id(&options, FARM_DOMAIN_ID));
  rcl_ret_t ret = rclc_support_init_with_options(&support, 0, nullptr, &options, &allocator);
  rcl_init_options_fini(&options);
  TRY(ret);
  TRY(rclc_node_init_default(&node, "farmmate_sensor_esp", "", &support));
  const char *topics[] = {"/farmmate/sensor/temperature_c", "/farmmate/sensor/humidity_percent", "/farmmate/sensor/light_raw"};
  for (int i = 0; i < 3; ++i)
    TRY(rclc_publisher_init_best_effort(&pubs[i], &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), topics[i]));
  TRY(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(2500), publish_sensor));
  executor = rclc_executor_get_zero_initialized_executor();
  TRY(rclc_executor_init(&executor, &support.context, 1, &allocator));
  TRY(rclc_executor_add_timer(&executor, &timer));
  return true;
}

void destroy_entities() {
  // agent 가 이미 없으므로 세션 정리를 기다리지 않는다
  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  for (int i = 0; i < 3; ++i) (void)rcl_publisher_fini(&pubs[i], &node);
  (void)rcl_timer_fini(&timer);
  (void)rclc_executor_fini(&executor);
  (void)rcl_node_fini(&node);
  (void)rclc_support_fini(&support);
}

void setup() {
  pinMode(LIGHT_PIN, INPUT); analogReadResolution(12); pinMode(DHT_PIN, INPUT_PULLUP);
  Serial.begin(115200); delay(500);
  Serial.println("[farm] Connecting to WiFi (2.4 GHz required)");
  WiFi.mode(WIFI_STA); WiFi.setAutoReconnect(true); WiFi.begin(FARM_WIFI_SSID, FARM_WIFI_PASSWORD);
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
  Serial.printf("[farm] Agent %s:%d, ROS domain %d\n", FARM_AGENT_IP, FARM_AGENT_PORT, FARM_DOMAIN_ID);
}

void loop() {
  const unsigned long now = millis();
  switch (link_state) {
    case Link::WAITING_AGENT:
      if (now - last_ping_ms >= 1000) {
        last_ping_ms = now;
        if (rmw_uros_ping_agent(200, 1) == RMW_RET_OK) link_state = Link::AGENT_AVAILABLE;
        else if (now - last_wait_log_ms >= 5000) { last_wait_log_ms = now; Serial.println("[farm] Waiting for agent (PC IP, UDP port, same Wi-Fi?)"); }
      }
      break;
    case Link::AGENT_AVAILABLE:
      if (create_entities()) { link_state = Link::CONNECTED; Serial.println("[farm] Connected, sensor publishers started"); }
      else { destroy_entities(); link_state = Link::WAITING_AGENT; Serial.println("[farm] ROS setup failed, retrying"); }
      break;
    case Link::CONNECTED:
      if (now - last_ping_ms >= 1000) {
        last_ping_ms = now;
        if (rmw_uros_ping_agent(200, 3) != RMW_RET_OK) { link_state = Link::DISCONNECTED; break; }
      }
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
      break;
    case Link::DISCONNECTED:
      Serial.println("[farm] Agent lost, reconnecting");
      destroy_entities(); link_state = Link::WAITING_AGENT;
      break;
  }
  delay(10);
}
