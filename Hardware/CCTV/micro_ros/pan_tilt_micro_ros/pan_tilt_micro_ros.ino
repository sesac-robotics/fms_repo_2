#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/u_int32.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <esp_arduino_version.h>

// Original electrical envelope: 30..150; PAN extended to 20, 1000..2000 us, 50 Hz / 16 bits.
// Operational limits moved into MCU as well as Python.
constexpr int PAN_PIN=19, TILT_PIN=18, STEP=1;
constexpr int PIR_PIN = 26;
constexpr uint32_t PIR_WARMUP_MS = 60000, PIR_PUBLISH_MS = 200;
constexpr int PAN_MIN=10, PAN_MAX=150, TILT_MIN=60, TILT_MAX=165;
constexpr uint32_t WATCHDOG_MS=2000, MOVE_MS=100;
constexpr int PAN_DEFAULT=10, TILT_DEFAULT=130;
int pan=PAN_DEFAULT, tilt=TILT_DEFAULT, reason=0;
bool enabled=false, ready=false;
uint32_t lastCommand=0, lastMove=0, ack=0;
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_publisher_t publisher;
rcl_publisher_t pirPublisher;
rcl_subscription_t subscriber;
rclc_executor_t executor;
std_msgs__msg__UInt32 command;
std_msgs__msg__Int32MultiArray status;
int32_t statusData[5];
uint32_t pirStartedAt;

void pwm(int pin, int angle) {
  int pulse=map(constrain(angle,pin==PAN_PIN ? 10 : 30,pin==PAN_PIN ? 150 : 165),0,180,1000,2000);
  uint32_t duty=(uint32_t)pulse*65536UL/20000UL;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin,duty);
#else
  ledcWrite(pin==PAN_PIN?0:1,duty);
#endif
}
void disablePWM(int why) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PAN_PIN,0); ledcWrite(TILT_PIN,0);
#else
  ledcWrite(0,0); ledcWrite(1,0);
#endif
  enabled=false; reason=why;
}
void publishStatus() {
  statusData[0]=ack; statusData[1]=pan; statusData[2]=tilt;
  statusData[3]=enabled; statusData[4]=reason;
  rcl_ret_t result=rcl_publish(&publisher,&status,NULL);
  (void)result;
}
void receive(const void *msg) {
  uint32_t value=((const std_msgs__msg__UInt32*)msg)->data;
  ack=value>>8;
  char key=value & 255;
  uint32_t now=millis();
  if (key=='x') { disablePWM(1); publishStatus(); return; }
  if (key=='h') { if(enabled) lastCommand=now; publishStatus(); return; }
  if (key!='c' && key!='a' && key!='d' && key!='w' && key!='s' && key!='A' && key!='D' && key!='W' && key!='S') {
    reason=5; publishStatus(); return;
  }
  if (key=='c') {
    pan=PAN_DEFAULT; tilt=TILT_DEFAULT; enabled=true; reason=0;
  } else {
    if (!enabled) { reason=3; publishStatus(); return; }
    if ((uint32_t)(now-lastMove)<MOVE_MS) { reason=4; publishStatus(); return; }
    if(key=='A') pan-=3;
    if(key=='D') pan+=3;
    if(key=='W') tilt-=3;
    if(key=='S') tilt+=3;
    if(key=='a') pan-=STEP; // verified physical right
    if(key=='d') pan+=STEP; // verified physical left
    if(key=='w') tilt-=STEP;
    if(key=='s') tilt+=STEP;
    pan=constrain(pan,PAN_MIN,PAN_MAX);
    tilt=constrain(tilt,TILT_MIN,TILT_MAX);
    reason=0;
  }
  lastMove=lastCommand=now;
  pwm(PAN_PIN,pan); pwm(TILT_PIN,tilt);
  publishStatus();
}
void fatal() { disablePWM(6); delay(100); ESP.restart(); }
#define CHECK(call) if ((call)!=RCL_RET_OK) { fatal(); return; }
void setup() {
  pinMode(PIR_PIN, INPUT_PULLDOWN);
  pirStartedAt = millis();
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if(!ledcAttach(PAN_PIN,50,16) || !ledcAttach(TILT_PIN,50,16)) { while(true) delay(1000); }
#else
  ledcSetup(0,50,16); ledcSetup(1,50,16);
  ledcAttachPin(PAN_PIN,0); ledcAttachPin(TILT_PIN,1);
#endif
  disablePWM(0);
  // This transport initializes Serial at 115200; never print text on this UART.
  set_microros_transports();
  while(rmw_uros_ping_agent(100,1)!=RMW_RET_OK) delay(100);
  allocator=rcl_get_default_allocator();
  CHECK(rclc_support_init(&support,0,NULL,&allocator));
  CHECK(rclc_node_init_default(&node,"cctv_pan_tilt","",&support));
  CHECK(rclc_publisher_init_default(&publisher,&node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs,msg,Int32MultiArray),"/cctv/pan_tilt/status"));
  CHECK(rclc_publisher_init_best_effort(&pirPublisher, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/cctv/pir/motion"));
  rmw_qos_profile_t qos=rmw_qos_profile_default;
  qos.depth=1;
  CHECK(rclc_subscription_init(&subscriber,&node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs,msg,UInt32),"/cctv/pan_tilt/command",&qos));
  status.data.data=statusData; status.data.size=5; status.data.capacity=5;
  CHECK(rclc_executor_init(&executor,&support.context,1,&allocator));
  CHECK(rclc_executor_add_subscription(&executor,&subscriber,&command,&receive,ON_NEW_DATA));
  ready=true;
}
void loop() {
  if(!ready) return;
  if(enabled && (uint32_t)(millis()-lastCommand)>WATCHDOG_MS) disablePWM(2);
  rclc_executor_spin_some(&executor,RCL_MS_TO_NS(10));
  static uint32_t lastStatus=0, lastPing=0;
  if((uint32_t)(millis()-lastStatus)>=100) { publishStatus(); lastStatus=millis(); }
  static bool pirReady = false;
  static uint32_t lastPir = 0;
  const uint32_t now = millis();
  pirReady = pirReady || now - pirStartedAt >= PIR_WARMUP_MS;
  if (pirReady && now - lastPir >= PIR_PUBLISH_MS) {
    std_msgs__msg__Bool motion;
    motion.data = digitalRead(PIR_PIN) == HIGH;
    const rcl_ret_t result = rcl_publish(&pirPublisher, &motion, NULL);
    (void)result;
    lastPir = now;
  }
  if((uint32_t)(millis()-lastPing)>=500) {
    lastPing=millis();
    if(rmw_uros_ping_agent(50,1)!=RMW_RET_OK) fatal();
  }
}
