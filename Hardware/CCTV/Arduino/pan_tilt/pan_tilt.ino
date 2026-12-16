
#include <Arduino.h>

const int PAN_PIN = 19;
const int TILT_PIN = 18;

const int PWM_FREQ = 50;
const int PWM_RES = 16;

int panAngle = 90;
int tiltAngle = 90;

// Initial test limits
const int MIN_ANGLE = 30;
const int MAX_ANGLE = 150;
const int STEP = 1;

bool enabled = false;

void setServo(int pin, int angle) {
  angle = constrain(angle, MIN_ANGLE, MAX_ANGLE);

  int pulse = map(angle, 0, 180, 1000, 2000);
  uint32_t duty = (uint32_t)pulse * 65536UL / 20000UL;

  ledcWrite(pin, duty);
}

void setup() {
  Serial.begin(115200);

  bool panOK = ledcAttach(PAN_PIN, PWM_FREQ, PWM_RES);
  bool tiltOK = ledcAttach(TILT_PIN, PWM_FREQ, PWM_RES);

  if (!panOK || !tiltOK) {
    Serial.println("PWM setup failed");
    return;
  }

  enabled = true;

  Serial.println("PAN-TILT CAMERA READY");
  Serial.println("W/S : Tilt");
  Serial.println("A/D : Pan");
  Serial.println("C   : Center");
  Serial.println("X   : Disable PWM");
}

void loop() {
  if (!enabled || !Serial.available()) {
    return;
  }

  char cmd = Serial.read();

  switch (cmd) {
    case 'a':
      panAngle -= STEP;
      break;

    case 'd':
      panAngle += STEP;
      break;

    case 'w':
      tiltAngle -= STEP;
      break;

    case 's':
      tiltAngle += STEP;
      break;

    case 'c':
      panAngle = 90;
      tiltAngle = 90;
      break;

    case 'x':
      ledcWrite(PAN_PIN, 0);
      ledcWrite(TILT_PIN, 0);
      Serial.println("PWM disabled");
      return;

    default:
      return;
  }

  panAngle = constrain(panAngle, MIN_ANGLE, MAX_ANGLE);
  tiltAngle = constrain(tiltAngle, MIN_ANGLE, MAX_ANGLE);

  setServo(PAN_PIN, panAngle);
  setServo(TILT_PIN, tiltAngle);

  Serial.print("PAN: ");
  Serial.print(panAngle);
  Serial.print(" | TILT: ");
  Serial.println(tiltAngle);
}
