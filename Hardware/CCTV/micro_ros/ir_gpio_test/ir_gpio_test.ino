#include <Arduino.h>

#define IR_PIN 27

volatile uint32_t pulses = 0;

void IRAM_ATTR onPulse() {
    pulses++;
}

void setup() {
    Serial.begin(115200);
    pinMode(IR_PIN, INPUT_PULLUP);

    attachInterrupt(
        digitalPinToInterrupt(IR_PIN),
        onPulse,
        FALLING
    );

    Serial.println("IR GPIO TEST START");
}

void loop() {
    static uint32_t previous = 0;
    uint32_t current = pulses;

    Serial.print("GPIO27: ");
    Serial.print(digitalRead(IR_PIN));

    Serial.print(" | PULSES: ");
    Serial.println(current - previous);

    previous = current;
    delay(1000);
}
