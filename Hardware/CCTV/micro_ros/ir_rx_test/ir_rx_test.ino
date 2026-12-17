#include <Arduino.h>
#include <IRremote.hpp>

#define IR_RECEIVE_PIN 27

void setup() {
    Serial.begin(115200);
    IrReceiver.begin(IR_RECEIVE_PIN, false);
    Serial.println("IR RECEIVER READY");
}

void loop() {
    if (IrReceiver.decode()) {
        IrReceiver.printIRResultShort(&Serial);

        Serial.print("BUTTON CODE: 0x");
        Serial.println(
            IrReceiver.decodedIRData.command, HEX
        );

        IrReceiver.resume();
    }

    delay(1);
}
