// ESP32 Dev Module: DHT11 DATA -> GPIO 4; CdS divider output -> GPIO 34.
// Serial Monitor: 115200 baud. CdS is a raw 12-bit ADC value, not lux.
constexpr int DHT_PIN = 4;
constexpr int LIGHT_PIN = 34;

bool readDht11(float &temperature, float &humidity) {
  uint8_t data[5] = {};
  pinMode(DHT_PIN, OUTPUT);
  digitalWrite(DHT_PIN, LOW);
  delay(20);
  digitalWrite(DHT_PIN, HIGH);
  delayMicroseconds(30);
  pinMode(DHT_PIN, INPUT_PULLUP);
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

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  pinMode(LIGHT_PIN, INPUT);
  pinMode(DHT_PIN, INPUT_PULLUP);
  delay(1000);
  Serial.println("Farmmate sensor check: DHT11 GPIO4, CdS GPIO34");
}

void loop() {
  float temperature = 0, humidity = 0;
  if (readDht11(temperature, humidity)) {
    Serial.printf("Temperature: %.1f C | Humidity: %.1f %%", temperature, humidity);
  } else {
    Serial.print("DHT11: read failed (check wiring and sensor model)");
  }
  Serial.printf(" | Light ADC: %d / 4095 (raw)\n", analogRead(LIGHT_PIN));
  delay(2500);
}
