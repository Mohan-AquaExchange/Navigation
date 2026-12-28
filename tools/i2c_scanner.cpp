// I2C scanner. Lists every device on SDA 21, SCL 22. The BNO085 should be at 0x4A or 0x4B.
// Run: pio run -e i2c_scanner -t upload -t monitor
#include <Arduino.h>
#include <Wire.h>

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22, 100000);
}

void loop() {
  int found = 0;
  Serial.println("\nScanning I2C (SDA 21, SCL 22)...");
  for (uint8_t address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      Serial.printf("Found device at 0x%02X%s\n", address, address == 0x4A || address == 0x4B ? " (BNO085)" : "");
      found++;
    }
  }
  if (!found) Serial.println("No I2C devices found");
  delay(3000);
}
