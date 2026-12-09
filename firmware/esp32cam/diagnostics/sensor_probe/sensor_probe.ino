// Standalone probe for AI-Thinker camera wiring, Arduino-ESP32 3.3.5.
// No Wi-Fi, streaming, or camera driver: inspect the SCCB bus directly.
#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t cameraPwdn = 32;
constexpr uint8_t cameraXclk = 0;
constexpr uint8_t cameraSda = 26;
constexpr uint8_t cameraScl = 27;

int readRegister(uint8_t address, uint8_t reg) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(true) != 0) return -1;
  if (Wire.requestFrom(address, static_cast<uint8_t>(1)) != 1) return -1;
  return Wire.read();
}

void probe(uint32_t frequency) {
  Serial.printf("\nPROBE XCLK=%lu SDA=%u SCL=%u PWDN=%u\n",
                static_cast<unsigned long>(frequency), cameraSda, cameraScl, cameraPwdn);
  pinMode(cameraPwdn, OUTPUT);
  digitalWrite(cameraPwdn, HIGH);
  delay(100);
  if (!ledcAttachChannel(cameraXclk, frequency, 1, 0)) {
    Serial.println("ERROR: could not configure XCLK");
    return;
  }
  ledcWrite(cameraXclk, 1);
  digitalWrite(cameraPwdn, LOW);
  delay(100);
  Serial.printf("XCLK configured=%lu Hz (software report, not physical measurement)\n",
                static_cast<unsigned long>(ledcReadFreq(cameraXclk)));
  if (!Wire.begin(cameraSda, cameraScl, 100000)) {
    Serial.println("ERROR: could not initialize SCCB controller");
    ledcDetach(cameraXclk);
    return;
  }
  Wire.setTimeOut(25);
  Serial.printf("Bus idle: SDA=%d SCL=%d\n", digitalRead(cameraSda), digitalRead(cameraScl));
  int found = 0;
  for (uint8_t address = 8; address < 0x78; ++address) {
    Wire.beginTransmission(address);
    uint8_t result = Wire.endTransmission(true);
    if (result != 0) continue;
    ++found;
    Serial.printf("ACK address=0x%02X\n", address);
    if (address == 0x30) {
      // OV2640: bank 1 contains the sensor identification registers.
      Wire.beginTransmission(address);
      Wire.write(0xFF);
      Wire.write(0x01);
      uint8_t bankResult = Wire.endTransmission(true);
      int pid = readRegister(address, 0x0A);
      int ver = readRegister(address, 0x0B);
      int midh = readRegister(address, 0x1C);
      int midl = readRegister(address, 0x1D);
      Serial.printf("OV2640 bank_result=%u PID=0x%X VER=0x%X MIDH=0x%X MIDL=0x%X (-1 means read failure)\n",
                    bankResult, pid, ver, midh, midl);
      if (bankResult == 0 && pid == 0x26) Serial.println("OV2640 identification confirmed");
    }
  }
  Serial.printf("ACK count=%d\n", found);
  Wire.end();
  digitalWrite(cameraPwdn, HIGH);
  ledcDetach(cameraXclk);
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\nSENSOR_PROBE AI_THINKER v1 - no Wi-Fi");
  Serial.printf("Chip=%s revision=%u flash=%lu PSRAM=%lu\n", ESP.getChipModel(),
                ESP.getChipRevision(), static_cast<unsigned long>(ESP.getFlashChipSize()),
                static_cast<unsigned long>(ESP.getPsramSize()));
  probe(20000000);
  probe(10000000);
  Serial.println("SENSOR_PROBE complete; camera in power-down. Restore normal firmware after diagnosis.");
}

void loop() { delay(1000); }
