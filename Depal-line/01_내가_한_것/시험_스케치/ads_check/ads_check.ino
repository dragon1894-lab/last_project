// ads_check — ADS1115 만 따로 확인 (1초마다 반복)
// 연결: ADS VDD→5V, GND→GND, SCL→21, SDA→20, ADDR→GND(0x48)
// 확인: 1) ADS 를 찾는지  2) 전압을 읽는지 (측정 헤드에 건전지를 대면 A0-A1 이 1.5V 근처)
#include <Wire.h>

uint8_t adsAddr = 0;

bool found(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }

float readCfg(uint16_t cfg) {   // 단발 변환, ±2.048V
  Wire.beginTransmission(adsAddr);
  Wire.write(0x01); Wire.write(cfg >> 8); Wire.write(cfg & 0xFF);
  Wire.endTransmission();
  delay(9);
  Wire.beginTransmission(adsAddr); Wire.write(0x00); Wire.endTransmission();
  Wire.requestFrom(adsAddr, (uint8_t)2);
  int16_t raw = (Wire.read() << 8) | Wire.read();
  return raw * 2.048 / 32768.0;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  delay(300);
  Serial.println("ADS1115 점검 시작 (INA219 선은 빼 두세요)");
}

void loop() {
  adsAddr = 0;
  for (uint8_t a = 0x48; a <= 0x4B; a++) if (found(a)) { adsAddr = a; break; }

  Serial.print("[A3 → ADS VDD 줄에 꽂았을 때 5V 근처여야 함] A3 = ");
  Serial.print(analogRead(A3) * 5.0 / 1023, 2); Serial.println(" V");
  if (!adsAddr) {
    Serial.println("ADS1115 못 찾음 (0x48~0x4B 다 없음) → VDD 5V / GND / SDA 20 / SCL 21 확인, 다 맞으면 ADS 고장");
  } else {
    Serial.print("ADS1115 찾음 0x"); Serial.print(adsAddr, HEX);
    if (adsAddr != 0x48) Serial.print(" ← 0x48 이 아님: ADDR 핀을 GND 에 꽂으세요");
    Serial.println();
    Serial.print("   A0-A1 "); Serial.print(readCfg(0x8583), 4);
    Serial.print(" V   A0-GND "); Serial.print(readCfg(0xC583), 4);
    Serial.print(" V   A1-GND "); Serial.print(readCfg(0xD583), 4);
    Serial.println(" V");
  }
  delay(1000);
}
