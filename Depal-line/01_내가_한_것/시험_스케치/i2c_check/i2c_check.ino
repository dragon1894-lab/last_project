// i2c_check v2 — I2C 장치 찾기 (2초마다 반복)
// ADS1115 = 0x48 / INA219 = 0x40
// 연결: VCC(VDD)→5V, GND→GND, SDA→20, SCL→21 (ADS 는 ADDR→GND 도)
#include <Wire.h>

bool found(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);
  Serial.println("=== I2C 점검 시작 ===");
}

void loop() {
  bool ads = found(0x48);
  bool ina = found(0x40);
  int others = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (a == 0x48 || a == 0x40) continue;
    if (found(a)) {
      Serial.print("  다른 주소에서 찾음 0x"); if (a < 16) Serial.print('0'); Serial.println(a, HEX);
      others++;
    }
  }

  Serial.print("ADS1115 (0x48) : "); Serial.println(ads ? "OK" : "없음");
  Serial.print("INA219  (0x40) : "); Serial.println(ina ? "OK" : "없음");

  if (!ads && !ina && others == 0) {
    Serial.println("→ 아무것도 안 잡힘. 꽂힌 모듈의 VCC·GND·SDA·SCL 확인");
  }
  if (Wire.getWireTimeoutFlag()) {
    Serial.println("→ 버스 멈춤(타임아웃) 발생: SDA/SCL 이 GND 에 붙었거나 바뀌었을 수 있음");
    Wire.clearWireTimeoutFlag();
  }
  Serial.println("---");
  delay(2000);
}
