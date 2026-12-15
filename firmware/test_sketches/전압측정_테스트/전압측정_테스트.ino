// 전압 측정 회로 단독 시험
// AA 홀더 + ADS1115 + IRLZ44N + 3.3Ω 부하
//
// 필요한 라이브러리: Adafruit ADS1X15 (라이브러리 매니저에서 "ADS1X15" 검색)
// 시리얼 모니터: 115200, "새 줄" 아무거나
//   m : 한 번 측정 (무부하 → 부하 → 계산)
//   v : 전압계 모드 켜기/끄기 (부하 없이 0.5초마다 전압만 표시, 멀티미터와 비교용)
//
// 배선 (Uno/Nano 기준, Mega는 SDA 20, SCL 21)
//   ADS1115 VDD→5V, GND→GND, SCL→A5, SDA→A4, ADDR→GND
//   홀더 + 단자 → 10kΩ → ADS A0      (가는 감지선)
//   홀더 − 단자 → 10kΩ → ADS A1      (가는 감지선)
//   홀더 + 단자 → 3.3Ω → IRLZ44N D(가운데)   (굵은 부하선)
//   IRLZ44N S(오른쪽) → GND,  G(왼쪽) → D9,  G와 GND 사이 10kΩ
//   홀더 − 단자 → GND                         (굵은 부하선)

#include <Wire.h>
#include <Adafruit_ADS1X15.h>

Adafruit_ADS1115 ads;

const int   LOAD_PIN       = 9;      // IRLZ44N 게이트
const float R_LOAD         = 3.30;   // 멀티미터로 잰 3.3Ω 값으로 바꾸기 (예: 3.27)
const int   N_AVG          = 16;     // 평균 낼 측정 횟수 (128SPS라 약 0.13초)
const unsigned long SETTLE_MS = 300; // 부하를 켜고 전압이 안정될 때까지 기다리는 시간

// 등급 기준 (임시값. 새것·쓰던 것 데이터를 모은 뒤 고칠 것)
const float A_VOPEN = 1.50, A_RI = 0.35;
const float B_VOPEN = 1.30, B_RI = 1.00;

bool voltMode = false;
int  count = 0;

// A0 - A1 차동 측정: 홀더 단자 바로 옆 전압을 읽어 GND 배선의 전압 강하가 섞이지 않음
float readVolt() {
  float sum = 0;
  for (int i = 0; i < N_AVG; i++) sum += ads.computeVolts(ads.readADC_Differential_0_1());
  return sum / N_AVG;
}

const char* grade(float vOpen, float ri) {
  if (vOpen >= A_VOPEN && ri <= A_RI) return "A";
  if (vOpen >= B_VOPEN && ri <= B_RI) return "B";
  return "불량";
}

void measure() {
  digitalWrite(LOAD_PIN, LOW);
  delay(50);
  float vOpen = readVolt();

  if (vOpen < -0.05) { Serial.println(F("극성 반대 (+/− 바뀜): 부하를 켜지 않음")); return; }
  if (vOpen <  0.30) { Serial.println(F("건전지 없음 또는 접촉 불량")); return; }

  unsigned long t0 = millis();
  digitalWrite(LOAD_PIN, HIGH);
  delay(SETTLE_MS);
  float vLoad = readVolt();
  digitalWrite(LOAD_PIN, LOW);
  unsigned long onMs = millis() - t0;

  float amp = vLoad / R_LOAD;
  float ri  = (vOpen - vLoad) / amp;
  count++;

  // CSV: 번호,무부하V,부하V,전류mA,내부저항Ω,부하시간ms,등급
  Serial.print(count);            Serial.print(',');
  Serial.print(vOpen, 4);         Serial.print(',');
  Serial.print(vLoad, 4);         Serial.print(',');
  Serial.print(amp * 1000, 0);    Serial.print(',');
  Serial.print(ri, 3);            Serial.print(',');
  Serial.print(onMs);             Serial.print(',');
  Serial.println(grade(vOpen, ri));
}

void setup() {
  pinMode(LOAD_PIN, OUTPUT);
  digitalWrite(LOAD_PIN, LOW);      // 시작하자마자 부하 끔
  Serial.begin(115200);

  if (!ads.begin()) {
    Serial.println(F("ADS1115를 찾지 못함: VDD 5V, GND, SDA A4, SCL A5, ADDR→GND 확인"));
    while (1) {}
  }
  ads.setGain(GAIN_TWO);            // ±2.048V 범위, 0.0625mV 단위 (AA 1.6V까지 충분)

  Serial.println(F("준비됨. m = 측정, v = 전압계 모드"));
  Serial.println(F("번호,무부하V,부하V,전류mA,내부저항옴,부하시간ms,등급"));
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'm' || c == 'M') { voltMode = false; measure(); }
    if (c == 'v' || c == 'V') { voltMode = !voltMode; Serial.println(voltMode ? F("전압계 모드 켬") : F("전압계 모드 끔")); }
  }
  if (voltMode) {
    Serial.print(F("V = ")); Serial.println(readVolt(), 4);
    delay(500);
  }
}
