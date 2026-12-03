// AA 건전지 검사·분류 라인 제어 시뮬레이션 (Wokwi)
// 실제 장비 → 시뮬레이터 대체품
//   TB6600 + 컨베이어 스텝모터 → A4988 + 스텝모터 (STEP/DIR 방식 동일)
//   원점 리밋 스위치          → 슬라이드 스위치 (D7, 눌림 = LOW)
//   집게 서보                 → 서보 (D9)
//   전자석 MOSFET 게이트       → 빨간 LED (D5)
//   부하 10옴 MOSFET 게이트    → 노란 LED (D6)
//   건전지 전압 (A0)          → 왼쪽 가변저항 (1.0~1.6V 근처로 돌려서 시험)
//   INA219 집게 서보 전류      → 오른쪽 가변저항 (A1, 0~300mA로 환산)
#include <Servo.h>

const int PIN_STEP = 3, PIN_DIR = 4, PIN_MAG = 5, PIN_LOAD = 6, PIN_HOME = 7, PIN_GRIP = 9;
const long POS_CAMERA = 200, POS_VOLT = 350;
const int GRIP_OPEN = 90, GRIP_CLOSE = 30;

Servo grip;
long pos = 0;
int cycleNo = 0;

void stepOnce(int dir, int us) {
  digitalWrite(PIN_DIR, dir > 0 ? HIGH : LOW);
  digitalWrite(PIN_STEP, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_STEP, LOW);  delayMicroseconds(us);
  pos += dir;
}

// 사다리꼴 가속: 처음과 끝 40스텝은 천천히, 가운데는 빠르게
void moveTo(long target, int fastUs) {
  long n = abs(target - pos);
  int dir = target > pos ? 1 : -1;
  for (long i = 0; i < n; i++) {
    long edge = min(i, n - 1 - i);
    int us = edge < 40 ? fastUs + (40 - edge) * 40 : fastUs;
    stepOnce(dir, us);
  }
}

// 원점 복귀: 빠르게 원점 근처까지 → 천천히 뒤로 가며 스위치 감지
bool homing() {
  moveTo(30, 600);
  for (int i = 0; i < 400; i++) {
    if (digitalRead(PIN_HOME) == LOW) {
      Serial.print("   원점 스위치 감지 → 위치를 0으로 재설정 (스텝 계산상 위치는 ");
      Serial.print(pos);
      Serial.println("이었음)");
      pos = 0;
      return true;
    }
    stepOnce(-1, 2500);
  }
  return false;
}

int gripCurrent() { return map(analogRead(A1), 0, 1023, 0, 300); }

// 집게 상태: 0 정상, 1 약해짐(전자석 보조), 2 고장(전자석 대체)
int gripMode() {
  int mA = gripCurrent();
  if (mA >= 150) return 0;
  if (mA >= 80) return 1;
  return 2;
}

void pick(const char* where) {
  int m = gripMode();
  const char* name[] = {"집게", "집게 + 전자석 보조", "전자석만 (집게 고장)"};
  Serial.print("   "); Serial.print(where); Serial.print(" 집기: ");
  Serial.print(name[m]); Serial.print("  (집게 서보 전류 ");
  Serial.print(gripCurrent()); Serial.println("mA)");
  if (m >= 1) digitalWrite(PIN_MAG, HIGH);
  if (m <= 1) grip.write(GRIP_CLOSE);
  delay(500);
}

void release() {
  digitalWrite(PIN_MAG, LOW);
  grip.write(GRIP_OPEN);
  delay(400);
}

float measureLoaded() {
  digitalWrite(PIN_LOAD, HIGH);       // 10옴 부하 연결
  delay(1000);                        // 1초 기다린 뒤 측정
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(A0);
  digitalWrite(PIN_LOAD, LOW);
  return (sum / 16.0) * 5.0 / 1023.0;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_STEP, OUTPUT); pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_MAG, OUTPUT);  pinMode(PIN_LOAD, OUTPUT);
  pinMode(PIN_HOME, INPUT_PULLUP);
  grip.attach(PIN_GRIP); grip.write(GRIP_OPEN);
  Serial.println("=== AA 건전지 검사·분류 라인 시작 ===");
  if (!homing()) { Serial.println("!! 원점을 찾지 못함 → 라인 정지"); while (true) {} }
}

void loop() {
  cycleNo++;
  Serial.print("\n[사이클 "); Serial.print(cycleNo); Serial.println("]");
  Serial.print("① 팔레트 "); Serial.print((cycleNo - 1) % 10 + 1); Serial.println("번 칸 → 퍽에 투입 (디팔레타이징)");
  pick("팔레트에서");
  release();

  Serial.println("② 컨베이어 정회전 → 검사 부스 (카메라)");
  moveTo(POS_CAMERA, 1500);
  Serial.println("   YOLO 외관 검사 요청 → (PC 판정 결과를 시리얼로 받는 자리)");
  delay(600);

  Serial.println("③ 전압 측정 위치로 이동");
  moveTo(POS_VOLT, 1500);
  float v = measureLoaded();
  const char* grade = v >= 1.5 ? "A등급 → AGV" : (v >= 1.3 ? "B등급함" : "불량함");
  Serial.print("   부하 전압 "); Serial.print(v, 2); Serial.print("V → "); Serial.println(grade);

  Serial.println("④ 컨베이어 역회전 (빠르게) → 원점 복귀");
  if (!homing()) { Serial.println("!! 원점 스위치 응답 없음 → 라인 정지, 점검 필요"); while (true) {} }

  Serial.print("⑤ 같은 로봇팔로 분류 → "); Serial.println(grade);
  pick("퍽에서");
  release();
  delay(800);
}
