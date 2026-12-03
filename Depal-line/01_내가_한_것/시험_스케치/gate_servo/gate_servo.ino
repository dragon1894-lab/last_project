// gate_servo — 재분류 서보(게이트)만 제어 (Mega, 신호선 D7)
// 시리얼 115200 / New Line
//   90      → 90도로 천천히 이동 (0~180)
//   +  / -  → 5도씩 / +10 -10 처럼 숫자도 가능
//   h       → 기본 0도로
//   i       → 현재 각도 보기
// 움직인 뒤 0.4초 지나면 신호를 끊어서 떨림(지터)을 줄임
#include <Servo.h>

const byte GATE_PIN = 7;
const int GATE_HOME = 0;          // 기본 각도 (11-25: 5도 → 0도)
const int STEP_MS = 10;           // 1도 움직이는 간격 (클수록 천천히)
const unsigned long RELEASE_MS = 400;

Servo gate;
int cur = GATE_HOME;
unsigned long movedAt = 0;
bool attached = false;

void printNow() { Serial.print("현재 g"); Serial.println(cur); }

void moveTo(int target) {
  target = constrain(target, 0, 180);
  if (!attached) { gate.attach(GATE_PIN); attached = true; }
  int dir = target > cur ? 1 : -1;
  while (cur != target) {
    cur += dir;
    gate.write(cur);
    delay(STEP_MS);
  }
  gate.write(cur);
  movedAt = millis();
  printNow();
}

bool isNum(const String& s) {
  if (s.length() == 0) return false;
  for (unsigned i = 0; i < s.length(); i++) if (!isDigit(s[i])) return false;
  return true;
}

void setup() {
  Serial.begin(115200);
  gate.attach(GATE_PIN); attached = true;
  gate.write(cur);
  movedAt = millis();
  Serial.println("재분류 서보 (D7) — 숫자=각도, +/- 5도, +10/-10, h=기본 0도, i=현재");
  printNow();
}

void loop() {
  if (attached && millis() - movedAt > RELEASE_MS) { gate.detach(); attached = false; }

  if (!Serial.available()) return;
  String c = Serial.readStringUntil('\n');
  c.trim();
  if (c.length() == 0) return;

  if (c == "i") { printNow(); return; }
  if (c == "h") { moveTo(GATE_HOME); return; }
  if (c == "+") { moveTo(cur + 5); return; }
  if (c == "-") { moveTo(cur - 5); return; }
  if ((c[0] == '+' || c[0] == '-') && isNum(c.substring(1))) {
    moveTo(cur + (c[0] == '+' ? 1 : -1) * c.substring(1).toInt());
    return;
  }
  if (isNum(c)) { moveTo(c.toInt()); return; }
  Serial.println("모르는 명령 — 숫자(0~180), +, -, +10, -10, h, i");
}
