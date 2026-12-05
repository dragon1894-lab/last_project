/*
  belt_light_test — 컨베이어 + 조명만 (밝기·속도 조절)
  핀 (Mega)
    컨베이어: TB6600 PUL- 52, DIR- 50 (PUL+·DIR+ 는 5V) / 릴레이 S 48 / 비상정지 버튼(NC) 46
    조명: 네오픽셀 24구 DIN D8
  기본 방향: 역방향 (BELT_REVERSE = true, v8 과 같음)

  시리얼 모니터 115200 / 새 줄
    1 / 0       벨트 켜기 / 끄기
    bs100       벨트 속도 (펄스 반주기 us, 30~5000, 클수록 느림, 기본 100)
    bs+20 / bs-20  조금 느리게 / 조금 빠르게
    f / b       방향 정방향 / 역방향 (돌고 있으면 멈췄다가 바꿈)
    l100        조명 밝기 (0~255, 기본 100)
    l+20 / l-20 조금 밝게 / 조금 어둡게
    lon / loff  조명 켜기 / 끄기
    i           상태 보기
  비상정지 버튼을 누르면 벨트 바로 멈춤, 버튼을 풀어도 다시 1 을 보내야 돎
*/
#include <Adafruit_NeoPixel.h>

// ── 컨베이어 ──
const byte STEP_PIN = 52;               // TB6600 PUL-
const byte DIR_PIN = 50;                // TB6600 DIR-
const byte RELAY_PIN = 48;              // 릴레이 S (드라이버 전원)
const byte BUTTON_PIN = 46;             // 비상정지 NC (평소 LOW, 누르면 HIGH)
const bool BELT_REVERSE = true;         // 기본 방향: 역방향
unsigned long beltUs = 100;             // 목표 속도 = 펄스 반주기 us (클수록 느림)
const unsigned long START_INTERVAL_US = 2000;   // 출발 속도
const unsigned long RAMP_MS = 800;              // 출발 → 목표 속도까지
const unsigned long DRIVER_STARTUP_MS = 300;    // 릴레이 켜고 드라이버 깰 때까지
const unsigned long BELT_MIN_US = 30, BELT_MAX_US = 5000;

// ── 조명 ──
const byte LED_PIN = 8;                 // 네오픽셀 DIN
const uint16_t LED_COUNT = 24;
uint8_t lightLevel = 100;               // 0~255
bool lightOn = true;
Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

volatile bool stepping = false;
bool beltRun = false, motorOn = false, estop = false, reverse = BELT_REVERSE;
unsigned long relayStartedAt = 0;

// ───────── 컨베이어 (Timer3 인터럽트로 펄스) ─────────
ISR(TIMER3_COMPA_vect) {
  if (stepping) digitalWrite(STEP_PIN, !digitalRead(STEP_PIN));
}

void setStepInterval(unsigned long us) {        // 타이머 1틱 = 0.5us
  unsigned int top = (unsigned int)(us * 2 - 1);
  noInterrupts(); OCR3A = top; if (TCNT3 > top) TCNT3 = 0; interrupts();
}

void timerInit() {
  noInterrupts();
  TCCR3A = 0; TCCR3B = 0; TCNT3 = 0;
  OCR3A = START_INTERVAL_US * 2 - 1;
  TCCR3B |= (1 << WGM32) | (1 << CS31);         // CTC, 8분주
  TIMSK3 |= (1 << OCIE3A);
  interrupts();
}

void setDir(bool rev) { reverse = rev; digitalWrite(DIR_PIN, rev ? LOW : HIGH); }

void motorStop() {
  stepping = false;
  motorOn = false;
  digitalWrite(STEP_PIN, HIGH);
  digitalWrite(RELAY_PIN, LOW);
}

void driveBelt() {
  if (!beltRun || estop) { if (motorOn) motorStop(); return; }
  unsigned long now = millis();
  if (!motorOn) {
    digitalWrite(RELAY_PIN, HIGH);
    relayStartedAt = now;
    motorOn = true;
    setStepInterval(START_INTERVAL_US);
    return;
  }
  unsigned long t = now - relayStartedAt;
  if (t < DRIVER_STARTUP_MS) return;
  t -= DRIVER_STARTUP_MS;
  stepping = true;
  unsigned long us = (t >= RAMP_MS || beltUs >= START_INTERVAL_US) ? beltUs
                   : START_INTERVAL_US - (START_INTERVAL_US - beltUs) * t / RAMP_MS;
  static unsigned long lastUs = 0;
  if (us != lastUs) { lastUs = us; setStepInterval(us); }
}

void checkEstop() {
  static bool last = false;
  bool pressed = digitalRead(BUTTON_PIN) == HIGH;
  if (pressed == last) return;
  last = pressed;
  if (pressed) { estop = true; beltRun = false; motorStop(); Serial.println("비상정지! 벨트 멈춤"); }
  else { estop = false; Serial.println("비상정지 풀림 — 1 을 보내면 다시 돎"); }
}

// ───────── 조명 ─────────
void applyLight() {
  strip.setBrightness(lightOn ? lightLevel : 0);
  strip.fill(strip.Color(255, 255, 255));
  strip.show();
}

// ───────── 명령 ─────────
bool isNumber(const String& s) {
  if (s.length() == 0) return false;
  for (unsigned int k = 0; k < s.length(); k++) if (!isDigit(s[k])) return false;
  return true;
}

void printStatus() {
  Serial.print("벨트 "); Serial.print(beltRun ? "켜짐" : "꺼짐");
  Serial.print(" / 속도 "); Serial.print(beltUs); Serial.print("us");
  Serial.print(" / 방향 "); Serial.print(reverse ? "역방향(b)" : "정방향(f)");
  Serial.print(estop ? " / 비상정지 중" : "");
  Serial.print("   조명 "); Serial.print(lightOn ? "켜짐" : "꺼짐");
  Serial.print(" / 밝기 "); Serial.println(lightLevel);
}

void handle(const String& cmd) {
  if (cmd == "1") {
    if (estop) { Serial.println("비상정지 버튼부터 풀어 주세요"); return; }
    beltRun = true; Serial.println("벨트 켜짐"); return;
  }
  if (cmd == "0") { beltRun = false; Serial.println("벨트 꺼짐"); return; }
  if (cmd == "f" || cmd == "b") {
    bool was = beltRun;
    beltRun = false; motorStop(); delay(100);             // 멈췄다가 방향 바꿈
    setDir(cmd == "b");
    beltRun = was && !estop;
    Serial.println(cmd == "b" ? "방향: 역방향" : "방향: 정방향");
    return;
  }
  if (cmd == "i") { printStatus(); return; }
  if (cmd == "lon")  { lightOn = true;  applyLight(); Serial.println("조명 켜짐"); return; }
  if (cmd == "loff") { lightOn = false; applyLight(); Serial.println("조명 꺼짐"); return; }

  if (cmd.startsWith("bs")) {
    String v = cmd.substring(2);
    long val;
    if (v.length() > 1 && (v[0] == '+' || v[0] == '-') && isNumber(v.substring(1)))
      val = (long)beltUs + (v[0] == '+' ? 1 : -1) * v.substring(1).toInt();
    else if (isNumber(v)) val = v.toInt();
    else { Serial.println("예: bs100 / bs+20 / bs-20"); return; }
    beltUs = constrain(val, (long)BELT_MIN_US, (long)BELT_MAX_US);
    Serial.print("벨트 속도 "); Serial.print(beltUs); Serial.println("us (클수록 느림)");
    return;
  }

  if (cmd[0] == 'l') {
    String v = cmd.substring(1);
    long val;
    if (v.length() > 1 && (v[0] == '+' || v[0] == '-') && isNumber(v.substring(1)))
      val = (long)lightLevel + (v[0] == '+' ? 1 : -1) * v.substring(1).toInt();
    else if (isNumber(v)) val = v.toInt();
    else { Serial.println("예: l100 / l+20 / l-20 / lon / loff"); return; }
    lightLevel = constrain(val, 0L, 255L);
    lightOn = true;
    applyLight();
    Serial.print("조명 밝기 "); Serial.println(lightLevel);
    return;
  }
  Serial.println("모르는 명령 (i 로 상태, 맨 위 주석에 명령 목록)");
}

void setup() {
  Serial.begin(115200);
  digitalWrite(STEP_PIN, HIGH); pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT); setDir(BELT_REVERSE);
  digitalWrite(RELAY_PIN, LOW); pinMode(RELAY_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  timerInit();
  strip.begin();
  applyLight();
  Serial.println("컨베이어 + 조명 준비 — 벨트 꺼짐(역방향, 100us), 조명 밝기 100");
  Serial.println("명령: 1/0 벨트 / bs100 bs+20 bs-20 / f b 방향 / l100 l+20 l-20 lon loff 조명 / i 상태");
}

void loop() {
  checkEstop();
  driveBelt();
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;
  handle(cmd);
}
