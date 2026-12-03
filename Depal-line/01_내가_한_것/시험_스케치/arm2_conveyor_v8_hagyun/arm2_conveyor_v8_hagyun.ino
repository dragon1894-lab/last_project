/*
  arm2_conveyor_v8_hagyun.ino — 라인 Mega 통합 스케치 (arm2_conveyor_v8.ino + 하균 실측 핀·값)
  =========================================================================
  컨베이어 + 비상정지 + 조명 + 측정 스테이션 + 재분류 게이트 + 로봇팔 2 를 Mega 하나로.

    서버 ──MQTT(cmd/mega)──▶ mega_relay.py ──USB 시리얼(115200)──▶ [이 스케치 / Mega]

  v8 → v8_hagyun 에서 바뀐 것 (시리얼 JSON 형식·명령·알림은 v8 그대로)
    - 컨베이어 핀: PUL- 22→52, DIR- 24→50, 릴레이 26→48, 비상정지 28→46 (실제 배선)
    - 실린더 IN2: 25 → 22 (컨베이어가 52로 옮겨서 더 이상 안 겹침, 측정 시험 배선 그대로)
    - 벨트 타이머 계산 고침: 예전 코드는 설정값의 절반 주기로 돌았음 (2배 빠름)
      → 이제 BELT_US 가 실제 반주기(us). 실측에서 쓴 값 100
    - 벨트 기본 방향: 역방향 (DIR LOW)
    - 퍽 센서 기준: IR_ON 200 / IR_OFF 250 (벨트에 단 자리에서 잰 값)
    - 비상정지 버튼: 누르는 순간 실린더·부하도 바로 끔. 비상정지 중에는 헤드를 다시 올리지 않음
    - POS_MS: 센서 감지 후 벨트를 조금 더 보내 헤드 밑 중앙에 맞춤 (기본 0)
    - 손 명령 추가: bs100 (벨트 속도), dir f / dir b (방향)

  핀 (Mega)
    로봇팔 2 서보: 바닥 4, 어깨 5, 팔꿈치 6, 손목 12 / 전자석 L298N IN3 10, IN4 11 (안 씀)
    컨베이어: TB6600 PUL- 52, DIR- 50 / 릴레이 S 48 / 비상정지 버튼(NC) 46 / 네오픽셀 DIN 30
    재분류 서보: 7 / LED D8
    비상정지 부저: D32 (I/O), VCC 5V, GND
    측정: ADS1115 SDA 20, SCL 21 / 부하 MOSFET(IRLZ44N) 게이트 9 / 퍽 센서 TCRT5000 AO A2
          실린더 L298N IN1 23, IN2 22

  손 명령 (중계를 끄고, 시리얼 모니터 115200 / 새 줄)
    belt 1 / belt 0       벨트          bs100  벨트 속도(30~5000, 클수록 느림)   dir f / dir b  방향
    gate 1 / gate 0 / dv90   재분류 게이트
    v  전압   w  전압·센서 3초   m  측정만   a  내림→측정→올림 1회
    d / u  실린더 내림·올림 0.5초   h  실린더 끝까지 올림
    b90 s60 e120 w140 / b+5   팔 2 관절     save 이름 / go 이름 / list / p / sort AGV
*/
#include <Adafruit_NeoPixel.h>
#include <Servo.h>
#include <EEPROM.h>
#include <Wire.h>

// ===================== 설정값 =====================
const long BAUD = 115200;               // mega_relay.py의 BAUD와 같게
#define ARM_ENABLED 1                   // 0이면 팔 2를 안 움직이고 시간만 기다림
#define MAG_ENABLED 0                   // 전자석 달면 1
#define DIVERT_ENABLED 1                // 0이면 게이트 서보 안 움직임
#define ENV_FAKE 0                      // 환경 센서는 우노가 보냄 → 0
const unsigned long HB_MS = 1000;
const unsigned long ENV_MS = 5000;

// ── 컨베이어 ──
const byte STEP_PIN = 52;               // TB6600 PUL-
const byte DIR_PIN = 50;                // TB6600 DIR-
const byte RELAY_PIN = 48;              // 릴레이 S (드라이버 전원)
const byte BUTTON_PIN = 46;             // 비상정지 NC (평소 GND와 붙어 LOW, 누르면 HIGH)
const byte LED_PIN = 30;                // 네오픽셀
const uint16_t LED_COUNT = 24;
const bool BELT_REVERSE = true;         // 기본 방향: 역방향
unsigned long BELT_US = 100;            // 목표 벨트 속도 = 펄스 반주기 us (클수록 느림), bs 명령으로 바꿈
const unsigned long START_INTERVAL_US = 2000; // 출발 속도
const unsigned long RAMP_MS = 800;            // 출발 → 목표 속도
const unsigned long DRIVER_STARTUP_MS = 300;
const unsigned long BELT_MIN_US = 30, BELT_MAX_US = 5000;

// ── 벨트 위 거리 (벨트가 움직인 시간, 🟡 임시값 — 실제 벨트에서 재서 바꿀 것) ──
const unsigned long TO_GATE_MS = 1000;        // 측정 자리 → 재분류 게이트
const unsigned long GATE_PASS_MS = 1500;      // 게이트에서 재분류 길로 다 빠질 때까지
const unsigned long TO_PICK_MS = 3000;        // 측정 자리 → 팔 2 집는 자리
const unsigned long SENSOR_TIMEOUT_MS = 20000;// 계획이 있는데 벨트가 이만큼 움직여도 퍽이 안 오면 FAULT

// ── 비상정지 부저 (수동형 부저 모듈) ──
const byte BUZZER_PIN = 32;
const int  BUZZER_IDLE = HIGH;          // 쉴 때 핀 상태: 모듈 트랜지스터가 8550이면 HIGH, 8050·9013이면 LOW
const int  BUZZER_HZ = 2000;

// ── 재분류 게이트 서보 ──
const byte DIVERT_PIN = 7;               // 11/23 다시 D7 (D3 → D7)
const int GATE_NORMAL = 90;             // 원래 길 (팔 2 쪽) — 임시값
const int GATE_RESORT = 30;             // 재분류 길 — 임시값

// ── 측정 (측정 스테이션 실측 값) ──
constexpr uint8_t ADS_ADDR = 0x48;
constexpr uint16_t ADS_CFG = 0x8583;    // A0−A1 차동, ±2.048V, 단발
constexpr float LSB = 2.048 / 32768.0;
constexpr uint8_t LOAD_PIN = 9;         // IRLZ44N 게이트
constexpr float LOAD_OHMS = 3.40;       // 10Ω×3 병렬 실측 (프로브 맞댐 0Ω)
constexpr int LOAD_MS = 400;
constexpr uint8_t IN1 = 23, IN2 = 22;   // 실린더 (L298N A채널, 방향 바꾼 상태)
constexpr unsigned long HOME_MS     = 4000;
constexpr unsigned long MAX_DOWN_MS = 3500;
constexpr unsigned long OVER_MS     = 300;   // 닿은 뒤 약 2.4mm 더 (🟡 375 → 300, 테스트 중)
constexpr unsigned long UP_EXTRA_MS = 300;
constexpr unsigned long SETTLE_MS   = 200;
constexpr float CONTACT_V = 0.3;        // 이보다 크면 정상 접촉 (헤드가 떠 있을 때 0.1~0.19V 나와서 0.1은 못 씀)
constexpr float REV_V     = -0.08;      // 이보다 작으면 거꾸로 (실측 -0.148V)
constexpr int   HITS      = 5;
constexpr uint8_t IR_AO = A2;           // TCRT5000
constexpr int IR_ON  = 200;             // 이보다 작으면 퍽 있음
constexpr int IR_OFF = 250;             // 이보다 크면 퍽 없음
constexpr unsigned long IR_STABLE_MS = 100;
constexpr unsigned long POS_MS = 0;          // 감지 후 벨트를 더 보내는 시간 (헤드 밑 중앙 맞추기)
constexpr unsigned long STOP_WAIT_MS = 500;  // 벨트 멈추고 측정 전 대기

// ── 로봇팔 2 ──
constexpr uint8_t N = 4;
const char KEY[N] = {'b', 's', 'e', 'w'};
const char* JNAME[N] = {"바닥", "어깨", "팔꿈치", "손목"};
const uint8_t SERVO_PIN[N] = {4, 5, 6, 12};
int stepMs = 15;
constexpr uint8_t IN3 = 10, IN4 = 11;   // 전자석
struct TempPose { const char* name; int a[N]; };
const TempPose TEMP[] = {                // 임시 각도 (save 로 저장하면 그걸 씀)
  {"home",    {90, 90,  90, 90}},
  {"pick_up", {90, 75, 105, 90}},
  {"pick",    {90, 65, 115, 90}},
  {"A_up",    {40, 80, 100, 90}},  {"A",  {40, 70, 110, 90}},
  {"B_up",    {65, 80, 100, 90}},  {"B",  {65, 70, 110, 90}},
  {"NV_up",   {115, 80, 100, 90}}, {"NV", {115, 70, 110, 90}},
  {"NE_up",   {140, 80, 100, 90}}, {"NE", {140, 70, 110, 90}},
};
// =================================================

constexpr uint8_t SLOTS = 16, NAME_LEN = 8;
struct Pose { char name[NAME_LEN]; uint8_t a[N]; };
constexpr uint16_t MAGIC_ADDR = 0, POSE_ADDR = 4;
constexpr uint32_t MAGIC = 0xA2C0FFEE;

Servo sv[N];
Servo divertSv;
Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);
int cur[N] = {90, 90, 90, 90};

// ── 상태 ──
bool beltRun = false, draining = false, estop = false, lastButton = false;
bool armBusy = false, measuring = false, gateOpen = false;
bool stationHold = false, pickHold = false;      // 벨트를 붙잡는 이유
bool motorOn = false;
unsigned long relayStartedAt = 0;
volatile bool stepping = false;
long drainId = -1, seq = 0;
unsigned long lastHb = 0, lastEnv = 0;
String inLine = "";

// 계획 줄 (서버 plan)
const int MAX_PLANS = 8;
long planNo[MAX_PLANS];
bool planMeasure[MAX_PLANS];
String planTo[MAX_PLANS];
int planCount = 0;

// 측정 자리
enum Station { S_IDLE, S_WAIT_PLAN, S_MEASURE_PENDING, S_WAIT_ROUTE, S_WAIT_LEAVE };
Station st = S_IDLE;
long stNo = 0;
String stTo = "";
unsigned long noPuckMoveMs = 0;                 // 계획이 있는데 퍽 없이 벨트가 움직인 시간

// 측정 자리를 떠나 벨트 위를 가는 퍽
const int MAX_TRAVEL = 4;
struct Travel { long no; String to; long remain; bool atGate; };
Travel trav[MAX_TRAVEL];
int travCount = 0;
bool pickPending = false;                       // 집는 자리에 왔는데 팔이 바빠서 기다리는 퍽 있음
unsigned long lastTick = 0;

void handleLine(const String& s);
void handleManualMove(const String& cmd);
void tickLine(bool canBlock);
void stopCyl();

// ───────────────── JSON ─────────────────
String jsonStr(const String& s, const char* key) {
  String k = String("\"") + key + "\":";
  int i = s.indexOf(k);
  if (i < 0) return "";
  i += k.length();
  if (s.charAt(i) != '"') return "";
  int j = s.indexOf('"', i + 1);
  return j < 0 ? "" : s.substring(i + 1, j);
}

long jsonNum(const String& s, const char* key, long def) {
  String k = String("\"") + key + "\":";
  int i = s.indexOf(k);
  if (i < 0) return def;
  i += k.length();
  if (s.charAt(i) == 'n') return def;
  return s.substring(i).toInt();
}

void sendAck(long id, bool ok, const char* err) {
  if (id == 0) return;
  Serial.print("{\"t\":\"ack\",\"id\":"); Serial.print(id);
  Serial.print(",\"ok\":"); Serial.print(ok ? 1 : 0);
  if (!ok) { Serial.print(",\"err\":\""); Serial.print(err); Serial.print("\""); }
  Serial.println("}");
}

void sendEv(const char* ev, long no, const String& data) {
  seq++;
  Serial.print("{\"t\":\"ev\",\"ev\":\""); Serial.print(ev); Serial.print("\",\"no\":");
  if (no > 0) Serial.print(no); else Serial.print("null");
  Serial.print(",\"seq\":"); Serial.print(seq);
  Serial.print(",\"data\":"); Serial.print(data.length() ? data : String("{}"));
  Serial.println("}");
}

// ───────────────── 컨베이어 (Timer3 인터럽트) ─────────────────
ISR(TIMER3_COMPA_vect) {
  if (stepping) digitalWrite(STEP_PIN, !digitalRead(STEP_PIN));
}

void setStepInterval(unsigned long us) {        // us = 펄스 반주기. 타이머 1틱 = 0.5us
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

void setBeltDir(bool reverse) { digitalWrite(DIR_PIN, reverse ? LOW : HIGH); }

void motorStop() {
  stepping = false;
  motorOn = false;
  digitalWrite(STEP_PIN, HIGH);
  digitalWrite(RELAY_PIN, LOW);
  digitalWrite(LED_BUILTIN, LOW);
}

bool beltMoving() { return motorOn && stepping; }

void driveBelt() {
  bool want = beltRun && !estop && !stationHold && !pickHold;
  if (!want) { if (motorOn) motorStop(); return; }
  unsigned long now = millis();
  if (!motorOn) {
    digitalWrite(RELAY_PIN, HIGH);
    digitalWrite(LED_BUILTIN, HIGH);
    relayStartedAt = now;
    motorOn = true;
    setStepInterval(START_INTERVAL_US);
  }
  unsigned long t = now - relayStartedAt;
  if (t < DRIVER_STARTUP_MS) return;
  t -= DRIVER_STARTUP_MS;
  if (!stepping) stepping = true;
  unsigned long us = (t >= RAMP_MS || BELT_US >= START_INTERVAL_US) ? BELT_US
                   : START_INTERVAL_US - (START_INTERVAL_US - BELT_US) * t / RAMP_MS;
  static unsigned long lastUs = 0;
  if (us != lastUs) { lastUs = us; setStepInterval(us); }
}

// ───────────────── 비상정지 부저 ─────────────────
bool buzzOn = false;
void buzzerOff() { noTone(BUZZER_PIN); digitalWrite(BUZZER_PIN, BUZZER_IDLE); buzzOn = false; }
void updateBuzzer() {                      // 버튼이 눌려 있는 동안 계속 울림 (규약 v1.5 3-4)
  if (lastButton) { if (!buzzOn) { tone(BUZZER_PIN, BUZZER_HZ); buzzOn = true; } }
  else if (buzzOn) buzzerOff();
}

// ───────────────── 하트비트·명령 (무엇을 하든 계속 부름) ─────────────────
void service() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') { inLine.trim(); if (inLine.length()) handleLine(inLine); inLine = ""; }
    else if (inLine.length() < 200) inLine += ch;
  }
  bool pressed = digitalRead(BUTTON_PIN) == HIGH;
  if (pressed != lastButton) {
    lastButton = pressed;
    if (pressed) {
      estop = true;
      stopCyl(); digitalWrite(LOAD_PIN, LOW);   // 실린더·부하 바로 끔
    }
    Serial.print("{\"t\":\"estop\",\"btn\":\"estop_1\",\"on\":"); Serial.print(pressed ? 1 : 0); Serial.println("}");
  }
  driveBelt();
  updateBuzzer();
  unsigned long now = millis();
  if (now - lastHb >= HB_MS) {
    lastHb = now;
    Serial.print("{\"t\":\"hb\",\"belt\":"); Serial.print(beltMoving() ? 1 : 0);
    Serial.print(",\"q\":"); Serial.print(planCount); Serial.println("}");
  }
  if (ENV_FAKE && now - lastEnv >= ENV_MS) {
    lastEnv = now;
    Serial.print("{\"t\":\"env\",\"gas\":"); Serial.print(170 + random(0, 20));
    Serial.print(",\"temp\":"); Serial.print(24 + random(0, 2));
    Serial.print(",\"hum\":"); Serial.print(40 + random(0, 3)); Serial.println("}");
  }
}

// 기다리는 동안에도 명령·벨트·하트비트 처리. 팔이 움직이는 중이면 벨트 위 퍽 계산도 함
void waitMs(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    service();
    if (!measuring) tickLine(false);
  }
}

// ───────────────── 측정 ─────────────────
void stopCyl() { digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW); }
void upCyl()   { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); }
void downCyl() { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }

bool adcOk = true;
float readV() {
  Wire.beginTransmission(ADS_ADDR);
  Wire.write(0x01); Wire.write(ADS_CFG >> 8); Wire.write(ADS_CFG & 0xFF);
  if (Wire.endTransmission() != 0) { adcOk = false; return 0; }
  delay(9);
  Wire.beginTransmission(ADS_ADDR); Wire.write(0x00);
  if (Wire.endTransmission() != 0) { adcOk = false; return 0; }
  if (Wire.requestFrom(ADS_ADDR, (uint8_t)2) != 2) { adcOk = false; return 0; }
  int16_t raw = (Wire.read() << 8) | Wire.read();
  return raw * LSB;
}

float avgV(int n) {
  float s = 0;
  for (int i = 0; i < n; i++) { s += readV(); service(); }
  return s / n;
}

bool irPuck() { return analogRead(IR_AO) < IR_ON; }
bool irClear() { return analogRead(IR_AO) > IR_OFF; }

bool irStable(bool wantPuck) {           // IR_STABLE_MS 동안 계속 같은 상태
  unsigned long t0 = millis();
  while (millis() - t0 < IR_STABLE_MS) {
    if (wantPuck ? !irPuck() : !irClear()) return false;
    service();
  }
  return true;
}

void cylHome() { upCyl(); waitMs(HOME_MS); stopCyl(); }

// 접촉할 때까지 내림. 내려간 시간(ms), 실패 0 (다시 올려 둠, 비상정지면 그 자리에 멈춤)
unsigned long lowerUntilContact() {
  downCyl();
  unsigned long t0 = millis();
  int hits = 0;
  while (millis() - t0 < MAX_DOWN_MS && !estop) {
    float v = readV();
    if (!adcOk) break;
    if (v > CONTACT_V || v < REV_V) { if (++hits >= HITS) break; }
    else hits = 0;
    service();
  }
  if (estop) { stopCyl(); return 0; }
  if (hits < HITS) {
    stopCyl();
    unsigned long t = millis() - t0;
    upCyl(); waitMs(t + UP_EXTRA_MS); stopCyl();
    return 0;
  }
  unsigned long tc = millis() - t0;
  waitMs(OVER_MS);
  stopCyl();
  return tc + OVER_MS;
}

void raise(unsigned long downMs) {
  if (estop) return;                       // 비상정지 중에는 안 움직임 (reset 때 원점 복귀)
  upCyl(); waitMs(downMs + UP_EXTRA_MS); stopCyl();
}

// 내림 → 측정 → 올림 한 번. MEASURED 의 data 를 돌려줌. polarity: 1 정상, -1 거꾸로, 0 접촉 불량
String measureOnce(int& pol) {
  adcOk = true;
  pol = 0;
  unsigned long down = lowerUntilContact();
  if (!adcOk) return "{\"polarity\":null,\"error\":\"ADC_FAILED\"}";
  if (down == 0) {                                       // 닿지 않음 → 접촉 불량
    float v = avgV(5);
    return String("{\"polarity\":\"abnormal\",\"v_open\":") + String(v, 4) +
           ",\"v_load\":null,\"r_load\":null,\"r_int\":null}";
  }
  waitMs(SETTLE_MS);
  float voc = avgV(10);
  String d;
  if (!adcOk) {
    d = "{\"polarity\":null,\"error\":\"ADC_FAILED\"}";
  } else if (voc < REV_V) {
    pol = -1;
    d = "{\"polarity\":\"reversed\",\"v_open\":null,\"v_load\":null,\"r_load\":null,\"r_int\":null}";
  } else if (voc < CONTACT_V) {
    d = String("{\"polarity\":\"abnormal\",\"v_open\":") + String(voc, 4) +
        ",\"v_load\":null,\"r_load\":null,\"r_int\":null}";
  } else if (!estop) {
    digitalWrite(LOAD_PIN, HIGH);
    waitMs(LOAD_MS);
    float vl = avgV(5);
    digitalWrite(LOAD_PIN, LOW);                         // 실패해도 반드시 끔
    if (!adcOk) {
      d = "{\"polarity\":null,\"error\":\"ADC_FAILED\"}";
    } else {
      pol = 1;
      float i = vl / LOAD_OHMS;
      float ri = i > 0 ? (voc - vl) / i : 0;
      d = String("{\"polarity\":\"normal\",\"v_open\":") + String(voc, 4) + ",\"v_load\":" + String(vl, 4) +
          ",\"r_load\":" + String(LOAD_OHMS, 3) + ",\"r_int\":" + String(ri, 3) + "}";
    }
  }
  digitalWrite(LOAD_PIN, LOW);
  raise(down);
  return d;
}

// 접촉 불량·측정 실패면 한 번 더 (규약)
String measurePuck() {
  measuring = true;
  int pol;
  String d = measureOnce(pol);
  if (pol == 0 && !estop) {
    Serial.println("측정: 접촉 불량·실패 → 한 번 더");
    d = measureOnce(pol);
  }
  measuring = false;
  return d;
}

// ───────────────── 재분류 게이트 ─────────────────
void setGate(bool resort) {
  gateOpen = resort;
  if (DIVERT_ENABLED) divertSv.write(resort ? GATE_RESORT : GATE_NORMAL);
}

// ───────────────── 로봇팔 2 ─────────────────
void printAll() {
  for (uint8_t i = 0; i < N; i++) {
    Serial.print(JNAME[i]); Serial.print(' '); Serial.print(cur[i]);
    Serial.print(i < N - 1 ? "  " : "\n");
  }
}

bool moveAll(const int target[N]) {
  int from[N], dmax = 0;
  for (uint8_t i = 0; i < N; i++) { from[i] = cur[i]; dmax = max(dmax, abs(constrain(target[i], 0, 180) - cur[i])); }
  for (int k = 1; k <= dmax; k++) {
    if (estop) return false;
    for (uint8_t i = 0; i < N; i++) {
      int t = constrain(target[i], 0, 180);
      int v = from[i] + (long)(t - from[i]) * k / dmax;
      if (v != cur[i]) { cur[i] = v; if (ARM_ENABLED) sv[i].write(v); }
    }
    waitMs(stepMs);
  }
  return !estop;
}

void magOn()  { if (MAG_ENABLED) { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); } }
void magOff() {
  if (!MAG_ENABLED) return;
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH); delay(30);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void readPose(uint8_t s, Pose& p) { EEPROM.get(POSE_ADDR + s * sizeof(Pose), p); }
void writePose(uint8_t s, const Pose& p) { EEPROM.put(POSE_ADDR + s * sizeof(Pose), p); }

void initEeprom() {
  uint32_t m; EEPROM.get(MAGIC_ADDR, m);
  if (m == MAGIC) return;
  Pose empty; memset(&empty, 0, sizeof(empty));
  for (uint8_t s = 0; s < SLOTS; s++) writePose(s, empty);
  EEPROM.put(MAGIC_ADDR, MAGIC);
}

int findSaved(const String& name) {
  Pose p;
  for (uint8_t s = 0; s < SLOTS; s++) { readPose(s, p); if (p.name[0] && name.equals(String(p.name))) return s; }
  return -1;
}

bool poseAngles(const String& name, int out[N], bool& temp) {
  int s = findSaved(name);
  if (s >= 0) { Pose p; readPose(s, p); for (uint8_t i = 0; i < N; i++) out[i] = p.a[i]; temp = false; return true; }
  for (const TempPose& t : TEMP) {
    if (name.equals(t.name)) { for (uint8_t i = 0; i < N; i++) out[i] = t.a[i]; temp = true; return true; }
  }
  return false;
}

bool goPose(const String& name) {
  int a[N]; bool temp;
  if (!poseAngles(name, a, temp)) { Serial.print("자세 없음: "); Serial.println(name); return false; }
  return moveAll(a);
}

bool savePose(const String& name) {
  if (name.length() == 0 || name.length() >= NAME_LEN) { Serial.println("이름은 1~7자"); return false; }
  int s = findSaved(name);
  if (s < 0) { Pose p; for (uint8_t k = 0; k < SLOTS; k++) { readPose(k, p); if (!p.name[0]) { s = k; break; } } }
  if (s < 0) { Serial.println("저장 칸이 꽉 참"); return false; }
  Pose p; memset(&p, 0, sizeof(p));
  name.toCharArray(p.name, NAME_LEN);
  for (uint8_t i = 0; i < N; i++) p.a[i] = cur[i];
  writePose(s, p);
  Serial.print("저장 "); Serial.print(name); Serial.print(" : "); printAll();
  return true;
}

void listPoses() {
  for (const TempPose& t : TEMP) {
    int a[N]; bool temp; poseAngles(t.name, a, temp);
    Serial.print("  "); Serial.print(t.name); Serial.print(temp ? " (임시)  " : " (저장)  ");
    for (uint8_t i = 0; i < N; i++) { Serial.print(KEY[i]); Serial.print(a[i]); Serial.print(' '); }
    Serial.println();
  }
}

String binOf(const String& dest) {
  if (dest == "AGV") return "A";
  if (dest == "B_BOX") return "B";
  if (dest == "NG_VISUAL_BOX") return "NV";
  if (dest == "NG_VOLTAGE_BOX") return "NE";
  return "";
}

bool doSort(const String& dest) {
  String bin = binOf(dest);
  if (bin.length() == 0) return false;
  armBusy = true;
  bool ok = goPose("pick_up") && goPose("pick");
  if (ok) { magOn(); waitMs(300); ok = goPose("pick_up"); }
  if (ok) ok = goPose(bin + "_up") && goPose(bin);
  if (ok) { magOff(); waitMs(300); ok = goPose(bin + "_up") && goPose("home"); }
  armBusy = false;
  return ok;
}

// ───────────────── 라인 흐름 ─────────────────
void popPlan(long& no, bool& meas, String& to) {
  no = planNo[0]; meas = planMeasure[0]; to = planTo[0];
  for (int i = 1; i < planCount; i++) { planNo[i-1] = planNo[i]; planMeasure[i-1] = planMeasure[i]; planTo[i-1] = planTo[i]; }
  planCount--;
}

// 측정 자리를 떠남 → 벨트 위 목록에 넣음
void leaveStation(long no, const String& to) {
  if (travCount >= MAX_TRAVEL) { sendEv("FAULT", no, "{\"error\":\"SENSOR_TIMEOUT\"}"); return; }
  bool resort = to == "RESORT_BOX";
  trav[travCount++] = {no, to, (long)(resort ? TO_GATE_MS : TO_PICK_MS), false};
  if (resort) setGate(true);                             // 퍽이 오기 전에 길을 바꿔 둠
  st = S_WAIT_LEAVE;
  stationHold = false;
}

void removeTravel(int i) {
  for (int k = i + 1; k < travCount; k++) trav[k-1] = trav[k];
  travCount--;
}

// 측정 자리: 센서로 퍽 도착 확인 → 계획대로
void tickStation(bool canBlock) {
  switch (st) {
    case S_WAIT_LEAVE:                                   // 앞 퍽이 센서를 지나갈 때까지
      if (irClear() && irStable(false)) st = S_IDLE;
      return;
    case S_IDLE:
      if (!irPuck() || !irStable(true)) return;
      noPuckMoveMs = 0;
      if (planCount == 0) {                              // 계획 없음 → 멈추고 WAIT_PLAN
        stationHold = true;
        st = S_WAIT_PLAN;
        sendEv("WAIT_PLAN", 0, "");
        return;
      }
      // fallthrough
    case S_WAIT_PLAN: {
      if (planCount == 0) return;
      long no; bool meas; String to;
      popPlan(no, meas, to);
      stNo = no; stTo = to;
      if (!meas) { leaveStation(no, to); return; }       // PASS: 멈추지 않고 통과
      st = S_MEASURE_PENDING;
      if (POS_MS > 0 && canBlock && !stationHold) waitMs(POS_MS);   // 헤드 밑 중앙까지 조금 더 (WAIT_PLAN 에서 온 퍽은 이미 멈춤)
      stationHold = true;                                // MEASURE: 벨트 멈춤
    }
      // fallthrough
    case S_MEASURE_PENDING:
      if (!canBlock) return;                             // 팔이 움직이는 중이면 끝난 뒤 측정
      waitMs(STOP_WAIT_MS);
      if (estop) return;
      {
        String d = measurePuck();
        if (estop) return;                               // 비상정지면 알림 안 보냄 (reset 때 정리)
        sendEv("MEASURED", stNo, d);
      }
      st = S_WAIT_ROUTE;
      return;
    case S_WAIT_ROUTE:                                   // route 명령이 오면 handleJson 이 leaveStation
      return;
  }
}

// 벨트 위 퍽: 벨트가 움직인 시간만큼 남은 거리 줄이기
void tickTravel(bool canBlock) {
  unsigned long now = millis();
  unsigned long dt = now - lastTick;
  lastTick = now;
  bool moving = beltMoving();
  if (moving && planCount > 0 && st == S_IDLE) {         // 계획은 있는데 퍽이 안 옴
    noPuckMoveMs += dt;
    if (noPuckMoveMs >= SENSOR_TIMEOUT_MS) { noPuckMoveMs = 0; sendEv("FAULT", planNo[0], "{\"error\":\"SENSOR_TIMEOUT\"}"); }
  }
  for (int i = 0; i < travCount; i++) {
    Travel& t = trav[i];
    if (moving && t.remain > 0) t.remain -= dt;
    if (t.remain > 0) continue;
    if (t.to == "RESORT_BOX") {
      if (!t.atGate) { t.atGate = true; t.remain = GATE_PASS_MS; continue; }   // 게이트 도착 → 다 빠질 때까지
      sendEv("DIVERTED", t.no, "");
      removeTravel(i);
      bool more = false;
      for (int k = 0; k < travCount; k++) if (trav[k].to == "RESORT_BOX") more = true;
      if (!more) setGate(false);
      return;
    }
    // 팔 2 집는 자리 도착
    if (!canBlock || armBusy) { pickHold = true; pickPending = true; return; }   // 팔이 바쁘면 벨트 잡고 기다림
    long no = t.no; String to = t.to;
    removeTravel(i);
    pickHold = true;                                     // 집는 동안 벨트 멈춤
    pickPending = false;
    sendEv("AT_PICK", no, "");
    Serial.print("팔 2: "); Serial.print(no); Serial.print("번 → "); Serial.println(to);
    bool ok = doSort(to);
    pickHold = false;
    if (ok) sendEv("SORTED", no, String("{\"to\":\"") + to + "\"}");
    else if (!estop) sendEv("FAULT", no, "{\"error\":\"ARM2_FAILED\"}");
    return;
  }
}

void tickLine(bool canBlock) {
  if (estop) return;
  tickTravel(canBlock);
  if (!estop) tickStation(canBlock);
  if (draining && planCount == 0 && travCount == 0 && (st == S_IDLE || st == S_WAIT_LEAVE)) {
    draining = false; beltRun = false;
    sendAck(drainId, true, "");
  }
}

// ───────────────── 명령 ─────────────────
void clearLine() {
  planCount = 0; travCount = 0; st = S_IDLE;
  stationHold = false; pickHold = false; pickPending = false;
  noPuckMoveMs = 0;
}

void handleJson(const String& s) {
  String c = jsonStr(s, "c");
  long id = jsonNum(s, "id", 0);

  if (c == "estop") {
    estop = true;
    stopCyl(); digitalWrite(LOAD_PIN, LOW);
    if (draining) { draining = false; sendAck(drainId, false, "estop"); }
    sendAck(id, true, "");
    return;
  }
  if (c == "reset") {
    if (digitalRead(BUTTON_PIN) == HIGH) { sendAck(id, false, "button_pressed"); return; }
    estop = false; beltRun = false;
    clearLine();
    setGate(false);
    sendAck(id, true, "");
    if (!armBusy && !measuring) { armBusy = true; goPose("home"); armBusy = false; cylHome(); }
    return;
  }
  if (estop) { sendAck(id, false, "estop"); return; }

  if (c == "plan") {
    if (planCount >= MAX_PLANS) { sendAck(id, false, "plan_full"); return; }
    planNo[planCount] = jsonNum(s, "no", 0);
    planMeasure[planCount] = jsonStr(s, "act") == "MEASURE";
    planTo[planCount] = jsonStr(s, "to");
    planCount++;
    sendAck(id, true, "");
  } else if (c == "route") {
    if (st != S_WAIT_ROUTE || jsonNum(s, "no", -1) != stNo) { sendAck(id, false, "no_puck_waiting_route"); return; }
    sendAck(id, true, "");
    leaveStation(stNo, jsonStr(s, "to"));                // 벨트 다시 출발
  } else if (c == "belt") {
    bool run = jsonNum(s, "run", 0) == 1;
    bool drain = jsonNum(s, "drain", 0) == 1;
    if (run) { beltRun = true; draining = false; sendAck(id, true, ""); }
    else if (drain) { beltRun = true; draining = true; drainId = id; }
    else { beltRun = false; sendAck(id, true, ""); }
  } else {
    sendAck(id, false, "unknown");
  }
}

void handleManual(String cmd) {
  if (armBusy || measuring) { Serial.println("움직이는 중"); return; }
  armBusy = true;
  handleManualMove(cmd);
  armBusy = false;
}

void handleManualMove(const String& cmd) {
  if (cmd == "belt 1") { if (estop) Serial.println("비상정지 중"); else { beltRun = true; Serial.println("벨트 ON"); } return; }
  if (cmd == "belt 0") { beltRun = false; Serial.println("벨트 OFF"); return; }
  if (cmd.startsWith("bs")) {
    long v = cmd.substring(2).toInt();
    if (v < (long)BELT_MIN_US || v > (long)BELT_MAX_US) { Serial.println("벨트 속도는 bs30 ~ bs5000"); return; }
    BELT_US = v; Serial.print("벨트 속도 "); Serial.print(BELT_US); Serial.println(" us"); return;
  }
  if (cmd == "dir f") { setBeltDir(false); Serial.println("벨트 정방향"); return; }
  if (cmd == "dir b") { setBeltDir(true);  Serial.println("벨트 역방향"); return; }
  if (cmd == "gate 1") { setGate(true); Serial.println("재분류 길"); return; }
  if (cmd == "gate 0") { setGate(false); Serial.println("원래 길"); return; }
  if (cmd.startsWith("dv")) { int a = constrain(cmd.substring(2).toInt(), 0, 180); divertSv.write(a); Serial.print("게이트 서보 "); Serial.println(a); return; }
  if (cmd == "v") { adcOk = true; float v = avgV(10); Serial.print("전압: "); Serial.print(v, 4); Serial.println(adcOk ? " V" : " V (ADC 오류)"); return; }
  if (cmd == "w") {
    for (int k = 0; k < 30; k++) { Serial.print("전압 "); Serial.print(readV(), 3); Serial.print(" V   센서 "); Serial.println(analogRead(IR_AO)); waitMs(90); }
    return;
  }
  if (cmd == "m" || cmd == "a") { Serial.print("측정 결과: "); Serial.println(measurePuck()); return; }
  if (cmd == "d") { downCyl(); waitMs(500); stopCyl(); Serial.println("내림 0.5초"); return; }
  if (cmd == "u") { upCyl(); waitMs(500); stopCyl(); Serial.println("올림 0.5초"); return; }
  if (cmd == "h") { cylHome(); Serial.println("실린더 끝까지 올림"); return; }
  if (cmd == "p") { printAll(); return; }
  if (cmd == "list") { listPoses(); return; }
  if (cmd.startsWith("save ")) { savePose(cmd.substring(5)); return; }
  if (cmd.startsWith("go ")) { if (goPose(cmd.substring(3))) printAll(); return; }
  if (cmd.startsWith("sort ")) { armBusy = false; Serial.println(doSort(cmd.substring(5)) ? "sort 완료" : "sort 실패"); return; }
  if (cmd.startsWith("speed ")) { stepMs = constrain(cmd.substring(6).toInt(), 3, 50); return; }
  char c = cmd[0];
  for (uint8_t i = 0; i < N; i++) {
    if (c == KEY[i]) {
      String v = cmd.substring(1);
      int t[N]; for (uint8_t k = 0; k < N; k++) t[k] = cur[k];
      t[i] = (v[0] == '+' || v[0] == '-') ? cur[i] + v.toInt() : v.toInt();
      moveAll(t); printAll();
      return;
    }
  }
  Serial.println("모르는 명령");
}

void handleLine(const String& s) {
  if (s[0] == '{') handleJson(s);
  else handleManual(s);
}

void setup() {
  Serial.begin(BAUD);
  Wire.begin();
  strip.begin();
  strip.setBrightness(100);
  strip.fill(strip.Color(255, 255, 255));
  strip.show();
  digitalWrite(STEP_PIN, HIGH); pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT); setBeltDir(BELT_REVERSE);
  digitalWrite(RELAY_PIN, LOW); pinMode(RELAY_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT); buzzerOff();
  pinMode(LOAD_PIN, OUTPUT); digitalWrite(LOAD_PIN, LOW);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); stopCyl();
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  motorStop();
  timerInit();
  lastButton = digitalRead(BUTTON_PIN) == HIGH;
  estop = lastButton;
  randomSeed(analogRead(A5));
  initEeprom();
  if (DIVERT_ENABLED) { divertSv.attach(DIVERT_PIN); divertSv.write(GATE_NORMAL); }
  if (ARM_ENABLED) for (uint8_t i = 0; i < N; i++) { sv[i].attach(SERVO_PIN[i]); sv[i].write(90); delay(300); }
  Serial.println("line mega v8_hagyun ready (컨베이어·비상정지·측정·게이트·로봇팔 2)");
  armBusy = true; goPose("home"); armBusy = false;
  cylHome();
  lastTick = millis();
}

void loop() {
  service();
  tickLine(true);
}
