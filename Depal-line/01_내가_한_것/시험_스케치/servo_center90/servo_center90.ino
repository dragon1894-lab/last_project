/*
  servo_center90 v8 — 로봇팔 2 서보 4개 + 재분류 서보 + 전자석 손 제어 + 컨베이어 + 도착 IR
  v8 (11-25): 벨트를 안 멈춤 (라인에서는 다른 퍽도 같이 움직이니까) — auto 때 벨트 200us 로 계속 돌고,
              로봇팔은 초기 자세(0)에서 기다리다가 도착 IR 이 건전지 잡으면 전자석 켜고 집기 위치(1)로 → apos 만큼 뒤 들어올리기 → 박스 → 다시 0
  v7 (11-25): 컨베이어 같이 돌리기 (run / stop / spd200, 기본 200us 역방향 = 측정 끝난 뒤 로봇팔2 쪽 속도)
              auto ok / auto vb / auto ng = 벨트 돌다가 도착 IR(A5)이 건전지 잡으면 멈추고 자동 집기 → 박스 → 다시 출발
              컨베이어 펄스는 Timer2 (Servo 라이브러리가 Timer1·3·4·5 를 써서) → 전자석은 세기 조절 없이 항상 최대
  v6 (11-25): 2단계 (0 → 1 → 전자석 → 0번으로 빠르게 들어올리기 → 불량은 바닥 70 → 어깨 60 꽉 붙이기 → 바닥 60 → 박스) — t ok / t vb / t ng 하나로 집기 → 꽉 붙이기 → 들어올리기 → 박스 → 놓기 → 초기 자세 자동
              (동작 중 x = 그 자리에서 멈춤, 전자석은 그대로). 박스 자세 기본값 = 11-25 찾은 값
  v5 (11-25): 박스에 놓는 자세 찾기 — save ok / save vb / save ng 로 지금 자세 저장(전원 꺼도 남음),
              go ok / go vb / go ng 로 그 자세로, poses 로 저장된 자세 보기. 재분류 서보 시작 각도 5 → 0
  핀 (Mega): 바닥 4, 어깨 5, 팔꿈치 6, 손목 12, 재분류 7
            전자석 L298N B 채널 IN3 10, IN4 11 (ENB 점퍼 꽂은 채로, OUT3·OUT4 에 전자석)
  서보 전원: 외부 5V(3A 이상), GND는 메가와 공통
  켜면: 초기 자세 바닥 180, 어깨 70, 팔꿈치 130, 손목 100, 재분류 0 (하나씩 0.3초 간격)
  어깨 90~119도는 지터가 심해서 안 씀 (명령 거부, 지나갈 때는 건너뜀)

  시리얼 모니터 115200 / 새 줄
    b120            바닥 120도   (s 어깨, e 팔꿈치, w 손목, g 재분류)
    b+5 / b-5       바닥 5도 더/덜 (다른 관절도 같음)
    p 90 62 180 140 팔 4개 한 번에 (바닥 어깨 팔꿈치 손목)
    1               집기 위치로 (p 180 70 148 90, 전자석이 건전지 바로 위) — 전자석은 m1 로 직접
    0 / c           초기 자세로 (p 180 70 130 100, 재분류 0)
    save ok         지금 팔 자세를 "정상 박스" 자세로 저장 (vb = 전압불량 칸, ng = 외관불량 칸)
    go ok           저장한 정상 박스 자세로 이동 (go vb / go ng 도 같음)
    poses           저장된 자세 3개 보기
    run / stop      컨베이어 켜기 / 끄기 (stop 은 auto 도 끔)      spd200 = 벨트 속도 (30~5000us, 클수록 느림)
    auto ok         벨트 200 으로 계속 돌림, 팔은 초기 자세(0)에서 대기 → 건전지 오면 1 로 내려가 집어서 정상 박스 → 다시 0
                    (auto vb / auto ng 도 같음, x 로 끝. 벨트는 안 멈춤)
    apos300         집기 위치(1)에 내려간 뒤 300ms 기다렸다 들어올림 (건전지가 전자석 밑에 올 때까지, 기본 0)
    reset           비상정지 해제 (버튼 풀고)
    w               로봇팔2 도착 IR 센서(A5) 값 3초 보기 (건전지 있음 < 800, 없음 > 850 — 측정기 IR 과 같은 기준)
    t ok            자동: 집기 → 정상 박스에 놓기 → 초기 자세 (t vb = 전압불량 칸, t ng = 외관불량 칸)
    x               자동 동작 중 멈춤 (그 자리에서, 전자석은 그대로 → m0 으로 끄기)
    i               지금 각도 보기 (자세 기록용 한 줄도 같이 찍음)
    hs              어깨 잡기 켜기/끄기 (hb he hw hg 도 같음)
    sp10            이동 속도 (1도당 ms, 기본 10, 클수록 느림)
    m1 / m0         전자석 켜기 / 끄기 (끌 때 30ms 반대 전류로 남은 자력 빼기)
    mp200           전자석 세기 (0~255, 기본 255 = 최대)
    전자석은 m0 칠 때까지 계속 켜짐 (MAG_MAX_MS = 0). 오래 켜 두면 뜨거워지니 손으로 확인

  지터 줄이기: 1도씩 천천히 이동, 도착하면 무게 안 받는 서보(바닥·손목·재분류)는 신호 끊음
*/
#include <Servo.h>
#include <EEPROM.h>

const uint8_t N = 5;
const uint8_t PIN[N]   = {4, 5, 6, 12, 7};
const char    KEY[N]   = {'b', 's', 'e', 'w', 'g'};
const char*   NAME[N]  = {"바닥", "어깨", "팔꿈치", "손목", "재분류"};
const int     START[N] = {180, 70, 130, 100, 0};   // 11/23 초기 자세 (바닥 어깨 팔꿈치 손목 재분류, 11-25 재분류 0도)
const int     PICK[4]  = {180, 70, 148, 90};       // 11-25 집기 위치 (11/23 150 97 → 148 94 → 148 90): 전자석이 건전지 바로 위 (여기서 m1)

// 어깨 금지 구간 (지터 심함) — 이 사이 각도는 명령 거부, 지나갈 때는 한 번에 건너뜀
const uint8_t SHOULDER = 1;
const int SH_BAN_LO = 90, SH_BAN_HI = 119;   // 11/23 실측: 90~119 지터, 120부터 괜찮음
bool inBan(uint8_t i, int a) { return i == SHOULDER && a >= SH_BAN_LO && a <= SH_BAN_HI; }
bool hold[N]           = {false, true, true, false, false};   // true = 도착해도 계속 힘 줌

// ── 로봇팔2 도착 IR 센서 (TCRT5000, 11-25) — AO → A5, 로봇팔 맞은편, 건전지 높이, 집기 위치보다 오는 쪽 1cm ──
const uint8_t ARM_IR = A5;
int armIrOn = 1000;    // 이보다 작으면 건전지 있음 (측정기 IR 과 같은 기준)
int armIrOff = 1023;   // 이보다 크면 건전지 없음

int readArmIR() {     // 4번 평균 (잡음 줄이기)
  long s = 0;
  for (uint8_t k = 0; k < 4; k++) s += analogRead(ARM_IR);
  return s / 4;
}

void watchArmIR() {
  Serial.print("도착 IR (A5) 3초 — 건전지 있음 < "); Serial.print(armIrOn);
  Serial.print(", 없음 >= "); Serial.println(armIrOn);
  for (uint8_t k = 0; k < 30; k++) {
    int a = readArmIR();
    Serial.print("  센서 "); Serial.print(a);
    Serial.println(a < armIrOn ? "  → 건전지 있음" : "  → 없음");   // auto 와 같은 기준 (armIrOn 하나로)
    unsigned long t0 = millis();
    while (millis() - t0 < 100) updateServos();
  }
}

// ── 컨베이어 (v7) — TB6600 PUL- 52, DIR- 50 / 릴레이 S 48 / 비상정지 NC 46 (측정 스테이션 코드와 같은 핀) ──
// 펄스는 Timer2 (Servo 라이브러리가 Timer1·3·4·5 를 다 잡아서 측정 스테이션처럼 Timer3 를 못 씀)
const byte STEP_PIN = 52, DIR_PIN = 50, RELAY_PIN = 48, BUTTON_PIN = 46;
const bool DEFAULT_REVERSE = true;                 // 기본 역방향 (측정 스테이션과 같게)
const unsigned long SPD_ARM = 200;                 // 측정 끝난 뒤 로봇팔2 쪽 속도 (측정 스테이션 SPD_AFTER_OK 와 같게)
const unsigned long START_US = 2000, RAMP_MS = 800, DRIVER_STARTUP_MS = 300;
unsigned long beltUs = SPD_ARM;
volatile bool stepping = false;
bool beltRun = false, motorOn = false, estop = false, lastButton = false;
unsigned long relayAt = 0;

ISR(TIMER2_COMPA_vect) {
  if (stepping) digitalWrite(STEP_PIN, !digitalRead(STEP_PIN));
}

void setStepInterval(unsigned long us) {          // Timer2 (8비트) — us 에 맞는 분주비를 골라 씀
  static const uint16_t PS[] = {8, 32, 64, 128, 256, 1024};
  for (uint8_t k = 0; k < 6; k++) {
    unsigned long t = us * 16UL / PS[k];
    if (t <= 256) {
      noInterrupts();
      TCCR2A = _BV(WGM21);                         // CTC
      TCCR2B = k + 2;                              // CS22..CS20: 2=8, 3=32, 4=64, 5=128, 6=256, 7=1024
      OCR2A = t - 1;
      if (TCNT2 > OCR2A) TCNT2 = 0;
      interrupts();
      return;
    }
  }
}

void timerInit() { setStepInterval(START_US); TIMSK2 |= _BV(OCIE2A); }

void motorStop() {
  stepping = false; motorOn = false;
  digitalWrite(STEP_PIN, HIGH);
  digitalWrite(RELAY_PIN, LOW);
}

void driveBelt() {
  if (!beltRun || estop) { if (motorOn) motorStop(); return; }
  unsigned long now = millis();
  if (!motorOn) { digitalWrite(RELAY_PIN, HIGH); relayAt = now; motorOn = true; setStepInterval(START_US); }
  unsigned long t = now - relayAt;
  if (t < DRIVER_STARTUP_MS) return;
  t -= DRIVER_STARTUP_MS;
  stepping = true;
  unsigned long us = (t >= RAMP_MS || beltUs >= START_US) ? beltUs : START_US - (START_US - beltUs) * t / RAMP_MS;
  static unsigned long lastUs = 0;
  if (us != lastUs) { lastUs = us; setStepInterval(us); }
}

void serviceBelt() {                               // 비상정지 + 벨트 (서보 움직이는 동안에도 계속 부름)
  bool pressed = digitalRead(BUTTON_PIN) == HIGH;
  if (pressed != lastButton) {
    lastButton = pressed;
    if (pressed) { estop = true; Serial.println("비상정지!"); }
    else Serial.println("버튼 풀림 (reset 으로 해제)");
  }
  driveBelt();
}

// ── 전자석 (L298N B 채널) ──
const uint8_t MAG_IN3 = 10, MAG_IN4 = 11;
const unsigned long MAG_RELEASE_MS = 30;     // 끌 때 반대 전류 시간 (남은 자력 빼기)
const unsigned long MAG_MAX_MS = 0;          // 0 = 자동으로 안 끔 (11-25 자세 찾기용). 과열 방지가 필요하면 30000 (30초)
uint8_t magPower = 255;                      // 0~255 (D10 PWM)
bool magOn = false;
unsigned long magOnAt = 0;

void magnetOn() {
  digitalWrite(MAG_IN4, LOW);
  digitalWrite(MAG_IN3, HIGH);                          // v7: 항상 최대 (D10 PWM 은 Timer2 라서 벨트와 같이 못 씀)
  magOn = true; magOnAt = millis();
  Serial.println("전자석 켬");
}

void magnetOff() {
  digitalWrite(MAG_IN3, LOW);
  if (magOn) {                                          // 켜져 있었을 때만
    digitalWrite(MAG_IN4, HIGH); delay(MAG_RELEASE_MS); // 반대 전류 짧게 → 건전지 안 붙어 남게
  }
  digitalWrite(MAG_IN4, LOW);
  magOn = false;
  Serial.println("전자석 끔");
}

void checkMagnet() {
  if (MAG_MAX_MS && magOn && millis() - magOnAt > MAG_MAX_MS) { Serial.print("전자석 오래 켜짐 — "); magnetOff(); }
}

const unsigned long RELEASE_MS = 400;   // 도착하고 이만큼 지나면 신호 끊음 (hold 아닌 것만)
unsigned long stepMs = 10;              // 1도 움직이는 간격

Servo sv[N];
int cur[N], target[N];
bool attached[N];
unsigned long lastStep[N], arrivedAt[N];

void attachIfNeeded(uint8_t i) {
  if (attached[i]) return;
  sv[i].write(cur[i]);       // attach 전에 지금 각도를 먼저 넣어 둠 → 붙일 때 안 튐
  sv[i].attach(PIN[i]);
  attached[i] = true;
}

void moveTo(uint8_t i, int a) {
  a = constrain(a, 0, 180);
  if (inBan(i, a)) {
    Serial.print("어깨 "); Serial.print(SH_BAN_LO); Serial.print("~"); Serial.print(SH_BAN_HI);
    Serial.println("도는 지터가 심해서 안 씀 — 다른 각도로");
    return;
  }
  target[i] = a;
  attachIfNeeded(i);
  arrivedAt[i] = (a == cur[i]) ? millis() : 0;
  Serial.print(NAME[i]); Serial.print(" → "); Serial.println(a);
}

void updateServos() {
  serviceBelt();                          // v7: 서보 움직이는 동안에도 벨트·비상정지 처리
  unsigned long now = millis();
  for (uint8_t i = 0; i < N; i++) {
    if (cur[i] != target[i]) {
      if (now - lastStep[i] < stepMs) continue;
      lastStep[i] = now;
      cur[i] += (target[i] > cur[i]) ? 1 : -1;
      if (inBan(i, cur[i]))                                    // 금지 구간은 한 번에 건너뜀
        cur[i] = (target[i] > cur[i]) ? SH_BAN_HI + 1 : SH_BAN_LO - 1;
      sv[i].write(cur[i]);
      if (cur[i] == target[i]) arrivedAt[i] = now;
    } else if (attached[i] && !hold[i] && arrivedAt[i] && now - arrivedAt[i] > RELEASE_MS) {
      sv[i].detach();
      attached[i] = false;
    }
  }
}

void printNow() {                       // 한 줄로 지금 각도: 현재 b180 s70 e130 w100 g5
  Serial.print("현재 ");
  for (uint8_t i = 0; i < N; i++) {
    Serial.print(KEY[i]); Serial.print(target[i]);
    if (i < N - 1) Serial.print(" ");
  }
  Serial.println(magOn ? "  [전자석 ON]" : "");
}

void printStatus() {
  for (uint8_t i = 0; i < N; i++) {
    Serial.print(NAME[i]); Serial.print("(D"); Serial.print(PIN[i]); Serial.print(") ");
    Serial.print(cur[i]); Serial.print("도  ");
    Serial.print(hold[i] ? "잡기" : "풀기");
    Serial.println(attached[i] ? " / 신호 있음" : " / 신호 끊김");
  }
  Serial.print("자세 기록: p ");
  for (uint8_t i = 0; i < 4; i++) { Serial.print(target[i]); if (i < 3) Serial.print(" "); }
  Serial.print("   재분류 g"); Serial.println(target[4]);
  Serial.print("속도 "); Serial.print(stepMs); Serial.println("ms/도");
  Serial.print("전자석 "); Serial.print(magOn ? "켜짐" : "꺼짐");
  Serial.print(" / 세기 "); Serial.println(magPower);
}

bool isNumber(const String& s) {
  if (s.length() == 0) return false;
  for (unsigned int k = 0; k < s.length(); k++) if (!isDigit(s[k])) return false;
  return true;
}

// ── 박스에 놓는 자세 (v5) — EEPROM 에 저장, 전원 꺼도 남음 ──
const uint8_t NPOSE = 3;
const char*   POSE_KEY[NPOSE]  = {"ok", "vb", "ng"};
const char*   POSE_NAME[NPOSE] = {"정상 박스", "전압불량 칸", "외관불량 칸"};
const int     DEF_POSE[NPOSE][4] = {{100, 40, 130, 100},   // 11-25 정상 박스
                                    {60, 40, 130, 60},     // 11-25 전압불량 칸 (손목 100 → 60, 실측)
                                    {60, 60, 130, 100}};   // 11-25 외관불량 칸
bool poseFromEe[NPOSE];                                     // true = save 로 저장한 값, false = 기본값
const uint16_t EE_MAGIC_ADDR = 0, EE_POSE_ADDR = 2;   // 0~1: 저장 표시, 2~: 자세 (자세 1개 = 4바이트)
const uint16_t EE_MAGIC = 0xA25A;
int pose[NPOSE][4];
bool poseSet[NPOSE];

void loadPoses() {
  uint16_t m; EEPROM.get(EE_MAGIC_ADDR, m);
  for (uint8_t k = 0; k < NPOSE; k++) {
    poseSet[k] = false;
    if (m != EE_MAGIC) continue;
    bool ok = true;
    for (uint8_t i = 0; i < 4; i++) {
      pose[k][i] = EEPROM.read(EE_POSE_ADDR + k * 4 + i);
      if (pose[k][i] > 180) ok = false;
    }
    poseSet[k] = ok;
  }
  for (uint8_t k = 0; k < NPOSE; k++) {          // 저장 안 된 칸은 11-25 기본값
    poseFromEe[k] = poseSet[k];
    if (!poseSet[k]) { for (uint8_t i = 0; i < 4; i++) pose[k][i] = DEF_POSE[k][i]; poseSet[k] = true; }
  }
}

void savePose(uint8_t k) {
  for (uint8_t i = 0; i < 4; i++) { pose[k][i] = target[i]; EEPROM.update(EE_POSE_ADDR + k * 4 + i, (uint8_t)target[i]); }
  uint16_t m; EEPROM.get(EE_MAGIC_ADDR, m);
  if (m != EE_MAGIC) {   // 처음 저장할 때: 다른 칸은 "없음"(255)으로
    for (uint8_t j = 0; j < NPOSE; j++) if (j != k) { for (uint8_t i = 0; i < 4; i++) EEPROM.update(EE_POSE_ADDR + j * 4 + i, 255); poseFromEe[j] = false; }   // 다른 칸은 기본값 그대로 씀
    EEPROM.put(EE_MAGIC_ADDR, EE_MAGIC);
  }
  poseSet[k] = true; poseFromEe[k] = true;
  Serial.print("저장: "); Serial.print(POSE_NAME[k]); Serial.print(" = p ");
  for (uint8_t i = 0; i < 4; i++) { Serial.print(pose[k][i]); if (i < 3) Serial.print(" "); }
  Serial.println();
}

void printPoses() {
  Serial.println("── 저장된 자세 (바닥 어깨 팔꿈치 손목) ──");
  Serial.print("  집기 위치   : p "); for (uint8_t i = 0; i < 4; i++) { Serial.print(PICK[i]); if (i < 3) Serial.print(" "); } Serial.println();
  for (uint8_t k = 0; k < NPOSE; k++) {
    Serial.print("  "); Serial.print(POSE_NAME[k]); Serial.print(" ("); Serial.print(POSE_KEY[k]); Serial.print(") : ");
    if (!poseSet[k]) { Serial.println("아직 없음"); continue; }
    Serial.print("p "); for (uint8_t i = 0; i < 4; i++) { Serial.print(pose[k][i]); if (i < 3) Serial.print(" "); }
    Serial.println(poseFromEe[k] ? "  (저장한 값)" : "  (기본값)");
  }
}

int poseIndex(const String& key) {
  for (uint8_t k = 0; k < NPOSE; k++) if (key == POSE_KEY[k]) return k;
  return -1;
}

// ── 2단계 (v6): 집기 → 박스 자동 동작 ──
// 11-25 순서: 0 → 1 → 전자석 켬 → 0번 자세로 빠르게 들어올리기 → (불량) 바닥 70 → 어깨 60 꽉 붙이기 → 바닥 60
//             → 박스 자세 → 전자석 끔 → 0    (정상은 들어올린 뒤 바로 바닥 100 → 박스 자세)
const unsigned long GRAB_MS = 600;             // 전자석 켜고 들어올리기 전까지 (움직이는 벨트 → 짧게, 11-25: 1 → 0.6초)
const unsigned long LIFT_FAST_STEP_MS = 20;    // 0번 자세로 들어올릴 때 1도당 ms (11-25: 지금보다 조금 빠르게, 클수록 느림)
const unsigned long CARRY_STEP_MS = 50;        // 들고 옆으로 갈 때·박스로 갈 때 1도당 ms (천천히, 클수록 느림)
const unsigned long FIRM_MS = 800;             // 어깨 60 으로 내려 꽉 붙이고 잠깐
const unsigned long DROP_MS = 600;             // 전자석 끄고 건전지가 떨어질 때까지
const unsigned long SETTLE_MS = 200;           // 자세 도착 뒤 흔들림 멈출 때까지
const int VIA[4] = {70, 60, 130, 100};         // 11-25 불량 칸: 바닥 70 (컨베이어 벗어나기) → 어깨 60 (꽉 붙이기)
const int LIFT[4] = {180, 73, 130, 100};       // 퍽에서 들어올리는 자세 (11-25 실측: 어깨 70 이면 퍽에 걸려서 73)
bool aborted = false;

bool checkAbort() {                            // 동작 중 x 가 들어오면 그 자리에서 멈춤
  if (aborted) return true;
  if (estop) {
    for (uint8_t i = 0; i < N; i++) target[i] = cur[i];
    aborted = true;
    Serial.println("■ 비상정지로 멈춤 — 전자석은 그대로. 버튼 풀고 reset, 필요하면 m0");
    return true;
  }
  if (!Serial.available()) return false;
  String c = Serial.readStringUntil('\n'); c.trim();
  if (c != "x") { Serial.println("자동 동작 중 — 멈추려면 x"); return false; }
  for (uint8_t i = 0; i < N; i++) target[i] = cur[i];
  aborted = true;
  Serial.println("■ 멈춤 (x) — 전자석은 그대로. 필요하면 m0 으로 끄기");
  return true;
}

bool pauseMs(unsigned long ms) {               // 기다리는 동안에도 서보·x 처리
  unsigned long t0 = millis();
  while (millis() - t0 < ms) { updateServos(); if (checkAbort()) return false; }
  return true;
}

bool waitArrive() {                            // 팔 4개가 목표 각도에 도착할 때까지
  while (true) {
    updateServos();
    if (checkAbort()) return false;
    bool done = true;
    for (uint8_t i = 0; i < 4; i++) if (cur[i] != target[i]) done = false;
    if (done) break;
  }
  return pauseMs(SETTLE_MS);
}

// mask: 1 바닥, 2 어깨, 4 팔꿈치, 8 손목 (15 = 전부)
bool moveArm(const int a[4], uint8_t mask, const char* what) {
  Serial.print("  · "); Serial.println(what);
  for (uint8_t i = 0; i < 4; i++) if (mask & (1 << i)) moveTo(i, a[i]);
  return waitArrive();
}

// moving = true: 벨트가 돌고 있음 → 팔은 이미 집기 위치, 전자석도 이미 켬 (auto 에서 부름). 끝나면 초기 자세(0)에서 대기
void runSequence(uint8_t k, bool moving = false) {
  aborted = false;
  unsigned long t0 = millis();
  Serial.print("▶ 자동: 집기 → "); Serial.println(POSE_NAME[k]);
  if (!moving) {
    if (!moveArm(START, 15, "1/7 초기 자세 (0)")) return;
    if (!moveArm(PICK, 15, "2/7 집기 위치 (1)")) return;
    magnetOn();
    if (!pauseMs(GRAB_MS)) return;
  }
  // 건전지 붙은 뒤로는 서보 4개 계속 힘 줌 (손목·바닥이 신호 끊겨 처지면 건전지가 떨어짐)
  unsigned long keep = stepMs;
  bool keepHold[4];
  for (uint8_t i = 0; i < 4; i++) { keepHold[i] = hold[i]; hold[i] = true; attachIfNeeded(i); }
  stepMs = LIFT_FAST_STEP_MS;
  bool ok = moveArm(LIFT, 15, "3/7 빠르게 들어올리기");
  stepMs = CARRY_STEP_MS;
  if (k != 0) {                                                       // 불량 칸 (vb, ng)
    ok = ok && moveArm(VIA, 1, "4/7 바닥 70 (컨베이어 벗어나기)");
    ok = ok && moveArm(VIA, 2, "5/7 어깨 60 (꽉 붙이기)") && pauseMs(FIRM_MS);
  }
  ok = ok && moveArm(pose[k], 1, "6/7 바닥 박스 쪽으로");
  ok = ok && moveArm(pose[k], 8, "6/7 손목 먼저 최종 각도로 (박스에 안 걸리게)");   // 11-25: 바닥 돌린 뒤 손목 → 그다음 어깨·팔꿈치
  ok = ok && moveArm(pose[k], 6, "6/7 박스 자세로 (어깨·팔꿈치)");
  stepMs = keep;
  if (ok) { magnetOff(); ok = pauseMs(DROP_MS); }
  for (uint8_t i = 0; i < 4; i++) { hold[i] = keepHold[i]; if (!hold[i]) arrivedAt[i] = millis(); }   // 원래대로 (곧 신호 끊김)
  if (!ok) return;
  if (!moveArm(START, 14, "7/7 팔 올리기 (어깨·팔꿈치·손목 먼저)")) return;   // 박스 벽에 안 걸리게
  if (!moveArm(START, 1, "7/7 바닥 돌아오기 (0)")) return;
  Serial.print("■ 끝 ("); Serial.print((millis() - t0) / 1000.0, 1); Serial.println("초)");
}

// ── 자동 라인 (v7): 벨트 → 도착 IR → 멈춤 → 집기 → 박스 → 다시 출발 ──
bool armAuto = false, waitClear = false;
uint8_t autoBox = 0;
unsigned long armPosMs = 0;                    // v8: 집기 위치(1)에 내려간 뒤 이만큼 기다렸다 들어올림 (건전지가 전자석 밑에 올 때까지)
const unsigned long ARM_IR_STABLE_MS = 30;     // 이만큼 계속 같아야 인정 (11-25: 벨트가 안 멈춰서 건전지가 금방 지나감 → 100 → 30ms)
const unsigned long ARM_CLEAR_MS = 100;        // 빈 자리 확인은 100ms
const unsigned long ARM_STOP_WAIT_MS = 300;    // 벨트 멈춘 뒤 집기 전 대기
int puckCount = 0;

// 건전지 있음 = armIrOn 미만이 30ms 계속 / 빈 자리 = armIrOn 이상이 100ms 계속
// (11-25: 빈 자리 값이 armIrOff 안 넘으면 "빈 자리 확인"이 안 떠서 계속 기다리던 것 → 빈 자리는 armIrOn 이상이면 됨)
bool armIrStable(bool wantBattery) {
  unsigned long t0 = millis();
  while (millis() - t0 < (wantBattery ? ARM_IR_STABLE_MS : ARM_CLEAR_MS)) {
    int a = readArmIR();
    if (wantBattery ? (a >= armIrOn) : (a < armIrOn)) return false;
    updateServos();
  }
  return true;
}

void armAutoStep() {
  if (estop) { armAuto = false; beltRun = false; Serial.println("비상정지 → 자동 끔"); return; }
  static unsigned long lastMsg = 0;
  if (millis() - lastMsg >= 1000) {                // 1초마다 센서 값 (안 움직일 때 원인 보기)
    lastMsg = millis();
    Serial.print(waitClear ? "빈 자리 기다리는 중... 센서 " : "건전지 기다리는 중... 센서 ");
    Serial.print(readArmIR()); Serial.print(" (건전지 있음 < "); Serial.print(armIrOn); Serial.println(")");
  }
  if (waitClear) {
    if (armIrStable(false)) { waitClear = false; Serial.println("빈 자리 확인 → 건전지 기다리는 중"); }
    return;
  }
  if (!armIrStable(true)) return;
  puckCount++;
  Serial.print("--- 건전지 #"); Serial.print(puckCount); Serial.println(" 도착 (벨트 계속 200) ---");
  magnetOn();                                                  // v8: 벨트 안 멈춤 → 바로 전자석 켜고
  aborted = false;
  if (!moveArm(PICK, 15, "집기 위치(1)로 내려가기")) { armAuto = false; beltRun = false; Serial.println("자동 끔 (멈춤) — 벨트도 끔"); return; }
  unsigned long t0 = millis(); while (millis() - t0 < armPosMs) updateServos();   // 전자석 밑에 올 때까지
  runSequence(autoBox, true);
  if (aborted) { armAuto = false; beltRun = false; Serial.println("자동 끔 (멈춤) — 벨트도 끔"); return; }
  waitClear = true;
}

void handle(const String& cmd) {
  if (cmd == "x") {
    armAuto = false; beltRun = false;
    Serial.println("모두 정지 (벨트·자동 끔)");
    return;
  }
  if (cmd == "reset") {
    if (digitalRead(BUTTON_PIN) == HIGH) Serial.println("버튼이 아직 눌려 있음");
    else { estop = false; Serial.println("비상정지 해제"); }
    return;
  }
  if (cmd == "run")  { if (estop) { Serial.println("비상정지 중 (버튼 풀고 reset)"); return; } beltRun = true; Serial.print("벨트 켬 "); Serial.print(beltUs); Serial.println("us"); return; }
  if (cmd == "stop") { beltRun = false; armAuto = false; Serial.println("벨트 끔"); return; }
  if (cmd.startsWith("spd")) {
    String v = cmd.substring(3); v.trim();
    if (!isNumber(v) || v.toInt() < 30 || v.toInt() > 5000) { Serial.println("예: spd200 (30~5000, 클수록 느림)"); return; }
    beltUs = v.toInt(); Serial.print("벨트 속도 "); Serial.print(beltUs); Serial.println("us");
    return;
  }
  if (cmd.startsWith("apos")) {
    String v = cmd.substring(4); v.trim();
    if (!isNumber(v)) { Serial.println("예: apos300 (ms)"); return; }
    armPosMs = constrain(v.toInt(), 0, 3000); Serial.print("감지 → 들어올리기까지 "); Serial.print(armPosMs); Serial.println("ms");
    return;
  }
  if (cmd.startsWith("auto ")) {
    String key = cmd.substring(5); key.trim();
    int k = poseIndex(key);
    if (k < 0) { Serial.println("예: auto ok / auto vb / auto ng"); return; }
    if (estop) { Serial.println("비상정지 중 (버튼 풀고 reset)"); return; }
    autoBox = k; armAuto = true; waitClear = true;
    Serial.print("자동 시작: 벨트 "); Serial.print(beltUs); Serial.print("us 로 계속, 건전지 오면 ");
    Serial.print(POSE_NAME[k]); Serial.println(" 으로 (x 로 끝)");
    aborted = false;
    if (!moveArm(START, 15, "초기 자세(0)에서 대기")) { armAuto = false; return; }
    beltRun = true;
    return;
  }
  if (cmd == "poses") { printPoses(); return; }
  if (cmd == "w") { watchArmIR(); return; }
  if (cmd.startsWith("t ")) {
    String key = cmd.substring(2); key.trim();
    int k = poseIndex(key);
    if (k < 0) { Serial.println("예: t ok / t vb / t ng"); return; }
    runSequence(k);
    return;
  }
  if (cmd.startsWith("save ") || cmd.startsWith("go ")) {
    bool isSave = cmd.startsWith("save ");
    String key = cmd.substring(isSave ? 5 : 3); key.trim();
    int k = poseIndex(key);
    if (k < 0) { Serial.println(isSave ? "예: save ok / save vb / save ng" : "예: go ok / go vb / go ng"); return; }
    if (isSave) { savePose(k); return; }
    if (!poseSet[k]) { Serial.print(POSE_NAME[k]); Serial.println(" 자세가 아직 없음 — 팔을 맞추고 save 로 저장"); return; }
    Serial.print("▶ "); Serial.println(POSE_NAME[k]);
    for (uint8_t i = 0; i < 4; i++) moveTo(i, pose[k][i]);
    return;
  }
  if (cmd == "c" || cmd == "0") { Serial.println("▶ 초기 자세"); for (uint8_t i = 0; i < N; i++) moveTo(i, START[i]); return; }
  if (cmd == "1") { Serial.println("▶ 집기 위치 (건전지 바로 위) — 전자석은 m1"); for (uint8_t i = 0; i < 4; i++) moveTo(i, PICK[i]); return; }
  if (cmd == "i") { printStatus(); return; }
  if (cmd == "m1") { magnetOn(); return; }
  if (cmd == "m0") { magnetOff(); return; }
  if (cmd.startsWith("mp")) { Serial.println("v7: 컨베이어(Timer2)와 같이 써서 전자석 세기 조절은 뺐음 — 항상 최대"); return; }

  if (cmd.startsWith("sp")) {
    String v = cmd.substring(2); v.trim();
    if (!isNumber(v)) { Serial.println("예: sp10"); return; }
    stepMs = constrain(v.toInt(), 0, 100);
    Serial.print("속도 "); Serial.print(stepMs); Serial.println("ms/도");
    return;
  }

  if (cmd.startsWith("p ")) {                // p 바닥 어깨 팔꿈치 손목
    int vals[4], n = 0, from = 2;
    while (n < 4) {
      while (from < (int)cmd.length() && cmd[from] == ' ') from++;
      if (from >= (int)cmd.length()) break;
      int sp = cmd.indexOf(' ', from);
      String part = sp < 0 ? cmd.substring(from) : cmd.substring(from, sp);
      if (!isNumber(part)) break;
      vals[n++] = part.toInt();
      if (sp < 0) break;
      from = sp + 1;
    }
    if (n != 4) { Serial.println("예: p 90 62 180 140 (바닥 어깨 팔꿈치 손목)"); return; }
    for (uint8_t i = 0; i < 4; i++) moveTo(i, vals[i]);
    return;
  }

  if (cmd[0] == 'h' && cmd.length() == 2) {
    for (uint8_t i = 0; i < N; i++) if (cmd[1] == KEY[i]) {
      hold[i] = !hold[i];
      if (hold[i]) attachIfNeeded(i);
      else arrivedAt[i] = millis();
      Serial.print(NAME[i]); Serial.println(hold[i] ? " 잡기 켬" : " 잡기 끔 (곧 신호 끊김)");
      return;
    }
  }

  for (uint8_t i = 0; i < N; i++) {
    if (cmd[0] != KEY[i] || cmd.length() < 2) continue;
    String v = cmd.substring(1);
    if (v[0] == '+' || v[0] == '-') {        // b+5, b-5
      String d = v.substring(1);
      if (!isNumber(d)) break;
      moveTo(i, target[i] + (v[0] == '+' ? d.toInt() : -d.toInt()));
      return;
    }
    if (!isNumber(v)) break;
    moveTo(i, v.toInt());
    return;
  }
  Serial.println("모르는 명령 (i 로 상태, 맨 위 주석에 명령 목록)");
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  pinMode(MAG_IN3, OUTPUT); pinMode(MAG_IN4, OUTPUT);
  digitalWrite(MAG_IN3, LOW); digitalWrite(MAG_IN4, LOW);   // 전자석 꺼진 채로 시작
  digitalWrite(STEP_PIN, HIGH); pinMode(STEP_PIN, OUTPUT);  // v7 컨베이어
  pinMode(DIR_PIN, OUTPUT); digitalWrite(DIR_PIN, DEFAULT_REVERSE ? LOW : HIGH);
  digitalWrite(RELAY_PIN, LOW); pinMode(RELAY_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  motorStop();
  timerInit();
  lastButton = digitalRead(BUTTON_PIN) == HIGH;
  estop = lastButton;
  if (estop) Serial.println("⚠ 비상정지 눌린 상태로 시작함");
  for (uint8_t i = 0; i < N; i++) {
    cur[i] = target[i] = START[i];
    attached[i] = false;
    attachIfNeeded(i);
    arrivedAt[i] = millis();
    delay(300);              // 하나씩 켜서 전류 몰림 방지
  }
  Serial.println("준비 완료 (어깨 90~119도는 안 씀)");
  Serial.println("── 명령 ──");
  Serial.println(" 1 집기 위치(건전지 바로 위) / 0 초기 자세   ← 테스트용");
  Serial.println(" 관절 하나: 글자+각도   b=바닥 s=어깨 e=팔꿈치 w=손목 g=재분류   (예: b150 → 바닥 150도)");
  Serial.println(" 조금씩:    b+5 / b-5");
  Serial.println(" 팔 한 번에: p 바닥 어깨 팔꿈치 손목   (예: p 180 70 130 100)");
  Serial.println(" c 초기 자세 / i 지금 각도 / sp10 속도");
  Serial.println(" 전자석: m1 켜기 / m0 끄기");
  Serial.println(" 박스 자세: save ok / save vb / save ng (지금 자세 저장)   go ok / go vb / go ng   poses (목록)");
  Serial.println("            ok = 정상 박스, vb = 전압불량 칸, ng = 외관불량 칸");
  Serial.println(" 자동 (2단계): t ok / t vb / t ng  (집기 → 박스 → 초기 자세, 동작 중 x = 멈춤)");
  Serial.println(" 컨베이어: run / stop / spd200   자동 라인: auto ok / auto vb / auto ng (벨트 안 멈춤, x = 끝)   apos300   reset   w = 도착 IR 값");
  loadPoses();
  printPoses();
  printNow();                                 // 초기 각도: 현재 b180 s70 e130 w100 g5
}

void loop() {
  updateServos();
  checkMagnet();
  if (armAuto) armAutoStep();
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;
  handle(cmd);
  if (cmd != "i") printNow();                 // 명령마다 지금 각도 한 줄 (i 는 자세히 나오니 생략)
}
