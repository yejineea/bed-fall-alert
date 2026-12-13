// bed_node.ino : 병상 노드 (Arduino Mega 2560)
// 침대 로드셀 + 바닥 로드셀 + MPU6050 + 문 버튼으로 이탈·낙상을 판정하고
// 간호사실 노드에 UART(Serial1)로 알린다.
#include <Wire.h>
#include <HX711.h>
#include <MPU6050.h>

// ===== 핀 =====
const uint8_t PIN_BED_DT = 4, PIN_BED_SCK = 5;     // 침대 로드셀 HX711
const uint8_t PIN_FLR_DT = 6, PIN_FLR_SCK = 7;     // 바닥 로드셀 HX711
const uint8_t PIN_DOOR = 8;                        // 문 버튼
const bool DOOR_OPEN_WHEN_PRESSED = true;          // true: 버튼을 누르면 문 열림 (시연용), false: 누르면 문 닫힘

// ===== 보정 계수 (3단계 보정 스케치에서 구한 값으로 바꾼다) =====
const float BED_FACTOR = 431.2;      // 보정한 값으로 바꾼다
const float FLR_FACTOR = -414.4;     // 바닥 로드셀은 방향이 반대라 음수

const uint8_t BED_ID = 1;

// ===== 설정값 (실험하면서 바꾼다) =====
const float W_MIN = 150.0;          // 침대에 사람이 있다고 보는 최소 무게(g)
const float LEARN_TOL = 0.05;       // 기준 체중 학습 중 허용 흔들림(5%)
const float DROP_RATIO = 0.7;       // 급이탈: 최근 1초 안에 기준 체중의 70% 이상 감소
const float LOW_RATIO = 0.3;        // 이탈: 침대 무게가 기준 체중의 30% 미만
const float RETURN_RATIO = 0.5;     // 침대 복귀: 기준 체중의 50% 이상으로 다시 올라옴
const float FLOOR_RATIO = 0.6;      // 바닥 무게 있음: 기준 체중의 60% 이상
const float FLOOR_NONE = 0.2;       // 바닥 무게 없음: 기준 체중의 20% 미만
const float A_TH_G = 1.5;           // 충격: 가속도 크기가 1g에서 1.5g 이상 벗어남
const unsigned long T_LEARN = 3000UL;      // 기준 체중 학습 시간
const unsigned long IMP_BEFORE = 1000UL;   // 급이탈 시각 이전 충격 인정 범위
const unsigned long IMP_AFTER = 2000UL;    // 급이탈 시각 이후 충격 인정 범위
const unsigned long FLOOR_WAIT = 3000UL;   // 충격 후 바닥 무게를 기다리는 시간
const unsigned long T1 = 5000UL;           // 바닥 무게 유지 시간 (이상이면 낙상)
const unsigned long N_AWAY = 15000UL;      // 문 열림 후 장시간 외출 판정 (시연용 15초)
const unsigned long HEARTBEAT = 5000UL;    // 생존 신호 주기
const unsigned long RESEND = 3000UL;       // 알림 재전송 주기
const unsigned long DOOR_DB = 30UL;        // 문 버튼 디바운스
const unsigned long RET_GAP = 300UL;       // 복귀 패킷 반복 간격 (3회 전송)

// ===== 이벤트 코드 =====
const uint8_t EVT_ALIVE = 1, EVT_FALL = 2, EVT_SUSPECT = 3, EVT_LONG = 4, EVT_ACK = 5, EVT_RETURN = 6;

// ===== 상태 =====
const uint8_t S_EMPTY = 0, S_LEARNING = 1, S_OCCUPIED = 2, S_FALL_CHECK = 3, S_AWAY = 4, S_ALERT = 5;
const char* STATE_NAME[] = {"EMPTY", "LEARNING", "OCCUPIED", "FALL_CHECK", "AWAY", "ALERT"};

HX711 bedScale, flrScale;
MPU6050 mpu;

float bedG = 0, flrG = 0;
float hist[10];
uint8_t histIdx = 0;

unsigned long lastImpactMs = 0;
bool hasImpact = false;
unsigned long lastMpu = 0;

bool doorOpen = false, doorRawLast = false;
unsigned long doorChangeMs = 0;

uint8_t state = S_EMPTY;
float wBase = 0;
unsigned long learnStart = 0;
float learnSum = 0, learnMin = 0, learnMax = 0;
uint16_t learnN = 0;
bool bedFresh = false;

unsigned long t0 = 0, phaseStart = 0;
uint8_t phase = 0;
bool doorLatched = false;
unsigned long doorLatchMs = 0;
unsigned long leaveMs = 0;      // 침대에서 내려간 시각 (총 이탈 시간 계산용)
bool longEpisode = false;       // 장시간 이탈 알림이 발생한 이탈인가
uint8_t retLeft = 0;            // 아직 보내지 않은 복귀 패킷 수
uint16_t retDur = 0;            // 총 이탈 시간(초)
unsigned long lastRetTx = 0;

uint8_t alertCode = 0;
unsigned long lastHb = 0, lastResend = 0, lastPrint = 0;

// ---------- 통신 ----------
// 복귀 패킷: [0xAA][침대][0x06][초 상위][초 하위][체크섬][0x55]  (체크섬 = 앞의 네 바이트 XOR)
void sendReturnPacket(uint16_t sec) {
  uint8_t hi = sec >> 8, lo = sec & 0xFF;
  Serial1.write((uint8_t)0xAA);
  Serial1.write(BED_ID);
  Serial1.write(EVT_RETURN);
  Serial1.write(hi);
  Serial1.write(lo);
  Serial1.write((uint8_t)(BED_ID ^ EVT_RETURN ^ hi ^ lo));
  Serial1.write((uint8_t)0x55);
}

void sendPacket(uint8_t evt) {
  Serial1.write((uint8_t)0xAA);
  Serial1.write(BED_ID);
  Serial1.write(evt);
  Serial1.write((uint8_t)(BED_ID ^ evt));
  Serial1.write((uint8_t)0x55);
}

// 수신: 완성된 패킷이면 이벤트 코드를 돌려주고, 아니면 0
uint8_t receivePacket() {
  static uint8_t st = 0, bed = 0, evt = 0, chk = 0;
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    switch (st) {
      case 0: if (b == 0xAA) st = 1; break;
      case 1: bed = b; st = 2; break;
      case 2: evt = b; st = 3; break;
      case 3: chk = b; st = 4; break;
      case 4:
        st = 0;
        if (b == 0x55 && chk == (uint8_t)(bed ^ evt) && bed == BED_ID) return evt;
        break;
    }
  }
  return 0;
}

// ---------- 센서 ----------
void readWeights() {
  bedFresh = false;
  if (bedScale.is_ready()) {
    float v = bedScale.get_units(1);
    if (v > -500.0 && v < 6000.0) {            // 범위 밖 값은 접촉 불량으로 보고 버린다
      bedG = 0.5f * bedG + 0.5f * v;           // 간단한 평균 필터
      hist[histIdx] = bedG;
      histIdx = (histIdx + 1) % 10;
      bedFresh = true;
    }
  }
  if (flrScale.is_ready()) {
    float v = flrScale.get_units(1);
    if (v > -500.0 && v < 6000.0) flrG = 0.5f * flrG + 0.5f * v;
  }
}

float recentMax() {                            // 최근 약 1초(10샘플) 중 침대 최대 무게
  float m = hist[0];
  for (uint8_t i = 1; i < 10; i++) if (hist[i] > m) m = hist[i];
  return m;
}

void updateImpact(unsigned long now) {
  if (now - lastMpu < 10) return;              // 10ms마다
  lastMpu = now;
  int16_t ax, ay, az;
  mpu.getAcceleration(&ax, &ay, &az);
  float g = sqrt((float)ax * ax + (float)ay * ay + (float)az * az) / 4096.0f;   // ±8g 설정: 4096 LSB/g
  if (fabs(g - 1.0f) >= A_TH_G) { lastImpactMs = now; hasImpact = true; }
}

void updateDoor(unsigned long now) {
  bool pressed = (digitalRead(PIN_DOOR) == LOW);
  bool raw = DOOR_OPEN_WHEN_PRESSED ? pressed : !pressed;
  if (raw != doorRawLast) { doorRawLast = raw; doorChangeMs = now; }
  if (now - doorChangeMs >= DOOR_DB) doorOpen = raw;
}

// ---------- 상태 머신 ----------
void startLearning(unsigned long now) {
  state = S_LEARNING;
  learnStart = now;
  learnSum = 0;
  learnN = 0;
}

void startAway() {
  state = S_AWAY;
  doorLatched = false;
}

// 침대로 돌아왔을 때, 총 이탈 시간(초)을 간호사실에 알린다 (유실 대비 3회 전송)
void queueReturn(unsigned long now) {
  unsigned long sec = (now - leaveMs) / 1000UL;
  retDur = (sec > 65535UL) ? 65535 : (uint16_t)sec;
  retLeft = 3;
  lastRetTx = now - RET_GAP;                             // 바로 첫 번째를 보낸다
  longEpisode = false;
  Serial.print("RETURN away="); Serial.print(retDur); Serial.println("s");
}

void raiseAlert(uint8_t code, unsigned long now) {
  longEpisode = (code == EVT_LONG);
  alertCode = code;
  state = S_ALERT;
  sendPacket(code);
  lastResend = now;
}

void clearAlert() {
  alertCode = 0;
  state = S_EMPTY;
}

void fsmUpdate(unsigned long now) {
  switch (state) {

    case S_EMPTY:
      if (bedG >= W_MIN) {
        if (longEpisode) queueReturn(now);                    // 알림 해제 뒤에 돌아온 경우도 이탈 시간을 기록
        startLearning(now);
      }
      break;

    case S_LEARNING:
      if (bedG < W_MIN) { state = S_EMPTY; break; }
      if (bedFresh) {
        if (learnN == 0) { learnMin = bedG; learnMax = bedG; }
        learnSum += bedG;
        learnN++;
        if (bedG < learnMin) learnMin = bedG;
        if (bedG > learnMax) learnMax = bedG;
        float mean = learnSum / learnN;
        if ((learnMax - learnMin) > mean * LEARN_TOL * 2) {   // 아직 안정되지 않음 → 다시 측정
          learnStart = now; learnSum = 0; learnN = 0;
        }
      }
      if (learnN > 0 && now - learnStart >= T_LEARN) {
        wBase = learnSum / learnN;                            // 기준 체중 저장
        state = S_OCCUPIED;
      }
      break;

    case S_OCCUPIED:
      if (bedG < LOW_RATIO * wBase) {                         // 이탈
        leaveMs = now;
        if ((recentMax() - bedG) >= DROP_RATIO * wBase) {     // 급이탈
          state = S_FALL_CHECK;
          t0 = now;
          phase = 0;
        } else {                                              // 일반 이탈
          startAway();
        }
      }
      break;

    case S_FALL_CHECK: {
      long dt = (long)(lastImpactMs - t0);
      bool impact = hasImpact && dt >= -(long)IMP_BEFORE && dt <= (long)IMP_AFTER;
      if (phase == 0) {                                       // 1단계: 충격이 있었나
        if (impact) { phase = 1; phaseStart = now; }
        else if (now - t0 >= IMP_AFTER) startAway();          // 충격 없음 → 일반 이탈
      } else if (phase == 1) {                                // 2단계: 바닥에 무게가 나타났나
        if (flrG >= FLOOR_RATIO * wBase) { phase = 2; phaseStart = now; }
        else if (now - phaseStart >= FLOOR_WAIT) raiseAlert(EVT_SUSPECT, now);
      } else {                                                // 3단계: 바닥 무게가 T1 동안 유지되나
        if (flrG < FLOOR_RATIO * wBase) raiseAlert(EVT_SUSPECT, now);
        else if (now - phaseStart >= T1) raiseAlert(EVT_FALL, now);
      }
      break;
    }

    case S_AWAY:
      if (bedG >= W_MIN && bedG >= RETURN_RATIO * wBase) { startLearning(now); break; }   // 침대 복귀 → 초기화
      if (flrG < FLOOR_NONE * wBase && doorOpen && !doorLatched) {
        doorLatched = true;                                   // 문 열림 기억 (문이 닫혀도 유지)
        doorLatchMs = now;
      }
      if (doorLatched && now - doorLatchMs >= N_AWAY) { raiseAlert(EVT_LONG, now); break; }
      break;

    case S_ALERT:
      // 장시간 이탈 알림 중 침대로 돌아오면 알림을 끄고 총 이탈 시간을 알린다
      if (alertCode == EVT_LONG && bedG >= W_MIN && bedG >= RETURN_RATIO * wBase) {
        queueReturn(now);
        clearAlert();
        startLearning(now);
      }
      break;                                                  // 그 밖의 알림은 간호사실의 해제 신호를 기다린다
  }
}

// ---------- 시리얼 명령 (PC에서 시험용) ----------
void serialCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 't') { bedScale.tare(); flrScale.tare(); Serial.println("tare done"); }
    if (c == 'a' && state == S_ALERT) { clearAlert(); Serial.println("ACK (manual)"); }
  }
}

void debugPrint(unsigned long now) {
  if (now - lastPrint < 500) return;
  lastPrint = now;
  Serial.print(STATE_NAME[state]);
  Serial.print(" bed="); Serial.print(bedG, 0);
  Serial.print(" floor="); Serial.print(flrG, 0);
  Serial.print(" base="); Serial.print(wBase, 0);
  Serial.print(" door="); Serial.println(doorOpen ? "OPEN" : "CLOSED");
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);
  pinMode(PIN_DOOR, INPUT_PULLUP);

  bedScale.begin(PIN_BED_DT, PIN_BED_SCK);
  flrScale.begin(PIN_FLR_DT, PIN_FLR_SCK);
  bedScale.set_scale(BED_FACTOR);
  flrScale.set_scale(FLR_FACTOR);
  Serial.println("tare... (판이 비어 있어야 한다)");
  bedScale.tare();
  flrScale.tare();

  Wire.begin();
  mpu.initialize();
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_8);
  Serial.println(mpu.testConnection() ? "MPU6050 OK" : "MPU6050 FAIL");

  bool pressed0 = (digitalRead(PIN_DOOR) == LOW);
  doorRawLast = DOOR_OPEN_WHEN_PRESSED ? pressed0 : !pressed0;
  doorOpen = doorRawLast;
  Serial.println("bed node ready");
}

void loop() {
  unsigned long now = millis();

  readWeights();
  updateImpact(now);
  updateDoor(now);
  fsmUpdate(now);

  if (receivePacket() == EVT_ACK && state == S_ALERT) clearAlert();   // 간호사실 확인 버튼

  if (state == S_ALERT) {                                             // 해제될 때까지 재전송
    if (now - lastResend >= RESEND) { sendPacket(alertCode); lastResend = now; }
  } else if (now - lastHb >= HEARTBEAT) {                             // 평소에는 생존 신호
    sendPacket(EVT_ALIVE);
    lastHb = now;
  }

  if (retLeft > 0 && now - lastRetTx >= RET_GAP) {                    // 복귀 패킷 전송
    sendReturnPacket(retDur);
    retLeft--;
    lastRetTx = now;
  }

  serialCommands();
  debugPrint(now);
}
