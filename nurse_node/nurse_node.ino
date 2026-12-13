// nurse_node.ino : 간호사실 노드 (Arduino Mega 2560)
// 병상 노드의 패킷을 받아 LCD·부저·LED로 알리고, 확인 버튼으로 해제하며,
// RTC 시각과 함께 로그(시리얼, microSD)를 남긴다.
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <LiquidCrystal_I2C.h>
#include <RTClib.h>

// ===== 핀 =====
const uint8_t PIN_BTN = 2;                 // 확인 버튼 (눌림 = LOW)
const uint8_t PIN_BUZZER = 8;
const uint8_t PIN_LED_RED = 9, PIN_LED_BLUE = 10;
const uint8_t PIN_SD_CS = 53;
const bool BUZZER_ACTIVE_HIGH = false;     // Low 트리거 부저 모듈 (I/O가 LOW일 때 울림)

// ===== 설정값 =====
const uint8_t LCD_ADDR = 0x27;             // 안 나오면 0x3F로 바꾼다
const unsigned long T_LOST = 15000UL;      // 이 시간 동안 수신이 없으면 통신 끊김
const unsigned long BTN_DB = 30UL;         // 버튼 디바운스
const unsigned long T_ACK_GRACE = 10000UL; // 해제 직후 같은 알림이 오면 재경보 대신 해제를 다시 보낸다
const unsigned long LCD_PERIOD = 500UL;

// ===== 이벤트 코드 =====
const uint8_t EVT_ALIVE = 1, EVT_FALL = 2, EVT_SUSPECT = 3, EVT_LONG = 4, EVT_ACK = 5, EVT_RETURN = 6;

// 알림 단계: 0 정상, 1 장시간 외출, 2 낙상 의심, 3 낙상(긴급)
const char* LEVEL_TEXT[] = {"NORMAL", "LONG AWAY", "SUSPECT", "FALL!"};

LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);
RTC_DS3231 rtc;
bool sdOk = false;

uint8_t alertLevel = 0, alertBed = 0, lastAckLevel = 0;
unsigned long alertStart = 0, lastAckMs = 0, lastRx = 0, lastLcd = 0;
bool hasAck = false, commLost = false;
bool hasRet = false;                       // 복귀 패킷을 받은 적이 있는가
unsigned long lastRetMs = 0, retShowUntil = 0;
uint16_t retSec = 0;                       // 마지막으로 받은 총 이탈 시간(초)

bool btnRawLast = HIGH, btnStable = HIGH;
unsigned long btnChangeMs = 0;

// ---------- 시각·로그 ----------
void logEvent(uint8_t bed, const char* type, const char* info) {
  DateTime t = rtc.now();
  char line[64];
  snprintf(line, sizeof(line), "%04d-%02d-%02d,%02d:%02d:%02d,%u,%s,%s",
           t.year(), t.month(), t.day(), t.hour(), t.minute(), t.second(), bed, type, info);
  Serial.println(line);                                  // 1단계: 시리얼
  if (sdOk) {                                            // 2단계: microSD
    File f = SD.open("LOG.CSV", FILE_WRITE);
    if (f) { f.println(line); f.close(); }
  }
}

// ---------- 통신 ----------
void sendPacket(uint8_t bed, uint8_t evt) {
  Serial1.write((uint8_t)0xAA);
  Serial1.write(bed);
  Serial1.write(evt);
  Serial1.write((uint8_t)(bed ^ evt));
  Serial1.write((uint8_t)0x55);
}

// 완성된 올바른 패킷이면 true
// 일반 패킷: [AA][침대][이벤트][체크섬][55]  /  복귀 패킷(0x06): [AA][침대][06][초 상위][초 하위][체크섬][55]
bool receivePacket(uint8_t &bed, uint8_t &evt, uint16_t &sec) {
  static uint8_t st = 0, b1 = 0, e1 = 0, hi = 0, lo = 0, c1 = 0;
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    switch (st) {
      case 0: if (b == 0xAA) st = 1; break;
      case 1: b1 = b; st = 2; break;
      case 2: e1 = b; st = (e1 == EVT_RETURN) ? 3 : 6; break;
      case 3: hi = b; st = 4; break;
      case 4: lo = b; st = 5; break;
      case 5: c1 = b; st = 7; break;
      case 6: c1 = b; st = 8; break;
      case 7:                                              // 복귀 패킷의 끝
        st = 0;
        if (b == 0x55 && c1 == (uint8_t)(b1 ^ e1 ^ hi ^ lo)) { bed = b1; evt = e1; sec = ((uint16_t)hi << 8) | lo; return true; }
        break;
      case 8:                                              // 일반 패킷의 끝
        st = 0;
        if (b == 0x55 && c1 == (uint8_t)(b1 ^ e1)) { bed = b1; evt = e1; sec = 0; return true; }
        break;                                             // 오류 패킷은 버린다
    }
  }
  return false;
}

// ---------- 알림 처리 ----------
void raiseLevel(uint8_t bed, uint8_t level, unsigned long now) {
  if (alertLevel == 0) {
    // 방금 해제한 같은 알림이 재전송되어 온 것이면, 다시 울리지 않고 해제 신호만 다시 보낸다
    if (hasAck && (now - lastAckMs) < T_ACK_GRACE && level == lastAckLevel) {
      sendPacket(bed, EVT_ACK);
      return;
    }
    alertLevel = level; alertBed = bed; alertStart = now;
    logEvent(bed, "EVENT", LEVEL_TEXT[level]);
  } else if (level > alertLevel) {                       // 더 높은 알림으로 올린다
    alertLevel = level; alertStart = now;
    logEvent(bed, "EVENT", LEVEL_TEXT[level]);
  }                                                      // 같거나 낮은 알림(재전송)은 무시
}

void handleEvent(uint8_t bed, uint8_t evt, uint16_t sec, unsigned long now) {
  lastRx = now;
  if (commLost) { commLost = false; logEvent(bed, "LINK", "RESTORED"); }
  switch (evt) {
    case EVT_ALIVE:   break;
    case EVT_LONG:    raiseLevel(bed, 1, now); break;
    case EVT_SUSPECT: raiseLevel(bed, 2, now); break;
    case EVT_FALL:    raiseLevel(bed, 3, now); break;
    case EVT_RETURN: {                                     // 침대 복귀 + 총 이탈 시간
      if (hasRet && (now - lastRetMs) < 2000UL) break;     // 같은 복귀 패킷이 반복되어 오는 것은 무시
      hasRet = true; lastRetMs = now; retSec = sec;
      char info[24];
      snprintf(info, sizeof(info), "away %us", sec);
      logEvent(bed, "RETURN", info);
      if (alertLevel == 1) {                               // 장시간 이탈 알림이 울리고 있었다면 끈다
        alertLevel = 0;
        lastAckLevel = 1; lastAckMs = now; hasAck = true;
      }
      retShowUntil = now + 5000UL;
      break;
    }
    default: break;
  }
}

void acknowledge(unsigned long now) {
  if (alertLevel == 0) return;
  char info[24];
  snprintf(info, sizeof(info), "elapsed %lus", (now - alertStart) / 1000UL);
  logEvent(alertBed, "ACK", info);
  sendPacket(alertBed, EVT_ACK);                         // 병상 노드의 알림도 해제
  lastAckLevel = alertLevel; lastAckMs = now; hasAck = true;
  alertLevel = 0;
}

// ---------- 입력 ----------
void updateButton(unsigned long now) {
  bool raw = digitalRead(PIN_BTN);
  if (raw != btnRawLast) { btnRawLast = raw; btnChangeMs = now; }
  if (now - btnChangeMs >= BTN_DB && raw != btnStable) {
    btnStable = raw;
    if (btnStable == LOW) acknowledge(now);              // 눌린 순간 한 번만
  }
}

// ---------- 출력 ----------
void setOutputs(bool buzzer, bool red, bool blue) {
  digitalWrite(PIN_BUZZER, (buzzer == BUZZER_ACTIVE_HIGH) ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, red ? HIGH : LOW);
  digitalWrite(PIN_LED_BLUE, blue ? HIGH : LOW);
}

// 알림 종류마다 출력이 다르다: 낙상 = 부저, 낙상 의심 = 빨강 LED, 장시간 이탈 = 파랑 LED
void updateOutputs(unsigned long now) {
  switch (alertLevel) {
    case 3: { bool on = (now % 400) < 200;  setOutputs(on, false, false); break; }   // 낙상: 부저 0.2초/0.2초
    case 2: { bool on = (now % 1000) < 500; setOutputs(false, on, false); break; }   // 낙상 의심: 빨강 LED 0.5초/0.5초
    case 1: setOutputs(false, false, true); break;                                   // 장시간 이탈: 파랑 LED 계속 켜짐
    default: setOutputs(false, false, false);
  }
}

void updateLcd(unsigned long now) {
  if (now - lastLcd < LCD_PERIOD) return;
  lastLcd = now;
  DateTime t = rtc.now();
  char l1[17], l2[17], tmp[20];

  if (alertLevel == 0 && now < retShowUntil) {           // 복귀 직후 5초간 총 이탈 시간을 보여 준다
    snprintf(tmp, sizeof(tmp), "BED1 RETURNED");
    snprintf(l2, sizeof(l2), "AWAY %02u:%02u", retSec / 60, retSec % 60);
  } else if (alertLevel > 0) {
    snprintf(tmp, sizeof(tmp), "BED%u %s", alertBed, LEVEL_TEXT[alertLevel]);
    unsigned long s = (now - alertStart) / 1000UL;
    snprintf(l2, sizeof(l2), "%02d:%02d:%02d +%02lu:%02lu", t.hour(), t.minute(), t.second(), s / 60, s % 60);
  } else if (commLost) {
    snprintf(tmp, sizeof(tmp), "NO LINK");
    snprintf(l2, sizeof(l2), "%02d:%02d:%02d", t.hour(), t.minute(), t.second());
  } else {
    snprintf(tmp, sizeof(tmp), "BED1 NORMAL");
    snprintf(l2, sizeof(l2), "%04d-%02d-%02d %02d:%02d", t.year(), t.month(), t.day(), t.hour(), t.minute());
  }
  snprintf(l1, sizeof(l1), "%-16s", tmp);                // 남은 칸은 공백으로 채워 이전 글자를 지운다
  lcd.setCursor(0, 0); lcd.print(l1);
  char l2p[17];
  snprintf(l2p, sizeof(l2p), "%-16s", l2);
  lcd.setCursor(0, 1); lcd.print(l2p);
}

// SD 카드에 저장된 기록 전체를 시리얼 모니터에 출력한다
void dumpLog() {
  Serial.println("===== LOG.CSV (날짜,시각,침대,종류,내용) =====");
  if (!sdOk) {
    Serial.println("SD 카드를 쓸 수 없습니다.");
  } else {
    File f = SD.open("LOG.CSV");
    if (!f) {
      Serial.println("저장된 기록이 없습니다.");
    } else {
      while (f.available()) Serial.write(f.read());
      f.close();
    }
  }
  Serial.println("===== 끝 =====");
}

// SD 카드의 기록 파일을 지운다 (새 기록은 다음 이벤트부터 다시 쌓인다)
void clearLog() {
  if (!sdOk) { Serial.println("SD 카드를 쓸 수 없습니다."); return; }
  if (SD.exists("LOG.CSV")) SD.remove("LOG.CSV");
  Serial.println("기록 초기화 완료");
  logEvent(0, "LOG", "cleared");
}

// 시계 맞추기: 시리얼 모니터에 T2026-12-12 15:52:00 처럼 입력하고 전송한다
void setTimeFromSerial() {
  char buf[24];
  uint8_t n = 0;
  unsigned long t = millis();
  while (millis() - t < 1500UL && n < sizeof(buf) - 1) {
    if (Serial.available()) {
      char ch = Serial.read();
      if (ch == '\n' || ch == '\r') { if (n > 0) break; else continue; }
      buf[n++] = ch;
    }
  }
  buf[n] = 0;
  int Y, M, D, h, m, sec;
  if (sscanf(buf, "%d-%d-%d %d:%d:%d", &Y, &M, &D, &h, &m, &sec) == 6) {
    rtc.adjust(DateTime(Y, M, D, h, m, sec));
    logEvent(0, "CLOCK", "set");
  } else {
    Serial.println("형식 오류. 예: T2026-12-12 15:52:00");
  }
}

// 시리얼 모니터에서 입력해 시험한다
//   T날짜 시각 : 시계 맞추기 (예: T2026-12-12 15:52:00)
//   1 : 저장된 기록 전체 보기
//   C : 저장된 기록 전체 삭제 (대문자 C)
//   2 낙상, 3 낙상 의심, 4 장시간 이탈, 5 복귀(이탈 75초) : 가짜 패킷
void serialTest(unsigned long now) {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'T' || c == 't') { setTimeFromSerial(); continue; }
    if (c == 'C') { clearLog(); continue; }
    if (c == '1') dumpLog();
    if (c >= '2' && c <= '4') handleEvent(1, c - '0', 0, now);
    if (c == '5') handleEvent(1, EVT_RETURN, 75, now);
  }
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_BLUE, OUTPUT);
  setOutputs(false, false, false);

  Wire.begin();
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0); lcd.print("Nurse node");

  if (!rtc.begin()) { Serial.println("RTC not found"); lcd.setCursor(0, 1); lcd.print("RTC ERR"); }
  else if (rtc.lostPower()) rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));   // 전원이 나갔으면 컴파일 시각으로

  pinMode(PIN_SD_CS, OUTPUT);
  sdOk = SD.begin(PIN_SD_CS);
  Serial.println(sdOk ? "SD OK" : "SD FAIL");
  if (!sdOk) { lcd.setCursor(0, 1); lcd.print("SD ERR"); }
  delay(1500);
  lcd.clear();

  lastRx = millis();
  logEvent(0, "BOOT", sdOk ? "sd ok" : "sd fail");
}

void loop() {
  unsigned long now = millis();

  uint8_t bed, evt;
  uint16_t sec;
  while (receivePacket(bed, evt, sec)) handleEvent(bed, evt, sec, now);

  if (!commLost && now - lastRx > T_LOST) {              // 통신 끊김
    commLost = true;
    logEvent(1, "LINK", "LOST");
  }

  updateButton(now);
  updateOutputs(now);
  updateLcd(now);
  serialTest(now);
}
