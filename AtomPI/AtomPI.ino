// UNO R3 | AtomPI v3 | USB Serial 115200 | активный высокий ШИМ D9
// Один новый пакет N соответствует одному шагу. Ki задан на кадр.
#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

const uint8_t LED_PIN = 9;
const uint32_t LINK_MS = 2500;  // отдельный контроль соединения с ПК
const uint8_t RX_SIZE = 144;
struct Settings {
  float target, kp, ki, base;
  uint32_t timeoutMs;
};
Settings cfg;
enum Mode { OFF, BASE, ARMED, ACTIVE, NO_DATA };
Mode mode = OFF;
bool sessionOpen = false;
float integral = 0;
uint8_t pwm = 0;
uint32_t lastLink = 0, lastSample = 0;
char line[RX_SIZE];
uint8_t used = 0;
bool badLine = false;

void output(float pct) {
  pct = fminf(100.0f, fmaxf(0.0f, pct));
  pwm = (uint8_t)(pct * 255.0f / 100.0f + 0.5f);
  analogWrite(LED_PIN, pwm);
}

void shutdownPI() {
  mode = OFF;
  sessionOpen = false;
  integral = 0;
  output(0);
}

void fail(const __FlashStringHelper* reason) {
  shutdownPI();
  Serial.print(F("ERR "));
  Serial.println(reason);
}

void watchdog(uint32_t now) {
  if (sessionOpen && (uint32_t)(now - lastLink) >= LINK_MS) {
    shutdownPI();
  } else if ((mode == ARMED || mode == ACTIVE) &&
             (uint32_t)(now - lastSample) >= cfg.timeoutMs) {
    mode = NO_DATA;
    integral = 0;
    output(0);
  }
}

char* token() {
  return strtok(NULL, " \t");
}

bool readNumber(float* dest) {
  char* text = token();
  if (!text || !*text) return false;
  char* end = NULL;
  double x = strtod(text, &end);
  if (end == text || *end != 0 || !isfinite(x) || x < 0 || x > 1e15) return false;
  *dest = (float)x;
  return true;
}

bool readInteger(uint32_t* dest) {
  char* text = token();
  if (!text || !*text) return false;
  uint32_t v = 0;
  for (; *text; ++text) {
    if (*text < '0' || *text > '9') return false;
    v = v*10UL + (*text-'0');
    if (v > 60000UL) return false;
  }
  *dest = v;
  return true;
}

// Статус подтверждает реальный код, переданный в analogWrite.
void reply(const char* cmd, uint32_t seq, uint32_t dt) {
  Serial.print(F("OK "));
  Serial.print(cmd);
  Serial.print(' ');
  Serial.print(seq);
  Serial.print(' ');
  switch (mode) {
    case BASE: Serial.print(F("BASE")); break;
    case ARMED: Serial.print(F("ARMED")); break;
    case ACTIVE: Serial.print(F("PI")); break;
    case NO_DATA: Serial.print(F("TIMEOUT")); break;
    default: Serial.print(F("OFF"));
  }
  Serial.print(' ');
  Serial.print(pwm);
  Serial.print(' ');
  Serial.println(dt);
}

void onSample(float n, uint32_t now, uint32_t* dt) {
  if (mode == BASE) return;  // Только наблюдение.
  if (mode == ARMED || mode == NO_DATA) {
    integral = cfg.base;     // I1 = Base, только при старте или после тайм-аута.
    output(integral);        // u1 = I1, без пропорционального скачка.
    mode = ACTIVE;
  } else {
    *dt = now - lastSample;  // Используется только для индикации.
    float error = cfg.target - n;
    float p = cfg.kp * error;
    // Ограничиваем приращение интеграла в насыщении. Обратный ход разрешён.
    float u = p + integral;
    float step = cfg.ki * error;
    integral += fminf(fmaxf(step, fminf(0.0f, -u)), fmaxf(0.0f, 100.0f - u));
    output(p + integral);
  }
  lastSample = now;
}

void handleLine() {
  char* cmd = strtok(line, " \t");
  if (!cmd) return;
  if (!strcmp(cmd, "STOP") && !token()) {
    shutdownPI();
    Serial.println(F("OK STOP"));
    return;
  }
  if (!strcmp(cmd, "HELLO") && !token()) {
    shutdownPI();
    sessionOpen = true;
    lastLink = millis();
    Serial.println(F("OK ATOMPI 3"));
    return;
  }
  uint32_t now = millis();
  watchdog(now);
  if (!sessionOpen) { fail(F("HELLO")); return; }
  uint32_t seq = 0, dt = 0;
  if (!strcmp(cmd, "CFG")) {
    Settings c;
    if (!readNumber(&c.target) || !readNumber(&c.kp) || !readNumber(&c.ki)
        || !readNumber(&c.base) || !readInteger(&c.timeoutMs) || token()
        || c.target <= 0 || c.base > 100 || c.timeoutMs < 100) {
      fail(F("CFG")); return;
    }
    if (mode != OFF && mode != BASE && c.base != cfg.base) {
      fail(F("BASE_LOCKED")); return;
    }
    cfg = c;
    if (mode == OFF || mode == BASE) {
      mode = BASE;
      output(cfg.base);
    } else {
      // При Ki = 0 интегратор хранит своё значение. CFG его не сбрасывает.
      watchdog(now);          // Настройки не продлевают срок измерения.
    }
  } else if (mode == OFF) {
    fail(F("NO_CFG")); return;
  } else if (!strcmp(cmd, "LOCK")) {
    uint32_t on;
    if (!readInteger(&on) || on > 1 || token()) { fail(F("LOCK")); return; }
    if (!on) {
      mode = BASE;
      integral = 0;
      output(cfg.base);      // В том числе после TIMEOUT.
    } else if (mode == BASE) {
      mode = ARMED;
      lastSample = now;
      integral = cfg.base;
      output(integral);
    }
  } else if (!strcmp(cmd, "N")) {
    float n;
    if (!readInteger(&seq) || !readNumber(&n) || token()) { fail(F("N")); return; }
    onSample(n, now, &dt);
  } else if (strcmp(cmd, "PING") || token()) {
    fail(F("COMMAND")); return;
  }
  lastLink = now;
  reply(cmd, seq, dt);
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  shutdownPI();
  Serial.begin(115200);
  Serial.println(F("READY ATOMPI 3"));
}

void loop() {
  watchdog(millis());
  if (Serial.available() <= 0) return;
  int b = Serial.read();
  if (b == '\n') {
    line[used] = 0;
    if (badLine) fail(F("FRAME"));
    else if (used) handleLine();
    used = 0;
    badLine = false;
  } else if (b != '\r') {
    if ((b < 32 && b != '\t') || b > 126 || used >= RX_SIZE - 1) {
      if (!badLine) shutdownPI();
      badLine = true;
    } else if (!badLine) {
      line[used++] = (char)b;
    }
  }
}
