// Arduino UNO R3, D9. Все вычисления ПИД выполняются на этой плате.
// Serial 115200, ASCII, конец команды LF. Один N на новый цикл КГ.
// До HELLO, CFG и первой команды N или MAN выход равен нулю.
// Для индикатора с резистором либо совместимого входа управления драйвера.
// Мощный светодиод нельзя питать от D9.

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

const uint8_t LED_PIN = 9;
const unsigned long BAUD = 115200;
const uint16_t RX_SIZE = 160;

struct Settings {
  float target, kp, ki, kd, tauD, bias, limit;
  uint32_t timeoutMs;
};
Settings cfg;
bool sessionOpen = false;
bool configured = false;
bool running = false;
bool hasSample = false;
uint32_t lastMs = 0;
float previousN = 0, integral = 0, derivative = 0;
uint8_t pwm = 0;
char line[RX_SIZE];
uint8_t used = 0;
bool badLine = false;

float clipValue(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

void clearPID() {
  hasSample = false;
  integral = derivative = previousN = 0;
}

void off() {
  analogWrite(LED_PIN, 0);
  pwm = 0;
  running = false;
  clearPID();
}

void fail(const __FlashStringHelper* reason) {
  off();
  configured = false;  // После ошибки нужна новая корректная конфигурация.
  Serial.print(F("ERR "));
  Serial.println(reason);
}

void checkTimeout(uint32_t now) {
  // Разность беззнаковых счётчиков корректна при переполнении millis().
  if (running && (uint32_t)(now - lastMs) >= cfg.timeoutMs) {
    off();  // Новое измерение начнёт регулирование с чистой историей.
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

void setOutput(float pct, uint32_t now) {
  // Ограничиваем уже округлённый код, чтобы даже на 1 шаг не превысить limit.
  const unsigned int top = (unsigned int)(cfg.limit * 255.0f / 100.0f);
  unsigned int code = (unsigned int)(clipValue(pct, 0, cfg.limit) * 255.0f / 100.0f + 0.5f);
  pwm = (uint8_t)(code > top ? top : code);
  analogWrite(LED_PIN, pwm);
  lastMs = now;
  running = true;
}

void configurePID() {
  Settings c;
  if (!readNumber(&c.target) || !readNumber(&c.kp) || !readNumber(&c.ki)
      || !readNumber(&c.kd) || !readNumber(&c.tauD) || !readNumber(&c.bias)
      || !readNumber(&c.limit) || !readInteger(&c.timeoutMs) || token()
      || c.target <= 0 || c.limit < 1 || c.limit > 100 || c.bias > c.limit
      || c.timeoutMs < 100 || c.timeoutMs > 60000) {
    fail(F("CFG"));
    return;
  }
  off();
  cfg = c;
  configured = true;
  Serial.println(F("OK CFG"));
}

void sample() {
  uint32_t seq;
  float n;
  if (!readInteger(&seq) || !readNumber(&n) || token()) {
    fail(F("N"));
    return;
  }
  uint32_t now = millis();
  checkTimeout(now);
  uint32_t elapsed = hasSample ? (uint32_t)(now - lastMs) : 0;
  if (hasSample && !elapsed) {
    fail(F("DT"));
    return;
  }
  float error = cfg.target - n;
  float p = cfg.kp * error;
  if (hasSample) {
    float dt = elapsed * 0.001f;
    // Производная измерения с фильтром первого порядка.
    derivative = (cfg.tauD*derivative - cfg.kd*(n - previousN)) / (cfg.tauD + dt);
    // В насыщении интегратор может двигаться только в сторону выхода из него.
    float base = cfg.bias + p + derivative;
    float delta = cfg.ki * error * dt;
    integral += clipValue(delta, fminf(0, -base-integral),
                          fmaxf(0, cfg.limit-base-integral));
  }
  float out = cfg.bias + p + integral + derivative;
  if (!isfinite(out)) {
    fail(F("MATH"));
    return;
  }
  previousN = n;
  hasSample = true;
  setOutput(out, now);
  // Подтверждение содержит номер пакета, код ШИМ и интервал в мс.
  Serial.print(F("OK N "));
  Serial.print(seq);
  Serial.print(' ');
  Serial.print(pwm);
  Serial.print(' ');
  Serial.println(elapsed);
}

void handleLine() {
  char* cmd = strtok(line, " \t");
  if (!cmd) return;
  if (!strcmp(cmd,"HELLO") && !token()) {
    off();
    configured = false;
    sessionOpen = true;
    Serial.println(F("OK ATOMPID 1"));
  } else if (!strcmp(cmd,"STOP") && !token()) {
    off();
    Serial.println(F("OK STOP"));
  } else if (!sessionOpen) {
    fail(F("HELLO"));
  } else if (!strcmp(cmd,"CFG")) {
    configurePID();
  } else if (!configured) {
    fail(F("NO_CFG"));
  } else if (!strcmp(cmd,"N")) {
    sample();
  } else if (!strcmp(cmd,"MAN")) {
    float pct;
    if (!readNumber(&pct) || token() || pct > cfg.limit) {
      fail(F("MAN"));
      return;
    }
    clearPID();
    setOutput(pct, millis());
    Serial.print(F("OK MAN "));
    Serial.println(pwm);
  } else {
    fail(F("COMMAND"));
  }
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  off();
  Serial.begin(BAUD);
  Serial.println(F("READY ATOMPID 1"));
}

void loop() {
  checkTimeout(millis());
  // Не ждём полной строки в блокирующем readStringUntil().
  if (Serial.available() <= 0) return;
  int b = Serial.read();
  if (b == '\n') {
    line[used] = 0;
    if (badLine) fail(F("FRAME"));
    else if (used) handleLine();
    used = 0;
    badLine = false;
  } else if (b != '\r') {
    if ((b < 32 && b != '\t') || b > 126 || used >= RX_SIZE-1) {
      if (!badLine) off();
      badLine = true;
    } else if (!badLine) {
      line[used++] = (char)b;
    }
  }
}
