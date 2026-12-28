// AtomPI D11, на основе 4.2. Arduino UNO R3 (ATmega328P). Протокол ATOMPI 4, USB Serial 115200.
//
// Путь одного измерения: handleLine -> onSample -> calculatePI -> setPWM.
// Для изменения закона регулирования начните с calculatePI.
// Время между кадрами измеряется для статуса. В расчёт Ki оно не входит.

// Вход разрешения D11 (ICSP 4, PB3), общий GND (ICSP 6).
// HIGH разрешает ШИМ, LOW гасит выход даже в режиме Base.
// Внешний резистор 10 кОм от D11 к GND. Для активного высокого входа драйвера.
// ШИМ D9 стандартной частоты, фаза таймера с D11 не синхронизируется.
#include <Arduino.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

#if !defined(__AVR_ATmega328P__)
#error "Select an Arduino UNO R3 with ATmega328P"
#endif
#include <math.h>
#include <stdlib.h>
#include <string.h>

// 1. Параметры и состояние -------------------------------------------------

const uint8_t LED_PIN = 9;
const uint8_t TRIGGER_PIN = 11;  // D11 = PB3 = PCINT3. При смене пина нужны другие регистры.
const uint8_t PWM_MAX = 255;
const uint32_t LINK_TIMEOUT_MS = 2500;  // пауза во всех командах, включая PING
const uint8_t RX_SIZE = 144;            // длина строки с завершающим нулём

struct Settings {
  float target;        // уставка, атомы
  float kp;            // коды ШИМ на атом
  float ki;            // коды ШИМ на атом за один кадр
  uint32_t base;       // ручной ШИМ и начальное значение интегратора
  uint32_t timeoutMs;  // максимальная пауза между измерениями при Lock
};

enum Mode {
  OFF,      // D9 выключен, ожидаем подключения и настройки
  BASE,     // ручной ШИМ, измерения не влияют на выход
  ARMED,    // Lock включён, ждём первый кадр
  ACTIVE,   // ПИ работает
  NO_DATA   // истёк Timeout, Lock остаётся включённым
};

Settings cfg;
Mode mode = OFF;
float integral = 0;
volatile uint8_t requestedPWM = 0;  // Последняя команда от Base или ПИ
volatile uint8_t pwm = 0;           // Код, заданный D9 с учётом D11, для ответа ПК

bool sessionOpen = false;
uint32_t lastLink = 0;
uint32_t lastSample = 0;

// 2. Расчёт ПИ и управление выходом ---------------------------------------

// Один шаг ПИ с первого кадра. Возвращает код ШИМ до округления.
// integral хранит дробную часть между вызовами, даже если ШИМ не изменился.
float calculatePI(float atomCount) {
  const float error = cfg.target - atomCount;
  const float proportional = cfg.kp * error;
  const float requestedStep = cfg.ki * error;

  // Какое приращение I допустимо при текущем P?
  // Если P + I уже выше 255, разрешаем только уменьшение I.
  // Если P + I ниже нуля, разрешаем только увеличение I.
  const float outputBeforeStep = proportional + integral;
  const float minStep = fminf(0.0f, -outputBeforeStep);
  const float maxStep = fmaxf(0.0f, PWM_MAX - outputBeforeStep);
  const float limitedStep = constrain(requestedStep, minStep, maxStep);

  integral += limitedStep;
  return proportional + integral;
}

// Единственное место записи на D9. Вызывается при запрещённых прерываниях.
void applyTrigger() {
  const bool enabled = (PINB & _BV(PB3)) != 0;
  const uint8_t output = enabled ? requestedPWM : 0;
  analogWrite(LED_PIN, output);
  pwm = output;
}

// Любое изменение D11, включая спад. ПИ, Serial и таймеры здесь не трогаем.
ISR(PCINT0_vect) {
  applyTrigger();
}

void setupTrigger() {
  pinMode(TRIGGER_PIN, INPUT);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    PCMSK0 |= _BV(PCINT3);  // Разрешить отслеживание D11
    PCIFR = _BV(PCIF0);     // Сбросить прежний флаг группы B
    PCICR |= _BV(PCIE0);    // Разрешить прерывание группы B
    applyTrigger();         // Учесть исходный уровень до первого изменения
  }
}

// При LOW запоминаем новую команду до открытия окна, выход остаётся нулевым.
void setPWM(float code) {
  const float bounded = constrain(code, 0.0f, (float)PWM_MAX);
  const uint8_t next = (uint8_t)(bounded + 0.5f);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    requestedPWM = next;
    applyTrigger();
  }
}

// Обработать свежее N. Результат — интервал для ответа ПК, в миллисекундах.
uint32_t onSample(float atomCount, uint32_t now) {
  if (mode == BASE) return 0;

  uint32_t intervalMs = 0;
  if (mode == ARMED || mode == NO_DATA) {
    // Начальное состояние до первой коррекции после Lock или Timeout.
    integral = cfg.base;
    mode = ACTIVE;
  } else {
    intervalMs = now - lastSample;
  }

  // Каждый принятый кадр при Lock даёт ровно один шаг ПИ, включая первый.
  setPWM(calculatePI(atomCount));
  lastSample = now;
  return intervalMs;
}

// 3. Смена режима и два независимых тайм-аута ------------------------------

// Снятие Lock всегда возвращает Base. Повторный LOCK 1 не сбрасывает ПИ.
void setLock(bool enabled, uint32_t now) {
  if (!enabled) {
    mode = BASE;
    integral = 0;
    setPWM(cfg.base);
  } else if (mode == BASE) {
    mode = ARMED;
    lastSample = now;  // запустить ожидание первого измерения
    integral = cfg.base;
    setPWM(integral);
  }
}

// Полная остановка при STOP, потере связи или ошибке протокола.
void shutdownPI() {
  mode = OFF;
  sessionOpen = false;
  integral = 0;
  setPWM(0);
}

// Разность беззнаковых счётчиков корректна при переполнении millis().
void watchdog(uint32_t now) {
  if (sessionOpen && now - lastLink >= LINK_TIMEOUT_MS) {
    shutdownPI();
    return;
  }

  const bool waitingForData = (mode == ARMED || mode == ACTIVE);
  if (waitingForData && now - lastSample >= cfg.timeoutMs) {
    mode = NO_DATA;
    integral = 0;
    setPWM(0);
  }
}

// 4. Чтение аргументов Serial ----------------------------------------------

// Следующее слово текущей строки. NULL означает конец строки.
char* token() {
  return strtok(NULL, " \t");
}

// Прочитать конечное неотрицательное число. При ошибке dest не меняется.
bool readNumber(float* dest) {
  char* text = token();
  if (!text || !*text) return false;

  char* end = NULL;
  const double value = strtod(text, &end);
  if (end == text || *end != 0) return false;
  if (!isfinite(value) || value < 0 || value > 1e15) return false;

  *dest = (float)value;
  return true;
}

// Прочитать целое 0…60000. У отдельных команд диапазон уже.
bool readInteger(uint32_t* dest) {
  char* text = token();
  if (!text || !*text) return false;

  uint32_t value = 0;
  for (; *text; ++text) {
    if (*text < '0' || *text > '9') return false;
    value = value * 10UL + (*text - '0');
    if (value > 60000UL) return false;
  }

  *dest = value;
  return true;
}

// 5. Команды и ответы ------------------------------------------------------

// Сообщить причину остановки. Строки F(...) хранятся во флеш-памяти UNO.
void fail(const __FlashStringHelper* reason) {
  shutdownPI();
  Serial.print(F("ERR "));
  Serial.println(reason);
}

// Ответ: OK <команда> <номер пакета> <режим> <код ШИМ> <интервал в мс>.
void reply(const char* command, uint32_t sequence, uint32_t intervalMs) {
  Serial.print(F("OK "));
  Serial.print(command);
  Serial.print(' ');
  Serial.print(sequence);
  Serial.print(' ');
  switch (mode) {
    case BASE:    Serial.print(F("BASE"));    break;
    case ARMED:   Serial.print(F("ARMED"));   break;
    case ACTIVE:  Serial.print(F("PI"));      break;
    case NO_DATA: Serial.print(F("TIMEOUT")); break;
    case OFF:     Serial.print(F("OFF"));     break;
  }
  Serial.print(' ');
  Serial.print(pwm);
  Serial.print(' ');
  Serial.println(intervalMs);
}

// CFG target kp ki base timeoutMs. Применить весь набор после проверки.
bool configurePI() {
  Settings next;
  const bool parsed = readNumber(&next.target) && readNumber(&next.kp)
                   && readNumber(&next.ki) && readInteger(&next.base)
                   && readInteger(&next.timeoutMs);

  if (!parsed || token() || next.target <= 0 ||
      next.base > PWM_MAX || next.timeoutMs < 100) {
    fail(F("CFG"));
    return false;
  }

  if (mode != OFF && mode != BASE) {
    // Пока Lock включён, отклонить правку без остановки текущего опыта.
    Serial.println(F("ERR LOCKED"));
    return false;
  }

  cfg = next;
  mode = BASE;
  setPWM(cfg.base);
  return true;
}

// Разобрать одну полную строку. PING подтверждает связь без нового N.
void handleLine(char* line) {
  char* command = strtok(line, " \t");
  if (!command) return;

  if (strcmp(command, "STOP") == 0 && !token()) {
    shutdownPI();
    Serial.println(F("OK STOP"));
    return;
  }
  if (strcmp(command, "HELLO") == 0 && !token()) {
    shutdownPI();
    sessionOpen = true;
    lastLink = millis();
    Serial.println(F("OK ATOMPI 4"));
    return;
  }

  const uint32_t now = millis();
  watchdog(now);
  if (!sessionOpen) {
    fail(F("HELLO"));
    return;
  }

  uint32_t sequence = 0;
  uint32_t intervalMs = 0;
  if (strcmp(command, "CFG") == 0) {
    if (!configurePI()) return;
  } else if (mode == OFF) {
    fail(F("NO_CFG"));
    return;
  } else if (strcmp(command, "LOCK") == 0) {
    uint32_t enabled;
    if (!readInteger(&enabled) || enabled > 1 || token()) {
      fail(F("LOCK"));
      return;
    }
    setLock(enabled == 1, now);
  } else if (strcmp(command, "N") == 0) {
    float atomCount;
    if (!readInteger(&sequence) || !readNumber(&atomCount) || token()) {
      fail(F("N"));
      return;
    }
    intervalMs = onSample(atomCount, now);
  } else if (strcmp(command, "PING") != 0 || token()) {
    fail(F("COMMAND"));
    return;
  }

  lastLink = now;
  reply(command, sequence, intervalMs);
}

// 6. Главный цикл Arduino --------------------------------------------------

// Накапливать по одному байту. При переполнении выключить D9 и дождаться LF.
void receiveByte(int value) {
  static char line[RX_SIZE];
  static uint8_t used = 0;
  static bool badLine = false;

  if (value == '\r') return;
  if (value == '\n') {
    line[used] = 0;
    if (badLine) fail(F("FRAME"));
    else if (used) handleLine(line);
    used = 0;
    badLine = false;
    return;
  }

  if (badLine) return;
  const bool printable = (value >= 32 && value <= 126) || value == '\t';
  if (!printable || used >= RX_SIZE - 1) {
    shutdownPI();
    badLine = true;
    return;
  }
  line[used++] = (char)value;
}

// После сброса выход выключен до получения HELLO и CFG.
void setup() {
  pinMode(LED_PIN, OUTPUT);
  shutdownPI();
  setupTrigger();
  Serial.begin(115200);
  Serial.println(F("READY ATOMPI 4"));
}

// Не ждём завершения строки в блокирующем чтении: таймеры работают постоянно.
void loop() {
  watchdog(millis());
  if (Serial.available() > 0) receiveByte(Serial.read());
}
