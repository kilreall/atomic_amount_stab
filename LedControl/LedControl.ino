// Arduino Uno R3. Только для индикаторного светодиода.
// D9 -> резистор 330 Ом -> анод светодиода. Катод -> GND.
// В мониторе порта выберите 9600 бод и перевод строки (LF).
// Отправляйте целые числа от 0 до 100 без знака процента.
// При запуске и после сброса светодиод выключен.

const int ledPin = 9;
int percent = 0;
int digits = 0;
bool invalid = false;

void setup() {
  pinMode(ledPin, OUTPUT);
  analogWrite(ledPin, 0);
  Serial.begin(9600);
  Serial.println("READY 0-100");
}

void loop() {
  if (Serial.available() == 0) return;
  int c = Serial.read();

  if (c == '\n' || c == '\r') {
    if (invalid || percent > 100) {
      Serial.println("ERROR: enter 0-100");
    } else if (digits > 0) {
      // Переводим проценты в диапазон 0...255 с округлением.
      int pwm = (percent * 255 + 50) / 100;
      analogWrite(ledPin, pwm);
      Serial.print("OK ");
      Serial.print(percent);
      Serial.print("% PWM=");
      Serial.println(pwm);
    }
    percent = 0;
    digits = 0;
    invalid = false;
  } else if (c >= '0' && c <= '9' && digits < 3) {
    percent = percent * 10 + (c - '0');
    digits++;
  } else {
    invalid = true;
  }
}
