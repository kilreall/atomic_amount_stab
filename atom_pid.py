"""Связь обработчика КГ с UNO R3. Python 3.8+, python -m pip install pyserial.

Перед циклом: led = AtomPID()
После каждого нового измерения: state = led.send_atoms(N)
При выходе в finally: led.close()
Вместо явного close() можно использовать with AtomPID() as led.
"""
import argparse
import json
import math
import time
from pathlib import Path
from typing import NamedTuple

import serial
from serial.tools import list_ports


DEFAULT_CONFIG = Path(__file__).with_name("atom_pid.json")
FIELDS = ("target", "kp", "ki", "kd", "tau_d", "bias_pct", "limit_pct")


class Reply(NamedTuple):
    pwm: int
    dt_ms: int

    @property
    def pwm_pct(self):
        return self.pwm * 100.0 / 255.0


def _number(value, name):
    if isinstance(value, (str, bytes, bool)):
        raise ValueError(f"{name} должно быть числом")
    x = float(value)
    if not math.isfinite(x) or not 0 <= x <= 1e15:
        raise ValueError(f"{name} вне диапазона 0…1e15")
    return x


def _config(text):
    cfg = json.loads(text)
    keys = set(FIELDS) | {"port", "timeout_ms"}
    if not isinstance(cfg, dict) or set(cfg) != keys:
        raise ValueError("Нужны ровно эти поля JSON: " + ", ".join(sorted(keys)))
    if not isinstance(cfg["port"], str) or not cfg["port"].strip():
        raise ValueError("Укажите port, например auto или COM4")
    cfg["port"] = cfg["port"].strip()
    for name in FIELDS:
        cfg[name] = _number(cfg[name], name)
    if cfg["target"] <= 0 or not 1 <= cfg["limit_pct"] <= 100:
        raise ValueError("Нужны target > 0 и limit_pct от 1 до 100")
    if cfg["bias_pct"] > cfg["limit_pct"]:
        raise ValueError("bias_pct больше limit_pct")
    if type(cfg["timeout_ms"]) is not int or not 100 <= cfg["timeout_ms"] <= 60000:
        raise ValueError("timeout_ms должно быть целым от 100 до 60000 мс")
    return cfg


def _port(name):
    if name.lower() != "auto":
        return name
    ports = [p.device for p in list_ports.comports()
             if p.vid in (0x2341, 0x2A03) and p.pid in (0x0043, 0x0001)]
    if len(ports) != 1:
        raise RuntimeError(f"Найдено UNO: {ports}. Укажите port в JSON вручную.")
    return ports[0]


class AtomPID:
    """Один экземпляр на весь опыт. Вызывайте из одного потока."""
    def __init__(self, config_path=DEFAULT_CONFIG):
        self.path = Path(config_path)
        self._text = self.path.read_text(encoding="utf-8-sig")
        self._cfg = _config(self._text)
        self._seq = 0
        self.port = _port(self._cfg["port"])
        self._link = serial.Serial(self.port, 115200, timeout=0.15, write_timeout=0.15)
        try:
            # При открытии порта UNO обычно перезагружается.
            deadline = time.monotonic() + 2.5
            while time.monotonic() < deadline:
                if self._link.read_until(size=160).strip() == b"READY ATOMPID 1":
                    break
            self._link.reset_input_buffer()
            self._request("HELLO", "OK ATOMPID 1")
            self._configure(self._cfg)
        except BaseException:
            self._abort()
            raise

    def _request(self, command, expected=None):
        data = (command + "\n").encode("ascii")
        if self._link.write(data) != len(data):
            raise OSError("Неполная запись в COM-порт")
        line = self._link.read_until(size=160)
        if not line.endswith(b"\n"):
            raise TimeoutError(f"Нет полного ответа от {self.port} на {command.split()[0]}")
        answer = line.decode("ascii").strip()
        if answer.startswith("ERR") or (expected is not None and answer != expected):
            raise RuntimeError(f"Ответ UNO на {command.split()[0]}: {answer!r}")
        return answer

    def _configure(self, cfg):
        values = " ".join(format(cfg[key], ".9g") for key in FIELDS)
        self._request(f"CFG {values} {cfg['timeout_ms']}", "OK CFG")

    def _reload(self):
        # Обычное сохранение без изменения значений не сбрасывает интегратор.
        text = self.path.read_text(encoding="utf-8-sig")
        if text == self._text:
            return
        cfg = _config(text)
        if cfg["port"] != self._cfg["port"]:
            raise ValueError("После изменения port создайте новое подключение AtomPID")
        if cfg != self._cfg:
            self._configure(cfg)
            self._cfg = cfg
        self._text = text

    def send_atoms(self, N):
        """Отправить одно новое достоверное измерение. Возвращает Reply(pwm, dt_ms)."""
        try:
            n = _number(N, "N")
            self._reload()
            self._seq = (self._seq + 1) % 60001
            reply = self._request(f"N {self._seq} {n:.9g}").split()
            if len(reply) != 5 or reply[:3] != ["OK", "N", str(self._seq)]:
                raise RuntimeError(f"Некорректное подтверждение UNO: {reply}")
            result = Reply(int(reply[3]), int(reply[4]))
            if not (0 <= result.pwm <= 255 and 0 <= result.dt_ms < self._cfg["timeout_ms"]):
                raise RuntimeError(f"Некорректные данные UNO: {result}")
            return result
        except BaseException:
            self._abort()
            raise

    def stop(self):
        """Обнулить D9 и историю ПИД. Следующий send_atoms снова запустит ПИД."""
        try:
            self._request("STOP", "OK STOP")
        except BaseException:
            self._abort()
            raise

    def close(self):
        if self._link.is_open:
            try:
                self.stop()
            finally:
                self._link.close()

    def _abort(self):
        # При потере связи сработает независимый тайм-аут в прошивке.
        if self._link.is_open:
            try:
                self._link.write(b"STOP\n")
            except Exception:
                pass
            finally:
                self._link.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        if exc_type is None:
            self.close()
        else:
            self._abort()

    def manual(self, percent):
        """Ручной режим, пока запущена команда. В цикле КГ не используется."""
        try:
            pct = _number(percent, "ШИМ")
            if pct > self._cfg["limit_pct"]:
                raise ValueError(f"Превышен limit_pct = {self._cfg['limit_pct']}")
            while True:
                answer = self._request(f"MAN {pct:.9g}").split()
                if len(answer) != 3 or answer[:2] != ["OK", "MAN"] or not 0 <= int(answer[2]) <= 255:
                    raise RuntimeError(f"Ответ UNO: {answer}")
                time.sleep(self._cfg["timeout_ms"] / 4000)
        finally:
            self.stop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Проверка соединения с UNO R3")
    parser.add_argument("--manual", type=float, metavar="PCT",
                        help="удерживать заданный ШИМ в процентах до Ctrl+C")
    args = parser.parse_args()
    try:
        with AtomPID() as led:
            print(f"{led.port}: настройки приняты, D9 выключен.")
            if args.manual is not None:
                print(f"Ручной ШИМ {args.manual:g} %. Остановка по Ctrl+C.")
                led.manual(args.manual)
    except KeyboardInterrupt:
        print("Ручной режим остановлен.")
