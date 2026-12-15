"""Управление D9 Arduino Uno R3 с прошивкой LedControl.ino. Python 3.8+.

Перед подключением закройте монитор и графопостроитель порта Arduino IDE.
Установка: python -m pip install pyserial matplotlib
Меню:      python led_pid.py
Порты:     python led_pid.py ports
Вручную:   python led_pid.py manual --port COM4
Модель:    python led_pid.py demo
Тест П:    python led_pid.py pid --port COM4 --target 50 --kp 1 --ki 0
Справка:   python led_pid.py --help

COM4 приведён для примера. В ручном режиме введите ШИМ от 0 до 100.
В режиме pid вводите измеренный сигнал в тех же единицах, что и уставка.
Для примера с П-регулятором 20, 40 и 50 дадут 30, 10 и 0 процентов ШИМ.
Остальные параметры: --kd 0 --tau-d 0.3 --limit 30 --bias 0 --timeout 15.
Время в секундах. Слагаемые P, I, D и bias в процентных пунктах ШИМ.
Первое измерение задаёт начальную точку для I и D. Время следующего шага
считается между поступлениями измерений. Для пробы с клавиатуры Ki=Kd=0,
поскольку время ввода оператора не является периодом измерительного цикла.

Для реального сигнала замените read_measurement() или вызовите
run_pid(port, pid, target, timeout, reader=ваша_функция). Источник вызывается
из рабочего потока и выдаёт только свежие отсчёты, без старого буфера.
При увеличении ШИМ должен расти измеряемый сигнал. До настройки на установке
проверьте знак, масштаб и задержку. Демонстрационные коэффициенты условны.
История pid и demo сохраняется в текущем рабочем каталоге в формате CSV.

Штатная остановка: q и Enter. При ошибке или тайм-ауте в режиме pid скрипт
пытается отправить 0 %. При обрыве связи или аварии ПК прошивка может
сохранить последнее задание. Используйте с индикаторным светодиодом.
"""
import argparse
import csv
import math
import sys
import queue
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path


# ====================== ВХОД ОБРАТНОЙ СВЯЗИ ======================
def read_measurement():
    """Вернуть одно НОВОЕ измерение y в единицах уставки.
    Можно ждать данных внутри этой функции. Если новых данных пока нет,
    вернуть None. При ошибке источника вызвать исключение.
    Для перехода к датчику замените тело функции или передайте свой reader
    в run_pid(). Не возвращайте прошлое значение повторно между циклами.
    """
    s = input("Новое измерение (q — стоп) > ").strip().lower()
    if s in ("q", "quit", "exit", "выход"):
        raise StopIteration
    if not s:
        return None
    return float(s.replace(",", "."))
# =================================================================


def finite(value):
    x = float(value)
    if not math.isfinite(x):
        raise ValueError("Ожидается конечное число")
    return x


def clip(x, low, high):
    return min(high, max(low, x))


def pwm_code(percent):
    # Та же целочисленная арифметика, что в LedControl.ino.
    return (percent * 255 + 50) // 100


def ports():
    from serial.tools import list_ports
    return list(list_ports.comports())


def select_port(name=None):
    if name:
        return name
    found = ports()
    if not found:
        raise RuntimeError("Нет COM-портов. Проверьте подключение Arduino.")
    matches = []
    for p in found:
        print(p.device, p.description)
        if p.vid in (0x2341, 0x2A03) and p.pid in (0x0043, 0x0001):
            matches.append(p.device)
    default = matches[0] if len(matches) == 1 else ''
    result = input("Порт Arduino" + (" [" + default + "]" if default else "") + ": ").strip() or default
    for p in found:
        if result.lower() == p.device.lower():
            return p.device
    raise ValueError("Порт не выбран или отсутствует в списке")


class Arduino:
    """Одно открытие порта на весь сеанс. Нулевой выход при штатном выходе."""
    def __init__(self, port):
        self.port = port
        self.link = None
        self.last = None

    def _line(self, seconds):
        end = time.monotonic() + seconds
        buf = bytearray()
        while time.monotonic() < end:
            b = self.link.read(1)
            if b == b'\n':
                return buf.rstrip(b'\r').decode('ascii', errors='replace')
            buf.extend(b)
            if len(buf) > 100:
                raise RuntimeError("Слишком длинный ответ Arduino")
        raise TimeoutError("Нет ответа Arduino на " + self.port)

    def __enter__(self):
        import serial
        self.link = serial.Serial(self.port, 9600, timeout=0.05, write_timeout=0.5)
        try:
            # При обычном открытии порта Uno перезагружается.
            try:
                line = self._line(3.0)
                if line != "READY 0-100":
                    raise RuntimeError("Неожиданный ответ при подключении: " + repr(line))
            except TimeoutError:
                # На плате без автосброса проверяем протокол нулевой командой.
                self.link.write(b'\n')
                time.sleep(0.10)
                self.link.reset_input_buffer()
            self.set_percent(0)
            return self
        except BaseException:
            self.link.close()
            raise

    def set_percent(self, percent):
        if type(percent) is not int or not 0 <= percent <= 100:
            raise ValueError("Нужно целое число от 0 до 100")
        self.link.write(("%d\n" % percent).encode("ascii"))
        reply = self._line(0.75)
        expected = "OK %d%% PWM=%d" % (percent, pwm_code(percent))
        if reply != expected:
            raise RuntimeError("Ожидалось %r, ответ платы %r" % (expected, reply))
        self.last = percent
        return reply

    def __exit__(self, kind, value, tb):
        try:
            self.set_percent(0)
            print("Arduino подтвердила 0 %.")
        except Exception as exc:
            print("ВНИМАНИЕ. Выключение не подтверждено. Проверьте D9.", exc, file=sys.stderr)
            if kind is None:
                raise
        finally:
            self.link.close()


@dataclass
class PID:
    """Прямое действие: рост ШИМ повышает сигнал y.
    Коэффициенты в процентных пунктах ШИМ на единицу y, время в секундах.
    """
    kp: float
    ki: float
    kd: float = 0.0
    limit: int = 100
    tau_d: float = 0.3
    bias: float = 0.0

    def __post_init__(self):
        for x in (self.kp, self.ki, self.kd, self.tau_d, self.bias):
            if finite(x) < 0:
                raise ValueError("Коэффициенты, tau_d и bias должны быть неотрицательны")
        if type(self.limit) is not int or not 1 <= self.limit <= 100 or self.bias > self.limit:
            raise ValueError("Нужны 0 <= bias <= limit и 1 <= limit <= 100")
        self.prev_y = None
        self.p = self.i = self.d = 0.0
        self.output = 0.0

    def update(self, target, measured, dt):
        """Вызывать один раз на новое измерение. Возвращает команду 0...limit."""
        y, dt = finite(measured), finite(dt)
        if dt <= 0:
            raise ValueError("dt должен быть положительным")
        error = finite(target) - y
        self.p = finite(self.kp * error)
        if self.prev_y is not None:
            # D по измерению. Скачок уставки не вызывает выброса D.
            self.d = finite((self.tau_d*self.d - self.kd*(y-self.prev_y)) / (self.tau_d+dt))
            # Условное интегрирование с ограничением на границе насыщения.
            base = self.bias + self.p + self.d
            delta = finite(self.ki * error * dt)
            self.i += clip(delta, min(0.0, -base-self.i), max(0.0, self.limit-base-self.i))
        self.prev_y = y
        self.output = clip(finite(self.bias + self.p + self.i + self.d), 0.0, self.limit)
        return int(self.output + 0.5)


def manual(port):
    with Arduino(port) as board:
        print("D9 выключен. Введите целое число 0–100 или q для выхода.")
        while True:
            s = input("ШИМ, % > ").strip().lower()
            if s in ("q", "quit", "exit", "выход"):
                return
            if not (s.isascii() and s.isdigit() and len(s) <= 3 and int(s) <= 100):
                print("Введите число без знака процента, например 25.")
                continue
            print(board.set_percent(int(s)))


def log_path(mode):
    return Path.cwd() / datetime.now().strftime(mode + "_%Y%m%d_%H%M%S_%f.csv")


def new_log(file):
    writer = csv.writer(file)
    writer.writerow(["time_s", "sample", "target", "measured", "error", "P", "I", "D",
                     "requested_pct", "command_pct", "pwm_code"])
    return writer


def row(t, index, target, y, pid, u):
    return [round(t, 6), index, target, y, target-y, pid.p, pid.i, pid.d,
            pid.output, u, pwm_code(u)]


def simulate(pid, target):
    # Условный объект первого порядка с фоном и возмущением на 40-й секунде.
    # Значения взяты для демонстрации, это не идентификация установки.
    dt = 0.2
    y = 10.0
    for n in range(501):
        t = round(n*dt, 4)
        u = pid.update(target, y, dt)
        yield row(t, n, target, y, pid, u)
        equilibrium = 10 + 0.8 * (100*pwm_code(u)/255) - (12 if t >= 40 else 0)
        y += (equilibrium-y) * (1-math.exp(-dt/4))


def demo(pid, target, plot=True):
    data = list(simulate(pid, target))
    path = log_path("demo")
    with path.open("x", newline="", encoding="utf-8") as file:
        new_log(file).writerows(data)
    print("Модель без подключения к Arduino. На 40-й секунде фон снижается на 12 ед.")
    print("Время, с   Уставка    Сигнал   ШИМ, %")
    for t, _, sp, y, *other in data[::25]:
        print("%8.1f %9.2f %9.2f %7d" % (t, sp, y, other[-2]))
    print("Журнал:", path)
    if not plot:
        return
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("Для графика установите matplotlib. Данные записаны в CSV.")
        return
    t, _, sp, y, _, _, _, _, _, u, _ = zip(*data)
    fig, (a, b) = plt.subplots(2, 1, figsize=(10, 6), sharex=True, constrained_layout=True)
    fig.suptitle("Модель ПИД-регулятора   •   без подключения к плате", fontsize=15)
    a.plot(t, sp, '--', color='#ae4818', label='Уставка')
    a.plot(t, y, color='#106a81', lw=2, label='Измерение')
    a.legend(loc='lower right')
    a.set_ylabel("Сигнал, усл. ед.")
    b.step(t, u, where='post', color='#6054a7', lw=1.8)
    b.set(xlabel="Время, с", ylabel="ШИМ D9, %", ylim=(-3, 103), xlim=(0, 100))
    for ax in (a, b):
        ax.grid(alpha=0.2)
        ax.axvline(40, color='#676e81', ls=':')
        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)
    b.text(41, 90, "Изменение фона", color='#454c5a')
    fig.savefig(path.with_suffix(".png"), dpi=150)
    plt.show()


def _reader_worker(reader, request, stop, results):
    # Один поток на весь сеанс. Даже блокирующий ввод не останавливает тайм-аут.
    while True:
        request.wait()
        request.clear()
        if stop.is_set():
            return
        try:
            while not stop.is_set():
                value = reader()
                if value is not None:
                    results.put((time.monotonic(), value, None))
                    break
                stop.wait(0.01)
        except BaseException as exc:
            results.put((time.monotonic(), None, exc))
            return


def _next_sample(results, deadline):
    while True:
        left = deadline - time.monotonic()
        if left <= 0:
            raise TimeoutError("Нет свежего измерения. ПИД остановлен.")
        try:
            return results.get(timeout=min(0.1, left))
        except queue.Empty:
            continue


def run_pid(port, pid, target, timeout=15.0, reader=None):
    """Реальный D9. reader() возвращает новое число, None или вызывает StopIteration.
    Один вызов run_pid — один сеанс с новым экземпляром PID.
    """
    target = finite(target)
    timeout = finite(timeout)
    if timeout <= 0:
        raise ValueError("Тайм-аут должен быть положительным")
    if reader is None:
        reader = read_measurement
    path = log_path("pid")
    print("Журнал:", path)
    print("Уставка %g, предел %d %%, ожидание измерения до %g с." % (target, pid.limit, timeout))
    with path.open("x", newline="", encoding="utf-8") as file, Arduino(port) as board:
        writer = new_log(file)
        file.flush()
        start = last = time.monotonic()
        index = 0
        results = queue.Queue(maxsize=1)
        request, stop = threading.Event(), threading.Event()
        worker = threading.Thread(target=_reader_worker,
                                  args=(reader, request, stop, results), daemon=True)
        worker.start()
        try:
            while True:
                request.set()
                now, value, error = _next_sample(results, last+timeout)
                if isinstance(error, (StopIteration, EOFError)):
                    return
                if error is not None:
                    raise error
                if time.monotonic()-last >= timeout:
                    raise TimeoutError("Превышен интервал измерений. ПИД остановлен.")
                y = finite(value)
                dt = now-last
                last = now
                u = pid.update(target, y, dt)
                reply = board.set_percent(u)
                index += 1
                writer.writerow(row(now-start, index, target, y, pid, u))
                file.flush()
                print("y=%g  e=%g  P=%.3f  I=%.3f  D=%.3f  %s" %
                      (y, target-y, pid.p, pid.i, pid.d, reply))
        finally:
            stop.set()
            request.set()


def main():
    parser = argparse.ArgumentParser(description="Светодиод на D9, Arduino Uno R3 с LedControl.ino")
    parser.add_argument("mode", nargs="?", choices=["ports", "manual", "demo", "pid"],
                        help="ports — список портов, manual — ручной ШИМ, demo — модель, pid — ПИД с платой")
    parser.add_argument("--port", help="например COM4")
    parser.add_argument("--target", type=finite, help="уставка в единицах измерения")
    parser.add_argument("--kp", type=finite, help="пропорциональный коэффициент")
    parser.add_argument("--ki", type=finite, help="интегральный коэффициент, время в секундах")
    parser.add_argument("--kd", type=finite, default=0.0, help="дифференциальный коэффициент")
    parser.add_argument("--tau-d", type=finite, default=0.3, help="фильтр D, с")
    parser.add_argument("--bias", type=finite, default=0.0, help="начальное смещение ШИМ, %%")
    parser.add_argument("--limit", type=int, help="предел выхода регулятора, %% (по умолчанию 100 в demo, 30 в pid)")
    parser.add_argument("--timeout", type=finite, default=15, help="максимальное ожидание измерения, с")
    parser.add_argument("--no-plot", action="store_true", help="демонстрация без графика")
    args = parser.parse_args()
    mode = args.mode
    if not mode:
        print("1  Ручное управление D9\n2  Модель ПИД без Arduino\n3  ПИД с Arduino\n4  Список COM-портов")
        mode = {"1":"manual", "2":"demo", "3":"pid", "4":"ports"}.get(input("Режим > ").strip())
        if not mode:
            return
    if mode == "ports":
        items = ports()
        for p in items:
            print(p.device, p.description, p.hwid)
        if not items:
            print("COM-порты не найдены.")
    elif mode == "manual":
        manual(select_port(args.port))
    elif mode == "demo":
        pid = PID(1.0 if args.kp is None else args.kp, 0.30 if args.ki is None else args.ki,
                  args.kd, 100 if args.limit is None else args.limit, args.tau_d, args.bias)
        demo(pid, 50.0 if args.target is None else args.target, not args.no_plot)
    else:
        def parameter(v, label):
            return finite(input(label + " > ").replace(",", ".")) if v is None else v
        port = select_port(args.port)
        print("Выход направлен на реальный D9. Для ввода с клавиатуры пример: уставка 50, Kp 1, Ki 0.")
        target = parameter(args.target, "Уставка")
        kp = parameter(args.kp, "Kp")
        ki = parameter(args.ki, "Ki")
        kd = args.kd
        if args.mode is None:
            v = input("Kd [нажмите Enter для %g] > " % kd).strip()
            if v:
                kd = finite(v.replace(",", "."))
        pid = PID(kp, ki, kd,
                  30 if args.limit is None else args.limit, args.tau_d, args.bias)
        run_pid(port, pid, target, args.timeout)


if __name__ == "__main__":
    try:
        main()
    except (EOFError, KeyboardInterrupt):
        print("\nОстановлено.")
    except ImportError as exc:
        print("Установите pyserial: python -m pip install pyserial", exc, file=sys.stderr)
        sys.exit(1)
    except Exception as exc:
        print("\nОшибка:", exc, file=sys.stderr)
        sys.exit(1)
