"""Замкнутый контур ПИД для моделирования числа атомов, Python 3.8+.

При запуске без аргументов выберите один из двух режимов.
  python led_pid_atoms.py manual --port COM4   # ручной ШИМ 0...100 %
  python led_pid_atoms.py sim-led --port COM4  # ПИД с моделью числа атомов и D9
  python led_pid_atoms.py --help

Установка: python -m pip install pyserial matplotlib
COM4 дан для примера. Нужна прежняя LedControl.ino. Закройте монитор порта IDE.
Оба режима управляют реальным индикатором D9. В sim-led измерения синтетические,
все параметры модели условны. CSV записывается во время опыта, PNG — при
его завершении (если не указан --no-plot и установлен matplotlib).
Для выхода используйте Ctrl+C, в ручном режиме также q и Enter.
При обрыве связи действующая прошивка может сохранить последнюю команду.
"""
import argparse
import csv
import math
import sys
import random
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path


# ------------------ НАСТРОЙКИ МОДЕЛИ И РЕГУЛЯТОРА ------------------
# Можно менять здесь или аргументами командной строки.
@dataclass
class Model:
    dt: float = 0.120            # шаг модели, с
    duration: float = 120.0      # продолжительность, с
    n_dark: float = 8_000_000    # равновесное N без подсветки до возмущения
    p_max_mw: float = 50.0       # условная оптическая мощность при ШИМ 100 %, мВт
    gain: float = 100_000.0      # прирост равновесного N на 1 мВт
    tau: float = 4.0             # время релаксации N, с
    noise: float = 25_000.0      # СКО белого шума измерения, атомов на отсчёт
    seed: int = 42               # повторяемость тестов
    step_at: float = 48.0        # момент изменения фона, с
    drop: float = 750_000.0      # уменьшение фона, атомов. 0 отключает событие

    def __post_init__(self):
        for value in vars(self).values():
            if not math.isfinite(value):
                raise ValueError("Все параметры модели должны быть конечными")
        if min(self.dt, self.tau, self.p_max_mw, self.gain) <= 0 or self.duration < self.dt:
            raise ValueError("Нужны положительные dt, tau, p_max_mw, gain и duration >= dt")
        if min(self.n_dark, self.noise, self.step_at, self.drop) < 0 or self.drop > self.n_dark:
            raise ValueError("Проверьте фон, шум, момент и величину возмущения")


TARGET = 10_000_000.0            # число атомов, которое нужно поддерживать
KP = 1.6e-5                     # процентных пунктов ШИМ / атом
KI = 5.0e-6                     # процентных пунктов ШИМ / (атом * с)
KD = 0.0                        # процентных пунктов ШИМ * с / атом
BIAS = 0.0                      # базовая команда, %
LIMIT_MODEL = 80                # верхний предел в sim-led, %
TAU_D = 0.3                     # время фильтра производной, с


class AtomState:
    """Состояние одного эксперимента. Для нового опыта создайте новый объект."""
    def __init__(self, model):
        self.model = model
        self.n = model.n_dark
        self.t = 0.0
        self.n_eq = self.n
        self.rng = random.Random(model.seed)


def read_measurement(power_mw, dt, state):
    """Шаг модели. Вход — средняя мощность на ПРОШЕДШЕМ интервале, мВт.
    Функция изменяет state.n и state.t, возвращает одно измерение с шумом.
    Шум детектора не попадает в состояние атомов напрямую.
    """
    m = state.model
    power_mw, dt = finite(power_mw), finite(dt)
    if not 0 <= power_mw <= m.p_max_mw or dt <= 0:
        raise ValueError("Мощность вне диапазона или неверный шаг")
    t0, t1 = state.t, state.t + dt
    if math.isclose(t1, m.step_at, rel_tol=1e-13, abs_tol=0.0):
        t1 = m.step_at  # исключаем сдвиг ступеньки из-за суммы шагов float
    equilibrium = m.n_dark + m.gain * power_mw

    # dN/dt = (N_равн - N) / tau. Точное решение при постоянной мощности.
    # Если изменение фона попало внутрь шага, учитываем обе части интервала.
    before = dt if t1 <= m.step_at else clip(m.step_at - t0, 0.0, dt)
    after = dt - before
    state.n += (equilibrium - state.n) * (-math.expm1(-before / m.tau))
    if after > 0.0:
        state.n += (equilibrium - m.drop - state.n) * (-math.expm1(-after / m.tau))
    state.n_eq = equilibrium - (m.drop if t1 >= m.step_at else 0.0)
    state.t = t1
    noise = state.rng.gauss(0.0, m.noise)
    return finite(state.n + noise)


def led_power_mw(command_pct, p_max_mw):
    """Линейная калибровка мощности по фактическому коду ШИМ Arduino.
    Здесь можно подставить экспериментальную зависимость P(ШИМ).
    """
    if type(command_pct) is not int or not 0 <= command_pct <= 100:
        raise ValueError("Для Arduino нужна целая команда 0...100")
    return p_max_mw * (pwm_code(command_pct) / 255.0)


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


# ------------------ ЗАМКНУТЫЙ КОНТУР С МОДЕЛЬЮ ------------------
def simulate(pid, target, model, board):
    """Фиксированный шаг модельного времени. На D9 тот же сценарий в реальном темпе.
    Возвращает по словарю на каждое измерение. У регулятора в начале нет истории.
    """
    state = AtomState(model)
    command = 0  # при входе в with Arduino плата уже подтвердила 0 %
    steps = int(math.floor(model.duration / model.dt + 1e-9))
    start = time.monotonic()
    for k in range(1, steps + 1):
        # Стремимся выдержать расписание. В расчёте всегда используется model.dt.
        delay = start + k * model.dt - time.monotonic()
        if delay < -model.dt:
            raise TimeoutError("COM-порт не успевает. Увеличьте --dt.")
        if delay > 0:
            time.sleep(delay)

        # 1. Восстанавливаем мощность по команде предыдущего шага.
        power_mw = led_power_mw(command, model.p_max_mw)
        # 2. Считаем, как изменилось N, и имитируем детектирование.
        measured = read_measurement(power_mw, model.dt, state)
        # 3. Регулятор видит только результат детектирования.
        new_command = pid.update(target, measured, model.dt)
        # 4. Следующая команда подействует только на следующем интервале.
        board.set_percent(new_command)  # проверяем ответ LedControl.ino
        record = dict(time_s=round(k * model.dt, 12), sample=k, dt_s=model.dt,
                      applied_pct=command, applied_pwm=pwm_code(command),
                      power_mw=power_mw, N_eq=state.n_eq, N_true=state.n,
                      measured=measured, target=target, error=target-measured,
                      P=pid.p, I=pid.i, D=pid.d, requested_pct=pid.output,
                      command_pct=new_command, pwm_code=pwm_code(new_command))
        command = new_command
        yield record


def plot_model(data, model, path):
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("CSV сохранён. Для графика установите matplotlib.")
        return

    def col(key, scale=1):
        return [r[key] / scale for r in data]

    t = col('time_s')
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True,
                             gridspec_kw={'height_ratios': [1.5, 1, 1]})
    fig.subplots_adjust(left=.095, right=.97, top=.86, bottom=.08, hspace=.36)
    ink, sea, amber, plum = '#17364c', '#007d79', '#ba581a', '#65449b'
    fig.text(.095, .955, 'Модель стабилизации числа атомов', weight='bold',
             color=ink, fontsize=17, va='center')
    fig.text(.095, .913, 'Шаг %.4g с    •    Время релаксации %.4g с    •    СКО детектора %g атомов'
             % (model.dt, model.tau, model.noise), fontsize=10.5, color='#445d71')
    a, b, c = axes
    a.plot(t, col("measured", 1e6), color='#8ca9cf', lw=1, label="Измерение")
    a.plot(t, col("N_true", 1e6), color=sea, lw=2, label="Число атомов в модели")
    a.plot(t, col("target", 1e6), color=amber, lw=1.6, ls='--', label="Уставка")
    a.set_ylabel("Млн атомов")
    # Для t[k] записана мощность, действовавшая от t[k-1] до t[k].
    b.step([0]+t, [data[0]['power_mw']]+col('power_mw'), where='pre',
           color=plum, lw=1.6, label='Средняя мощность за прошедший шаг')
    b.set_ylabel("Мощность, мВт")
    b.set_ylim(bottom=0)
    for name, color in [('P', ink), ('I', sea), ('D', amber)]:
        c.plot(t, col(name), lw=1.6, color=color, label=name)
    c.set(xlabel="Время модели, с", ylabel="Вклад в ШИМ, п. п.", xlim=(0, t[-1]))
    for ax in axes:
        ax.grid(axis='y', color='#dbe4ec', linewidth=.8)
        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)
        ax.tick_params(colors=ink)
        if model.drop > 0 and 0 < model.step_at < t[-1]:
            ax.axvline(model.step_at, color='#627586', lw=1.2, ls=':')
        ax.legend(loc='lower left', bbox_to_anchor=(0, 1.0), frameon=False,
                  ncol=3, fontsize=9.5, borderaxespad=0)
    if model.drop > 0 and 0 < model.step_at < t[-1]:
        a.text(.985, .12, 'В %.4g с фон падает на %g атомов' % (model.step_at, model.drop),
               transform=a.transAxes, ha='right', color=ink, fontsize=10,
               bbox=dict(boxstyle='round,pad=.35', fc='#f1f5f8', ec='none'))
    fig.savefig(path, dpi=160)
    print("График:", path)
    plt.show()


def run_sim_led(port, pid, target, model, plot=True):
    path = log_path('sim-led')
    print("Синтетическое измерение числа атомов. Журнал:", path)
    print("ВНИМАНИЕ. Управление реальным индикатором D9, предел %d %%." % pid.limit)
    print("    t, c     N модели    Измерение     P, мВт     ШИМ до / после, %")
    data = []
    stride = max(1, round(1 / model.dt))
    with path.open('x', newline='', encoding='utf-8') as file:
        with Arduino(port) as board:
            for r in simulate(pid, target, model, board):
                if not data:
                    writer = csv.DictWriter(file, fieldnames=list(r))
                    writer.writeheader()
                data.append(r)
                writer.writerow(r)
                file.flush()
                if r['sample'] == 1 or r['sample'] % stride == 0:
                    print("{time_s:8.3f} {N_true:12.0f} {measured:12.0f} {power_mw:10.3f}"
                          " {applied_pct:9d} / {command_pct:3d}".format(**r))
    # К моменту открытия графика плата уже получила 0 % и COM-порт закрыт.
    end = data[-1]
    print("Последний шаг: t=%.4g с, N=%.0f, измерено %.0f, уставка %.0f." %
          (end['time_s'], end['N_true'], end['measured'], target))
    if plot:
        plot_model(data, model, path.with_suffix('.png'))


def main():
    parser = argparse.ArgumentParser(description="Светодиод на D9, Arduino Uno R3 с LedControl.ino")
    parser.add_argument("mode", nargs="?", choices=["manual", "sim-led"],
                        help="manual — ручной ШИМ, sim-led — модель ПИД с индикатором D9")
    parser.add_argument("--port", help="например COM4")
    parser.add_argument("--target", type=finite, help="уставка в единицах измерения")
    parser.add_argument("--kp", type=finite, help="пропорциональный коэффициент")
    parser.add_argument("--ki", type=finite, help="интегральный коэффициент, время в секундах")
    parser.add_argument("--kd", type=finite, default=None, help="дифференциальный коэффициент")
    parser.add_argument("--tau-d", type=finite, default=TAU_D, help="фильтр D, с")
    parser.add_argument("--bias", type=finite, default=BIAS, help="начальное смещение ШИМ, %%")
    parser.add_argument("--limit", type=int, default=LIMIT_MODEL,
                        help="предел ШИМ в модели, %% (по умолчанию %(default)s)")
    parser.add_argument("--no-plot", action="store_true", help="сохранить только CSV без графика")
    model_args = parser.add_argument_group("Модель числа атомов (sim-led)")
    for field in ("dt", "duration", "n_dark", "p_max_mw", "gain", "tau",
                  "noise", "seed", "step_at", "drop"):
        default = getattr(Model, field)
        model_args.add_argument("--"+field.replace("_", "-"), dest=field,
                                type=int if field == "seed" else finite, default=default,
                                help="по умолчанию %(default)s")
    args = parser.parse_args()
    mode = args.mode
    if mode is None:
        print("1  Ручное управление D9\n2  Модель ПИД с индикатором D9")
        while mode is None:
            choice = input("Режим [1/2], q — выход > ").strip().lower()
            if choice in ("q", "выход"):
                return
            mode = {"1": "manual", "2": "sim-led"}.get(choice)
            if mode is None:
                print("Введите 1 или 2.")
    if mode == "manual":
        manual(select_port(args.port))
        return

    model = Model(**{k: getattr(args, k) for k in Model.__annotations__})
    pid = PID(KP if args.kp is None else args.kp, KI if args.ki is None else args.ki,
              KD if args.kd is None else args.kd, args.limit, args.tau_d, args.bias)
    run_sim_led(select_port(args.port), pid, TARGET if args.target is None else args.target,
                model, plot=not args.no_plot)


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
