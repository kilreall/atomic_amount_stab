"""Общая логика окна и консоли. Протокол ATOMPI 4.

Settings и Session — настройки одного опыта.
Board — один запрос и один ответ через USB Serial.
Bridge.loop — порядок обработки команд, проверки связи и чтения atoms.txt.

Только поток Bridge обращается к плате. Окно и консоль передают команды
через очередь commands, а ответы читают из events. Сам ПИ работает на UNO.
"""

import json
import math
import os
import queue
import threading
import time
from contextlib import contextmanager
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import serial
from serial.tools import list_ports

from kg_writer import DEFAULT_FILE, atomic_write, valid_number

CONFIG = Path(__file__).resolve().with_name("atom_pi.json")


PI_FIELDS = ("target", "kp", "ki", "timeout_ms")


# 1. Настройки и отложенные изменения


def parse_setting(key: str, text: str):
    """Преобразовать текст поля в число. Диапазон проверяет Settings."""
    raw = text.strip().replace(",", ".")
    if key in ("base", "timeout_ms"):
        return int(raw)
    return float(raw)


@dataclass(frozen=True)
class Settings:
    """Один проверенный набор параметров. Base и выход ПИ заданы в кодах 0–255."""

    port: str
    target: float
    kp: float
    ki: float
    base: int
    timeout_ms: int
    input_file: str = ""  # Полный путь, выбранный в окне. Пустая строка — DEFAULT_FILE.

    def __post_init__(self):
        """Проверить поля перед сохранением или отправкой на Arduino."""
        if not isinstance(self.port, str) or not self.port.strip():
            raise ValueError("Enter a port name or auto.")
        if not isinstance(self.input_file, str) or "\x00" in self.input_file:
            raise ValueError("Invalid input file path.")
        if self.input_file and Path(self.input_file).suffix.lower() != ".txt":
            raise ValueError("Select a TXT file for measurements.")
        for key in ("target", "kp", "ki", "base"):
            value = getattr(self, key)
            if (
                type(value) not in (int, float)
                or not math.isfinite(value)
                or not 0 <= value <= 1e15
            ):
                raise ValueError(f"{key} is out of range.")
        if self.target <= 0:
            raise ValueError("Set Point must be positive.")
        if type(self.base) is not int or not 0 <= self.base <= 255:
            raise ValueError("Base must be an integer from 0 to 255.")
        if type(self.timeout_ms) is not int or not 100 <= self.timeout_ms <= 60000:
            raise ValueError("Timeout must be between 100 and 60000 ms.")

    @classmethod
    def read(cls, path):
        """Прочитать JSON без пересчёта Base, Kp и Ki."""
        data = json.loads(path.read_text(encoding="utf-8-sig"))
        if not isinstance(data, dict):
            raise ValueError("Expected a JSON object.")
        if data.pop("pwm_scale", 255) != 255:
            raise ValueError("This version uses PWM codes from 0 to 255.")
        return cls(**data)

    def save(self, path):
        """Заменить файл path целиком, чтобы читатель увидел полный JSON."""
        data = {"pwm_scale": 255, **asdict(self)}
        text = json.dumps(data, ensure_ascii=False, indent=2)
        atomic_write(path, text + "\n")

    def measurement_path(self, override=None):
        """Явный --file действует один запуск и имеет приоритет над сохранённым путём."""
        return Path(override or self.input_file or DEFAULT_FILE).absolute()

    def serial_line(self):
        """Собрать команду CFG в порядке аргументов configurePI() в скетче."""
        return f"CFG {self.target:.9g} {self.kp:.9g} {self.ki:.9g} {self.base} {self.timeout_ms}"


class Session:
    """Разделяем настройки текущего опыта, отложенные поля и настройки на диске."""

    def __init__(self, path):
        """Загрузить настройки из path. Сначала значения на диске и в памяти равны."""
        self.path = path
        self.active = Settings.read(path)
        self.saved = self.active
        self.queued = {}

    def stage(self, **edits):
        """При Lock сохранить в памяти только отличия от действующих параметров."""
        if not edits.keys() <= set(PI_FIELDS):
            raise ValueError("Only PI parameters can be queued.")
        # Сначала проверить все поля, затем заменить черновик целиком.
        changes = {**self.queued, **edits}
        candidate = replace(self.active, **changes)
        self.queued = {}
        for key in changes:
            value = getattr(candidate, key)
            if value != getattr(self.active, key):
                self.queued[key] = value

    def apply(self, **edits):
        """Применить изменения, оставив запись Base и пути до выхода."""
        candidate = replace(self.active, **edits)
        # Смена порта или ПИ не должна досрочно сохранять Base и путь.
        to_save = replace(candidate, base=self.saved.base, input_file=self.saved.input_file)
        if to_save != self.saved:
            to_save.save(self.path)
            self.saved = to_save
        self.active = candidate
        return candidate

    def unlock_confirmed(self):
        """После ответа на LOCK 0 применить весь черновик одной операцией."""
        candidate = self.apply(**self.queued)
        self.queued.clear()
        return candidate

    def finish(self):
        """При штатном выходе сохранить Base и путь без отложенных правок ПИ."""
        if self.active != self.saved:
            self.active.save(self.path)
            self.saved = self.active


# 2. Протокол USB Serial

BAUD_RATE = 115200
REPLY_TIMEOUT_S = 0.2
BOOT_WAIT_S = 2.5
MAX_REPLY_BYTES = 160
MAX_SEQUENCE = 60000
BOARD_MODES = ("BASE", "ARMED", "PI", "TIMEOUT")


def resolve_port(name):
    """Вернуть указанный COM-порт или найти одну UNO по USB-идентификаторам."""
    if name.lower() != "auto":
        return name
    ports = [
        p.device
        for p in list_ports.comports()
        if p.vid in (0x2341, 0x2A03) and p.pid in (0x0043, 0x0001)
    ]
    if len(ports) != 1:
        raise RuntimeError("Select a COM port manually.")
    return ports[0]


@dataclass(frozen=True)
class State:
    """Ответ UNO. dt — миллисекунды между кадрами, pwm — фактический код D9."""

    mode: str
    pwm: int
    dt: int

    @property
    def locked(self):
        """Lock остаётся нажатым даже после тайм-аута измерений."""
        return self.mode in ("ARMED", "PI", "TIMEOUT")


class Board:
    """Все операции с последовательным портом выполняются в одном потоке."""

    def __init__(self, port):
        """Выбрать порт по имени или найти единственную UNO для auto."""
        self.port = resolve_port(port)
        self.seq = 0

    def __enter__(self):
        """Открыть порт и проверить версию протокола после перезапуска UNO."""
        self.link = serial.Serial(
            self.port, BAUD_RATE, timeout=REPLY_TIMEOUT_S, write_timeout=REPLY_TIMEOUT_S
        )
        try:
            deadline = time.monotonic() + BOOT_WAIT_S
            while time.monotonic() < deadline:
                line = self.link.read_until(size=MAX_REPLY_BYTES).strip()
                if line.startswith(b"READY"):
                    break
            self.link.reset_input_buffer()
            if self.request("HELLO") != "OK ATOMPI 4":
                raise RuntimeError("Upload AtomPI.ino v4 to the UNO.")
            return self
        except BaseException:
            self.link.close()
            raise

    def request(self, command):
        """Отправить строку ASCII и дождаться полной строки ответа."""
        raw = (command + "\n").encode("ascii")
        if self.link.write(raw) != len(raw):
            raise OSError("Incomplete write to the COM port.")
        data = self.link.read_until(size=MAX_REPLY_BYTES)
        if not data.endswith(b"\n"):
            raise TimeoutError(f"{self.port} did not respond. Check the connection and AtomPI.ino.")
        return data.decode("ascii").strip()

    def send(self, command, seq=0):
        """Проверить команду и номер пакета в ответе, вернуть State."""
        line = self.request(command)
        parts = line.split()
        # Формат: OK <команда> <номер> <режим> <ШИМ> <интервал>.
        expected = ["OK", command.split()[0], str(seq)]
        if len(parts) != 6 or parts[:3] != expected or parts[3] not in BOARD_MODES:
            raise RuntimeError(f"Arduino response {line!r}")
        result = State(parts[3], int(parts[4]), int(parts[5]))
        if not 0 <= result.pwm <= 255 or not 0 <= result.dt <= 60000:
            raise RuntimeError(f"Invalid response {line!r}")
        return result

    def sample(self, n):
        """Присвоить номер одному измерению n и получить ответ Arduino."""
        self.seq = (self.seq + 1) % (MAX_SEQUENCE + 1)
        return self.send(f"N {self.seq} {n:.9g}", self.seq)

    def __exit__(self, exc_type, exc, tb):
        """Отправить STOP и закрыть порт, сохраняя исходную причину сбоя."""
        try:
            if self.request("STOP") != "OK STOP":
                raise RuntimeError("Arduino did not confirm STOP.")
        except Exception:
            if exc_type is None:
                raise
        finally:
            self.link.close()


# 3. Получение последнего измерения из файла


@contextmanager
def only_reader(path):
    """Только один процесс читает этот файл. ОС снимает блокировку при выходе."""
    lock_path = path.with_name(path.name + ".lock")
    with lock_path.open("a+b") as lock:
        lock.seek(0)
        try:
            if os.name == "nt":
                import msvcrt

                msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl

                fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            raise RuntimeError(
                f"Another process is using the file or access is denied. {path}"
            ) from exc
        yield


def ensure_empty_if_missing(path):
    """Создать пустой файл только при его отсутствии."""
    # Режим x не обнулит новый результат, если КГ уже успел его записать.
    try:
        with path.open("xb"):
            pass
    except FileExistsError:
        pass


def claim(path, pending):
    """Забираем файл целиком. Следующая запись КГ уже независима от этого N."""
    try:
        if path.stat().st_size == 0:
            return False
    except FileNotFoundError:
        ensure_empty_if_missing(path)
        return False
    os.replace(path, pending)
    ensure_empty_if_missing(path)
    return True


def read_value(pending):
    """Проверить размер файла и прочитать единственное число атомов."""
    if pending.stat().st_size > 128:
        raise ValueError("The file must contain one number.")
    return valid_number(pending.read_text(encoding="utf-8-sig").strip())


# 4. Рабочий поток. Период PING не влияет на частоту шагов ПИ.

PING_PERIOD_S = 0.10
CLOCK_TOLERANCE_MS = 20  # допустимое расхождение точности часов ПК и метки файла


class Bridge(threading.Thread):
    """Поток обмена. Приоритет имеют действия пользователя, затем новый кадр."""

    def __init__(self, cfg, path=DEFAULT_FILE, poll_ms=5, max_age_ms=500):
        """Задать настройки, путь к TXT и интервалы опроса и хранения в мс."""
        super().__init__(name="AtomPI-Serial")
        self.cfg = cfg
        self.path = Path(path).resolve()
        self.interval = poll_ms / 1000
        self.max_age = max_age_ms
        self.events = queue.Queue()
        self.commands = queue.Queue()
        self.halt = threading.Event()
        self.pending_path = self.path.with_name(self.path.name + ".pending")
        self.ready_ns = 0  # принимаем кадры только после подключения или смены режима

    def run(self):
        """Удерживать файл и COM-порт до остановки, сообщить о закрытии даже при сбое."""
        error = None
        try:
            with only_reader(self.path), Board(self.cfg.port) as board:
                if not self.halt.is_set():
                    self.loop(board)
        except Exception as exc:
            # Из рабочего потока ошибка поступает в окно или консоль через closed.
            error = str(exc)
        finally:
            self.events.put(("closed", error))

    def set_lock(self, enabled: bool):
        """Поставить переключение Lock в очередь. Фактический режим вернёт UNO."""
        self.commands.put(("lock", enabled))

    def configure(self, settings: Settings):
        """Передать проверенные параметры в поток Serial без ожидания ответа."""
        self.commands.put(("cfg", settings))

    def loop(self, board: Board):
        """Обрабатывать в порядке приоритета команды пользователя, PING и новые кадры."""
        state = self.connect_board(board)
        next_ping = time.monotonic() + PING_PERIOD_S

        while not self.halt.is_set():
            try:
                action, value = self.commands.get_nowait()
            except queue.Empty:
                pass
            else:
                state = self.handle_command(board, state, action, value)
                self.events.put((action, state))
                continue

            # Для периодов используем монотонные часы. Для сравнения с mtime
            # нужны системные часы, как в метках времени файловой системы.
            if time.monotonic() >= next_ping:
                state = self.check_status(board, state)
                next_ping = time.monotonic() + PING_PERIOD_S

            if claim(self.path, self.pending_path):
                state = self.forward_sample(board, state)
            else:
                self.halt.wait(self.interval)

    def connect_board(self, board: Board) -> State:
        """Подготовить TXT и дождаться подтверждения ручного режима Base."""
        ensure_empty_if_missing(self.path)
        if self.pending_path.exists():
            # Сбой мог произойти после установки ШИМ, но до получения ответа.
            # Повторная отправка этого N привела бы к лишнему шагу интегратора.
            previous = self.path.with_name(self.path.name + ".unconfirmed")
            os.replace(self.pending_path, previous)

        state = board.send(self.cfg.serial_line())
        if state.mode != "BASE":
            raise RuntimeError("Arduino failed to enter Base mode.")
        self.ready_ns = time.time_ns()
        self.events.put(("connected", (board.port, state)))
        return state

    def handle_command(self, board: Board, state: State, action: str, value) -> State:
        """Отправить LOCK или CFG. Вернуть подтверждённое состояние платы."""
        if action == "lock":
            reply = board.send("LOCK 1" if value else "LOCK 0")
            if reply.locked != value:
                raise RuntimeError("Arduino did not confirm the requested Lock state.")
            self.ready_ns = time.time_ns()
            return reply

        if action == "cfg":
            if state.locked:
                raise RuntimeError("Cannot send settings while locked.")
            if value.port != self.cfg.port:
                raise ValueError("Disconnect before changing the port.")
            reply = board.send(value.serial_line())
            self.cfg = value
            return reply

        raise RuntimeError("Unknown command.")

    def check_status(self, board: Board, previous: State) -> State:
        """Узнать об изменении режима или ШИМ, в том числе при паузе в кадрах."""
        current = board.send("PING")
        if current.mode == previous.mode and current.pwm == previous.pwm:
            return previous
        self.events.put(("status", current))
        return current

    def is_fresh(self, stamp_ns: int) -> bool:
        """Отсеять измерения до переключения режима и слишком старые файлы."""
        age_ms = (time.time_ns() - stamp_ns) / 1e6
        max_age_ms = min(self.max_age, self.cfg.timeout_ms)
        return stamp_ns >= self.ready_ns and -CLOCK_TOLERANCE_MS <= age_ms < max_age_ms

    def forward_sample(self, board: Board, previous: State) -> State:
        """Передать один свежий кадр. При пропуске вернуть предыдущее состояние."""
        pending = self.pending_path
        if not self.is_fresh(pending.stat().st_mtime_ns):
            pending.unlink()
            return previous

        try:
            atom_count = read_value(pending)
        except (ValueError, OverflowError):
            pending.unlink()
            self.events.put(("notice", "Invalid atom count. Frame skipped."))
            return previous

        if self.halt.is_set():
            return previous

        # При ошибке Serial оставляем .pending для диагностики.
        # Новый atoms.txt к этому моменту уже может содержать следующий кадр.
        state = board.sample(atom_count)
        pending.unlink()
        self.events.put(("sample", (atom_count, state)))
        return state
