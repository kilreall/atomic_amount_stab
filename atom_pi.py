"""Обмен с AtomPI v4 и чтение атомарно опубликованных измерений."""
from contextlib import contextmanager
from dataclasses import dataclass, asdict, replace
from pathlib import Path
import json
import os
import queue
import threading
import time
import math
import serial
from serial.tools import list_ports

from kg_writer import DEFAULT_FILE, atomic_write, valid_number

CONFIG = Path(__file__).resolve().with_name("atom_pi.json")


@dataclass(frozen=True)
class Settings:
    port: str
    target: float
    kp: float
    ki: float
    base: int
    timeout_ms: int

    def __post_init__(self):
        if not isinstance(self.port, str) or not self.port.strip():
            raise ValueError("Enter a port name or auto.")
        for k in ("target", "kp", "ki", "base"):
            v = getattr(self, k)
            if type(v) not in (int, float) or not math.isfinite(v) or not 0 <= v <= 1e15:
                raise ValueError(f"{k} is out of range.")
        if self.target <= 0:
            raise ValueError("Set Point must be positive.")
        if type(self.base) is not int or not 0 <= self.base <= 255:
            raise ValueError("Base must be an integer from 0 to 255.")
        if type(self.timeout_ms) is not int or not 100 <= self.timeout_ms <= 60000:
            raise ValueError("Timeout must be between 100 and 60000 ms.")

    @classmethod
    def read(cls, path):
        data = json.loads(path.read_text(encoding="utf-8-sig"))
        if not isinstance(data, dict):
            raise ValueError("Expected a JSON object.")
        if data.pop("pwm_scale", 255) != 255:
            raise ValueError("This version uses PWM codes from 0 to 255.")
        return cls(**data)

    def save(self, path):
        atomic_write(path, json.dumps(dict(pwm_scale=255, **asdict(self)), ensure_ascii=False, indent=2) + "\n")

    def serial_line(self):
        return f"CFG {self.target:.9g} {self.kp:.9g} {self.ki:.9g} {self.base} {self.timeout_ms}"


PI_FIELDS = ("target", "kp", "ki", "timeout_ms")


class Session:
    """Разделяем настройки текущего опыта, отложенные поля и Base на диске."""
    def __init__(self, path):
        self.path = path
        self.active = Settings.read(path)
        self.saved = self.active
        self.queued = {}

    def stage(self, **edits):
        if not edits.keys() <= set(PI_FIELDS):
            raise ValueError("Only PI parameters can be queued.")
        candidate = replace(self.active, **self.queued)
        candidate = replace(candidate, **edits)
        self.queued = {k: getattr(candidate, k) for k in PI_FIELDS
                       if getattr(candidate, k) != getattr(self.active, k)}

    def apply(self, **edits):
        candidate = replace(self.active, **edits)
        # Конфигурация порта и ПИ всегда сохраняет прежний Base на диске.
        durable = replace(candidate, base=self.saved.base)
        if durable != self.saved:
            durable.save(self.path)
            self.saved = durable
        self.active = candidate
        return candidate

    def unlock_confirmed(self):
        candidate = self.apply(**self.queued)
        self.queued.clear()
        return candidate

    def finish(self):
        # Черновики не входят в active. Только штатное завершение обновляет Base.
        if self.active != self.saved:
            self.active.save(self.path)
            self.saved = self.active


def resolve_port(name):
    if name.lower() != "auto":
        return name
    ports = [p.device for p in list_ports.comports()
             if p.vid in (0x2341, 0x2A03) and p.pid in (0x0043, 0x0001)]
    if len(ports) != 1:
        raise RuntimeError("Select a COM port manually.")
    return ports[0]


@dataclass(frozen=True)
class State:
    mode: str
    pwm: int
    dt: int

    @property
    def locked(self):
        return self.mode in ("ARMED", "PI", "TIMEOUT")


class Board:
    """Все операции с последовательным портом выполняются в одном потоке."""
    def __init__(self, port):
        self.port = resolve_port(port)
        self.seq = 0

    def __enter__(self):
        self.link = serial.Serial(self.port, 115200, timeout=0.2, write_timeout=0.2)
        try:
            deadline = time.monotonic() + 2.5
            while time.monotonic() < deadline:
                line = self.link.read_until(size=160).strip()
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
        raw = (command + "\n").encode("ascii")
        if self.link.write(raw) != len(raw):
            raise OSError("Incomplete write to the COM port.")
        data = self.link.read_until(size=160)
        if not data.endswith(b"\n"):
            raise TimeoutError(f"{self.port} did not respond. Check the connection and AtomPI.ino.")
        return data.decode("ascii").strip()

    def send(self, command, seq=0):
        line = self.request(command)
        parts = line.split()
        if (len(parts) != 6 or parts[:3] != ["OK", command.split()[0], str(seq)]
                or parts[3] not in ("BASE", "ARMED", "PI", "TIMEOUT")):
            raise RuntimeError(f"Arduino response {line!r}")
        result = State(parts[3], int(parts[4]), int(parts[5]))
        if not 0 <= result.pwm <= 255 or not 0 <= result.dt <= 60000:
            raise RuntimeError(f"Invalid response {line!r}")
        return result

    def sample(self, n):
        self.seq = (self.seq + 1) % 60001
        return self.send(f"N {self.seq} {n:.9g}", self.seq)

    def __exit__(self, exc_type, exc, tb):
        try:
            if self.request("STOP") != "OK STOP":
                raise RuntimeError("Arduino did not confirm STOP.")
        except Exception:
            if exc_type is None:
                raise
        finally:
            self.link.close()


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
            raise RuntimeError(f"Another process is using the file or access is denied. {path}") from exc
        yield


def ensure_empty_if_missing(path):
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
    if pending.stat().st_size > 128:
        raise ValueError("The file must contain one number.")
    return valid_number(pending.read_text(encoding="utf-8-sig").strip())


class Bridge(threading.Thread):
    """Поток обмена. Приоритет имеют действия пользователя, затем новый кадр."""
    def __init__(self, cfg, path=DEFAULT_FILE, poll_ms=5, max_age_ms=500):
        super().__init__(name="AtomPI-Serial")
        self.cfg = cfg
        self.path = Path(path).resolve()
        self.interval = poll_ms / 1000
        self.max_age = max_age_ms
        self.events = queue.Queue()
        self.commands = queue.Queue()
        self.halt = threading.Event()

    def run(self):
        error = None
        try:
            with only_reader(self.path), Board(self.cfg.port) as board:
                if not self.halt.is_set():
                    self.loop(board)
        except Exception as exc:
            error = str(exc)
        finally:
            self.events.put(("closed", error))

    def loop(self, board):
        pending = self.path.with_name(self.path.name + ".pending")
        ensure_empty_if_missing(self.path)
        if pending.exists():
            os.replace(pending, self.path.with_name(self.path.name + ".unconfirmed"))
        state = board.send(self.cfg.serial_line())
        if state.mode != "BASE":
            raise RuntimeError("Arduino failed to enter Base mode.")
        ready_ns = time.time_ns()
        self.events.put(("connected", (board.port, state)))
        next_ping = time.monotonic() + .10
        while not self.halt.is_set():
            try:
                action, value = self.commands.get_nowait()
            except queue.Empty:
                action = None
            if action is not None:
                if action == "lock":
                    state = board.send("LOCK 1" if value else "LOCK 0")
                    if state.locked != value:
                        raise RuntimeError("Arduino did not confirm the requested Lock state.")
                    ready_ns = time.time_ns()
                elif action == "cfg":
                    if state.locked:
                        raise RuntimeError("Cannot send settings while locked.")
                    if value.port != self.cfg.port:
                        raise ValueError("Disconnect before changing the port.")
                    state = board.send(value.serial_line())
                    self.cfg = value
                else:
                    raise RuntimeError("Unknown command.")
                self.events.put((action, state))
                continue

            if time.monotonic() >= next_ping:
                current = board.send("PING")
                if current.mode != state.mode or current.pwm != state.pwm:
                    state = current
                    self.events.put(("status", state))
                next_ping = time.monotonic() + .10

            if not claim(self.path, pending):
                self.halt.wait(self.interval)
                continue
            stamp = pending.stat().st_mtime_ns
            age = (time.time_ns() - stamp) / 1e6
            if stamp < ready_ns or age < -20 or age >= min(self.max_age, self.cfg.timeout_ms):
                pending.unlink()
                continue
            try:
                n = read_value(pending)
            except (ValueError, OverflowError):
                pending.unlink()
                self.events.put(("notice", "Invalid atom count. Frame skipped."))
                continue
            if self.halt.is_set():
                break
            state = board.sample(n)
            pending.unlink()
            self.events.put(("sample", (n, state)))
