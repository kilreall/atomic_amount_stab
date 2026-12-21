"""Запуск AtomPI с окном или в консоли. В обработчик КГ импортируется только kg_writer."""

import argparse
import queue
import sys
import threading
from pathlib import Path

from atom_pi import (
    CONFIG,
    PI_FIELDS,
    Bridge,
    Session,
    Settings,
    parse_setting,
)

# 1. Запуск программы


def parse_arguments():
    """Прочитать пути и временные интервалы командной строки."""
    parser = argparse.ArgumentParser(description="Atoms number stabilization • Arduino UNO R3")
    parser.add_argument("--file", type=Path, help="Override the saved input file for this run")
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--poll-ms", type=int, default=5)
    parser.add_argument("--max-age-ms", type=int, default=500)
    parser.add_argument("--console", action="store_true")
    args = parser.parse_args()
    args.config = args.config.resolve()
    if args.file is not None:
        args.file = args.file.resolve()
    if (args.file and args.file.suffix.lower() != ".txt") or args.config.suffix.lower() != ".json":
        parser.error("Select separate .txt and .json files.")
    if min(args.poll_ms, args.max_age_ms) < 1:
        parser.error("Intervals must be positive.")
    return args


def main():
    """Запустить выбранный интерфейс. Консоль работает без установки PyQt5."""
    args = parse_arguments()
    if args.console:
        return console(args)
    from interface import launch

    return launch(args)


# 2. Ввод в консоли

COMMANDS = (
    "Commands  lock, unlock, base 51, target 1e7, kp 2e-5, ki 1e-6, timeout_ms 1000, reload, q"
)


def keyboard(inputs):
    """Читать строки в отдельном потоке, чтобы ожидание Enter не блокировало обмен."""
    try:
        while True:
            command = input().strip().lower()
            inputs.put(command)
            if command == "q":
                return
    except EOFError:
        inputs.put("q")


def parse_changes(command, session):
    """Преобразовать команду изменения параметра или reload в словарь правок."""
    if command == "reload":
        fresh = Settings.read(session.path)
        if fresh.port != session.active.port:
            raise ValueError("Disconnect before changing the port.")
        # Текущий ручной ШИМ сохраняется в файле только при выходе.
        return {key: getattr(fresh, key) for key in PI_FIELDS}

    key, _, raw = command.partition(" ")
    if key not in (*PI_FIELDS, "base"):
        raise ValueError("lock / unlock / base / target / kp / ki / timeout_ms / reload / q")
    return {key: parse_setting(key, raw)}


# 3. Обмен консоли с рабочим потоком


class Console:
    """Обрабатывает команды по очереди, дожидаясь подтверждения каждой от UNO."""

    def __init__(self, session, bridge):
        """Связать настройки опыта и поток Serial с очередью клавиатуры."""
        self.session = session
        self.bridge = bridge
        self.inputs = queue.Queue()
        self.locked = False
        self.waiting_for_reply = False

    def execute(self, command):
        """Выполнить команду пользователя или отложить настройки до снятия Lock."""
        if command in ("lock", "unlock"):
            self.bridge.set_lock(command == "lock")
            self.waiting_for_reply = True
            return

        changes = parse_changes(command, self.session)
        if self.locked:
            self.session.stage(**changes)
            print("Pending until unlock", self.session.queued, flush=True)
            return

        settings = self.session.apply(**changes)
        self.bridge.configure(settings)
        self.waiting_for_reply = True

    def handle_event(self, kind, data):
        """Показать ответ платы и при подтверждении LOCK 0 отправить черновик."""
        if kind == "notice":
            print(data, flush=True)
            return

        atom_count = ""
        if kind == "connected":
            port, state = data
            print(port, COMMANDS, flush=True)
            threading.Thread(target=keyboard, args=(self.inputs,), daemon=True).start()
        elif kind == "sample":
            atom_count, state = data
        else:
            state = data

        self.locked = state.locked
        if kind in ("lock", "cfg"):
            self.waiting_for_reply = False
        if kind == "lock" and not self.locked and self.session.queued:
            self.bridge.configure(self.session.unlock_confirmed())
            self.waiting_for_reply = True

        print(state.mode, f"N={atom_count}", f"PWM={state.pwm}/255", flush=True)

    def run(self):
        """Обрабатывать события и ввод до q или закрытия порта. Вернуть код выхода."""
        while True:
            try:
                kind, data = self.bridge.events.get(timeout=0.03)
            except queue.Empty:
                pass
            else:
                if kind == "closed":
                    print(data or "Disconnected")
                    return int(bool(data))
                self.handle_event(kind, data)

            if self.waiting_for_reply:
                continue
            try:
                command = self.inputs.get_nowait()
            except queue.Empty:
                continue
            if command == "q":
                return 0
            try:
                self.execute(command)
            except (KeyError, ValueError, TypeError, OSError, OverflowError) as exc:
                print(exc, flush=True)


def console(args):
    """Открыть сеанс связи, а при выходе дождаться STOP и сохранить Base."""
    session = Session(args.config)
    path = session.active.measurement_path(args.file)
    bridge = Bridge(session.active, path, args.poll_ms, args.max_age_ms)
    bridge.start()
    try:
        return Console(session, bridge).run()
    except KeyboardInterrupt:
        return 0
    finally:
        bridge.halt.set()
        bridge.join()
        session.finish()


if __name__ == "__main__":
    sys.exit(main())
