"""Отдельный процесс для передачи данных из atoms.txt на Arduino UNO R3."""
import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import queue
import sys
import threading
import time

from atom_pid import AtomPID, DEFAULT_CONFIG, parse_config
from kg_writer import DEFAULT_FILE, atomic_write, valid_number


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
            raise RuntimeError(f"Файл занят другой программой связи или недоступен. {path}") from exc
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
        raise ValueError("В файле ожидается одно число")
    return valid_number(pending.read_text(encoding="utf-8-sig").strip())


def run_bridge(path, config, stop, report, poll_ms=5, max_age_ms=500):
    """Один поток последовательно обрабатывает команды и подтверждения Serial."""
    path = Path(path).resolve()
    config = Path(config).resolve()
    if path.suffix.lower() != ".txt" or path == config:
        raise ValueError("Нужен отдельный TXT-файл только для обмена")
    pending = path.with_name(path.name + ".pending")
    with only_reader(path):
        ensure_empty_if_missing(path)
        if pending.exists():
            # Потеря подтверждения не означает, что Arduino не выполнила команду.
            previous = path.with_name(path.name + ".unconfirmed")
            os.replace(pending, previous)
            report("notice", f"Сохранён неподтверждённый пакет {previous.name}. Повтора нет.")
        report("status", "Подключение к Arduino…")
        with AtomPID(config) as led:
            ready_ns = time.time_ns()
            report("status", f"{led.port}   •   Параметры приняты. Ожидание нового измерения")
            next_config = 0.0
            last_ack = None
            count = 0
            while not stop.is_set():
                now = time.monotonic()
                if now >= next_config:
                    if led.reload_settings():
                        last_ack = None
                        report("status", f"{led.port}   •   Настройки применены. ПИД сброшен")
                    next_config = now + 0.2
                if last_ack is not None and (now - last_ack) * 1000 >= led.timeout_ms:
                    report("status", f"{led.port}   •   Пауза в данных. Истёк тайм-аут ПИД")
                    last_ack = None
                if not claim(path, pending):
                    stop.wait(poll_ms / 1000)
                    continue

                # После получения файла работаем только с .pending.
                # Не трогаем новый atoms.txt даже при одинаковых значениях N.
                stamp = pending.stat().st_mtime_ns
                try:
                    n = read_value(pending)
                except (ValueError, OverflowError) as exc:
                    led.stop()
                    last_ack = None
                    report("notice", f"Некорректное N. Выход выключен. {exc}")
                    pending.unlink()
                    continue
                age = (time.time_ns() - stamp) / 1e6
                if stamp < ready_ns or age < -20 or age >= min(max_age_ms, led.timeout_ms):
                    report("notice", "Пропущено измерение до подключения или с истёкшим сроком.")
                    pending.unlink()
                    continue
                if stop.is_set():
                    break
                state = led.send_atoms(n)
                last_ack = time.monotonic()
                pending.unlink()
                count += 1
                report("sample", (led.port, count, n, state, max(0, age)))
                # UNO измеряет dt в целых миллисекундах. Не допускаем dt = 0
                # даже при мгновенном ответе и двух записях почти одновременно.
                stop.wait(0.002)


def console(args):
    def log(kind, data):
        if kind == "sample":
            port, count, n, reply, age = data
            data = (f"{port}  #{count}  N={n:.12g}  PWM={reply.pwm}/255 "
                    f"({reply.pwm_pct:.2f} %)  dt={reply.dt_ms} ms  TXT={age:.1f} ms")
        print(time.strftime("%H:%M:%S"), data, flush=True)

    print(f"Файл обмена: {args.file}\nНастройки: {args.config}\nВыход по Ctrl+C")
    try:
        run_bridge(args.file, args.config, threading.Event(), log,
                   args.poll_ms, args.max_age_ms)
    except KeyboardInterrupt:
        print("Остановлено.")
    except Exception as exc:
        print(f"Ошибка связи: {exc}", file=sys.stderr)
        return 1
    return 0


def gui(args):
    import tkinter as tk
    from tkinter import messagebox, ttk

    root = tk.Tk()
    root.title("КГ  |  Стабилизация числа атомов")
    root.resizable(True, False)
    root.columnconfigure(0, weight=1)
    body = ttk.Frame(root, padding=18)
    body.grid(sticky="ew")
    body.columnconfigure(0, weight=1)
    ttk.Label(body, text="Число атомов", font=("Segoe UI", 16, "bold")).grid(
        row=0, column=0, sticky="w")
    status = tk.StringVar(value="Отключено")
    ttk.Label(body, textvariable=status, wraplength=560).grid(
        row=1, column=0, sticky="w", pady=(3, 10))
    live = ttk.LabelFrame(body, text="Последний подтверждённый кадр", padding=10)
    live.grid(row=2, column=0, sticky="ew")
    values = []
    for i, title in enumerate(("Число атомов", "ШИМ", "Интервал", "Кадров")):
        live.columnconfigure(i, weight=1)
        ttk.Label(live, text=title).grid(row=0, column=i, sticky="w", padx=5)
        v = tk.StringVar(value="—")
        values.append(v)
        ttk.Label(live, textvariable=v, font=("Segoe UI", 11, "bold")).grid(
            row=1, column=i, sticky="w", padx=5)

    box = ttk.LabelFrame(body, text="Параметры Arduino", padding=10)
    box.grid(row=3, column=0, sticky="ew", pady=(12, 8))
    cfg = parse_config(args.config.read_text(encoding="utf-8-sig"))
    controls = {}
    groups = [
        [("port", "COM-порт"), ("target", "Уставка N"), ("kp", "Kp"),
         ("ki", "Ki"), ("kd", "Kd")],
        [("bias_pct", "Смещение, %"), ("limit_pct", "Предел ШИМ, %"),
         ("tau_d", "Фильтр D, с"), ("timeout_ms", "Тайм-аут, мс")],
    ]
    for j, group in enumerate(groups):
        box.columnconfigure(j * 2 + 1, weight=1)
        for i, (key, label) in enumerate(group):
            ttk.Label(box, text=label).grid(row=i, column=j*2, sticky="w", padx=(8, 8))
            field = ttk.Entry(box, width=17)
            field.grid(row=i, column=j*2+1, sticky="ew", padx=(0, 10), pady=3)
            field.insert(0, str(cfg[key]))
            controls[key] = field
    ttk.Label(box, text="Изменение параметров сбрасывает интегратор ПИД.").grid(
        row=5, column=0, columnspan=4, sticky="w", padx=8, pady=(8, 0))

    ttk.Label(body, text=f"Файл обмена\n{args.file}", wraplength=560).grid(
        row=4, column=0, sticky="w", pady=(2, 10))
    actions = ttk.Frame(body)
    actions.grid(row=5, column=0, sticky="ew")
    messages = queue.Queue()
    stop = threading.Event()
    closing = False
    active = False

    def save():
        try:
            settings = {}
            for key, entry in controls.items():
                text = entry.get().strip()
                if key == "port":
                    settings[key] = text
                elif key == "timeout_ms":
                    settings[key] = int(text)
                else:
                    settings[key] = float(text.replace(",", "."))
            data = json.dumps(settings, indent=2, ensure_ascii=False) + "\n"
            parse_config(data)
            atomic_write(args.config, data)
        except (ValueError, OverflowError, OSError) as exc:
            messagebox.showerror("Проверьте параметры", str(exc), parent=root)
            return False
        status.set("Параметры сохранены в JSON")
        return True

    def worker():
        error = None
        try:
            run_bridge(args.file, args.config, stop,
                       lambda kind, data: messages.put((kind, data)),
                       args.poll_ms, args.max_age_ms)
        except Exception as exc:
            error = str(exc)
        finally:
            messages.put(("done", error))

    def start():
        nonlocal active
        if active or not save():
            return
        stop.clear()
        active = True
        for v in values:
            v.set("—")
        start_btn.configure(state="disabled")
        controls["port"].configure(state="disabled")
        stop_btn.configure(state="normal")
        threading.Thread(target=worker, name="UNO-Serial").start()

    def halt():
        stop_btn.configure(state="disabled")
        status.set("Остановка…")
        stop.set()

    def close_window():
        nonlocal closing
        if active:
            closing = True
            halt()
        else:
            root.destroy()

    def update():
        nonlocal active
        while not messages.empty():
            kind, data = messages.get_nowait()
            if kind == "done":
                active = False
                if closing:
                    root.destroy()
                    return
                start_btn.configure(state="normal")
                controls["port"].configure(state="normal")
                stop_btn.configure(state="disabled")
                status.set("Отключено" if data is None else f"Ошибка. {data}")
            elif kind == "sample":
                port, count, n, reply, age = data
                for v, t in zip(values, (f"{n:.12g}", f"{reply.pwm_pct:.2f} %",
                                         f"{reply.dt_ms} мс", str(count))):
                    v.set(t)
                status.set(f"{port}   •   Получено подтверждение в {time.strftime('%H:%M:%S')}"
                           f"   •   Возраст записи при чтении {age:.0f} мс")
            else:
                status.set(data)
        root.after(60, update)

    start_btn = ttk.Button(actions, text="Подключить", command=start)
    start_btn.pack(side="left")
    stop_btn = ttk.Button(actions, text="Остановить", command=halt, state="disabled")
    stop_btn.pack(side="left", padx=8)
    ttk.Button(actions, text="Сохранить параметры", command=save).pack(side="right")
    root.protocol("WM_DELETE_WINDOW", close_window)
    root.after(60, update)
    root.mainloop()


def main():
    parser = argparse.ArgumentParser(description="КГ → TXT → Arduino UNO R3")
    parser.add_argument("--console", action="store_true", help="работать без окна")
    parser.add_argument("--file", type=Path, default=DEFAULT_FILE, help="общий TXT-файл")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="JSON с настройками")
    parser.add_argument("--poll-ms", type=int, default=5, help="пауза при пустом файле, мс")
    parser.add_argument("--max-age-ms", type=int, default=500, help="срок актуальности N, мс")
    args = parser.parse_args()
    args.file, args.config = args.file.resolve(), args.config.resolve()
    if args.file.suffix.lower() != ".txt" or args.config.suffix.lower() != ".json":
        parser.error("Нужны отдельные файлы .txt и .json")
    if min(args.poll_ms, args.max_age_ms) < 1:
        parser.error("Интервалы должны быть положительными")
    if args.console:
        return console(args)
    try:
        gui(args)
    except Exception as exc:
        print(f"Ошибка запуска окна. {exc}\nДля консольного режима добавьте --console.",
              file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
