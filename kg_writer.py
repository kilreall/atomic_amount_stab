"""Передача одного результата из обработчика КГ. Нужен только Python 3.8+.

Импорт в обработчике: from kg_writer import write_atoms
Один вызов на достоверный кадр: write_atoms(N)
По умолчанию обе программы работают с atoms.txt рядом с этим модулем.
"""

import argparse
import math
import os
import tempfile
import time
import warnings
from pathlib import Path

# Если обе программы находятся в одной папке, путь менять не требуется.
DEFAULT_FILE = Path(__file__).resolve().with_name("atoms.txt")


def valid_number(value):
    """Вернуть конечное число атомов в диапазоне 0…1e15. Ноль — реальный отсчёт."""
    if isinstance(value, bool):
        raise ValueError("Enter a numeric atom count.")
    n = float(value)
    if not math.isfinite(n) or not 0 <= n <= 1e15:
        raise ValueError("Atom count must be between 0 and 1e15")
    return n


def replace_file(source, destination):
    """Опубликовать готовый файл. На Windows временная блокировка может длиться несколько мс."""
    attempts = 4
    for attempt in range(attempts):
        try:
            os.replace(source, destination)
            return
        except PermissionError:
            if attempt == attempts - 1:
                raise
            time.sleep(0.001)


def atomic_write(path, text):
    """Публикуем только готовый файл. Временный файл на том же диске."""
    path = Path(path)
    temporary_path = None
    try:
        # Временный файл создаётся в папке назначения для атомарной замены.
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            newline="\n",
            dir=str(path.parent),
            prefix=path.name + ".",
            suffix=".tmp",
            delete=False,
        ) as temporary:
            temporary_path = Path(temporary.name)
            temporary.write(text)

        # На Windows нужно закрыть временный файл перед переименованием.
        replace_file(temporary_path, path)
    except BaseException:
        if temporary_path is not None:
            temporary_path.unlink(missing_ok=True)
        raise


def write_atoms(N, path=DEFAULT_FILE):
    """Записать в path последнее N. True подтверждает запись файла на ПК.

    Каждый вызов заменяет предыдущую запись. При пропуске кадра не вызывайте
    эту функцию. Ошибки записи возвращают False и выводят предупреждение.
    """
    try:
        n = valid_number(N)
        atomic_write(path, format(n, ".16g") + "\n")
        return True
    except (ValueError, TypeError, OverflowError, OSError) as exc:
        warnings.warn(f"Could not write measurement to {path}. {exc}", RuntimeWarning, stacklevel=2)
        return False


def main():
    """Записать одно значение из командной строки для проверки обмена."""
    parser = argparse.ArgumentParser(description="Write one atom count manually")
    parser.add_argument("N", type=float)
    parser.add_argument("--file", type=Path, default=DEFAULT_FILE)
    args = parser.parse_args()
    if not write_atoms(args.N, args.file):
        raise SystemExit(1)
    print(f"Wrote N = {args.N:.16g} to {args.file.resolve()}")


if __name__ == "__main__":
    main()
