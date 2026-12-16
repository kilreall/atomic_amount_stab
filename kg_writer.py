"""Запись из программы КГ. Только стандартная библиотека Python 3.8+."""
import argparse
import math
import os
from pathlib import Path
import tempfile
import time
import warnings

# Если обе программы находятся в одной папке, путь менять не требуется.
DEFAULT_FILE = Path(__file__).resolve().with_name("atoms.txt")


def valid_number(value):
    """Ноль допустим только как реальный результат измерения."""
    if isinstance(value, bool):
        raise ValueError("Ожидалось число атомов")
    n = float(value)
    if not math.isfinite(n) or not 0 <= n <= 1e15:
        raise ValueError("Число атомов должно быть в пределах 0…1e15")
    return n


def atomic_write(path, text):
    """Публикуем только готовый файл. Временный файл на том же диске."""
    path = Path(path)
    f = tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", newline="\n",
                                    dir=str(path.parent), prefix=path.name + ".",
                                    suffix=".tmp", delete=False)
    try:
        with f:
            f.write(text)
        for attempt in range(4):
            try:
                os.replace(f.name, path)
                return
            except PermissionError:
                # На Windows кратковременно бывает открыт дескриптор файла.
                if attempt == 3:
                    raise
                time.sleep(0.001)
    except BaseException:
        Path(f.name).unlink(missing_ok=True)
        raise


def write_atoms(N, path=DEFAULT_FILE):
    """Один вызов на достоверный кадр. True означает успешную запись на ПК."""
    try:
        n = valid_number(N)
        atomic_write(path, format(n, ".16g") + "\n")
        return True
    except (ValueError, TypeError, OverflowError, OSError) as exc:
        warnings.warn(f"КГ: измерение не записано в {path}. {exc}", RuntimeWarning,
                      stacklevel=2)
        return False


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Записать одно значение N вручную")
    parser.add_argument("N", type=float)
    parser.add_argument("--file", type=Path, default=DEFAULT_FILE)
    args = parser.parse_args()
    if not write_atoms(args.N, args.file):
        raise SystemExit(1)
    print(f"Записано N = {args.N:.16g} в {args.file.resolve()}")
