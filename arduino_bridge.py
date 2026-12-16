"""AtomPI. Отдельная программа связи. В обработчике КГ нужен только kg_writer."""
import argparse
from dataclasses import replace
from pathlib import Path
import queue
import sys
import threading
from atom_pi import CONFIG, DEFAULT_FILE, Bridge, Settings


def console(args):
    cfg = Settings.read(args.config)
    bridge = Bridge(cfg, args.file, args.poll_ms, args.max_age_ms)
    inputs = queue.Queue()

    def keyboard():
        try:
            while True:
                inputs.put(input().strip().lower())
        except EOFError:
            inputs.put("q")

    bridge.start()
    connected = locked = busy = False
    try:
        while True:
            try:
                kind, data = bridge.events.get(timeout=.03)
            except queue.Empty:
                kind = None
            if kind == "closed":
                print(data or "Disconnected")
                return int(bool(data))
            if kind == "connected":
                port, data = data
                connected = True
                print(port, "Commands  lock, unlock, base 10, reload, q", flush=True)
                threading.Thread(target=keyboard, daemon=True).start()
            if kind == "notice":
                print(data)
            elif kind:
                n = ""
                if kind == "sample":
                    n, data = data
                if kind in ("lock", "cfg"):
                    busy = False
                locked = data.locked
                print(data.mode, f"N={n}", f"PWM={data.pwm}/255", flush=True)
            if not connected or busy or inputs.empty():
                continue
            cmd = inputs.get_nowait()
            if cmd == "q":
                break
            if cmd in ("lock", "unlock"):
                bridge.commands.put(("lock", cmd == "lock"))
                busy = True
            elif cmd.startswith("base ") or cmd == "reload":
                try:
                    candidate = (Settings.read(args.config) if cmd == "reload" else
                                 replace(cfg, base=float(cmd.split()[1].replace(",", "."))))
                    if candidate.port != cfg.port or (locked and candidate.base != cfg.base):
                        raise ValueError("Unlock to change Base. Disconnect to change the port.")
                    candidate.save(args.config)
                    cfg = candidate
                    bridge.commands.put(("cfg", cfg))
                    busy = True
                except (ValueError, TypeError, OSError) as exc:
                    print(exc)
            else:
                print("lock / unlock / base 10 / reload / q")
    except KeyboardInterrupt:
        pass
    finally:
        bridge.halt.set()
        bridge.join()
    return 0


def main():
    parser = argparse.ArgumentParser(description="Atoms number stabilization • Arduino UNO R3")
    parser.add_argument("--file", type=Path, default=DEFAULT_FILE)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--poll-ms", type=int, default=5)
    parser.add_argument("--max-age-ms", type=int, default=500)
    parser.add_argument("--console", action="store_true")
    args = parser.parse_args()
    args.file, args.config = args.file.resolve(), args.config.resolve()
    if args.file.suffix.lower() != ".txt" or args.config.suffix.lower() != ".json":
        parser.error("Select separate .txt and .json files.")
    if min(args.poll_ms, args.max_age_ms) < 1:
        parser.error("Intervals must be positive.")
    if args.console:
        return console(args)
    from interface import launch
    return launch(args)


if __name__ == "__main__":
    sys.exit(main())
