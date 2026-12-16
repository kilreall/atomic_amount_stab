"""AtomPI. Отдельная программа связи. В обработчике КГ нужен только kg_writer."""
import argparse
from pathlib import Path
import queue
import sys
import threading
from atom_pi import CONFIG, DEFAULT_FILE, Bridge, Settings, Session, PI_FIELDS


def console(args):
    session = Session(args.config)
    bridge = Bridge(session.active, args.file, args.poll_ms, args.max_age_ms)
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
                print(port, "Commands  lock, unlock, base 51, target 1e7, kp 2e-5, ki 1e-6, timeout_ms 1000, reload, q", flush=True)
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
                if kind == "lock" and not locked and session.queued:
                    cfg = session.unlock_confirmed()
                    bridge.commands.put(("cfg", cfg))
                    busy = True
                print(data.mode, f"N={n}", f"PWM={data.pwm}/255", flush=True)
            if not connected or busy or inputs.empty():
                continue
            cmd = inputs.get_nowait()
            if cmd == "q":
                break
            if cmd in ("lock", "unlock"):
                bridge.commands.put(("lock", cmd == "lock"))
                busy = True
            elif cmd == "reload" or cmd.partition(" ")[0] in (*PI_FIELDS, "base"):
                try:
                    if cmd == "reload":
                        fresh = Settings.read(args.config)
                        if fresh.port != session.active.port:
                            raise ValueError("Disconnect before changing the port.")
                        changes = {key: getattr(fresh, key) for key in PI_FIELDS}
                    else:
                        key, _, raw = cmd.partition(" ")
                        val = int(raw) if key in ("base", "timeout_ms") else float(raw.replace(",", "."))
                        changes = {key: val}
                    if locked:
                        session.stage(**changes)
                        print("Pending until unlock", session.queued, flush=True)
                    else:
                        cfg = session.apply(**changes)
                        bridge.commands.put(("cfg", cfg))
                        busy = True
                except (KeyError, ValueError, TypeError, OSError, OverflowError) as exc:
                    print(exc, flush=True)
            else:
                print("lock / unlock / base / target / kp / ki / timeout_ms / reload / q")
    except KeyboardInterrupt:
        pass
    finally:
        bridge.halt.set()
        bridge.join()
        session.finish()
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
