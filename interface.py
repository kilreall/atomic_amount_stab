"""Окно AtomPI. Обмен с UNO и чтение файла идут в отдельном потоке."""
import queue
import sys
from PyQt5 import QtCore as C, QtWidgets as W, QtGui as G
from serial.tools import list_ports
from atom_pi import Session, Bridge, PI_FIELDS


STYLE = """
QWidget { color: #172f42; font-size: 14px; }
QWidget#main { background: #eff3f6; }
QFrame#card { background: white; border: 1px solid #d5dfe6; border-radius: 10px; }
QLabel { background: transparent; }
QLabel#title { font-size: 21px; font-weight: 700; }
QLabel#heading { font-size: 15px; font-weight: 700; }
QLabel#muted { color: #52697a; font-size: 13px; }
QLabel#number { font-size: 25px; font-weight: 600; }
QLabel#mode { font-size: 13px; font-weight: 600; }
QLineEdit, QComboBox {
  background: #fbfcfe; border: 1px solid #bdcdd8; border-radius: 5px;
  min-height: 23px; padding: 5px 8px; selection-background-color: #166695;
}
QLineEdit:focus, QComboBox:focus { border: 1px solid #146dba; background: #ffffff; }
QLineEdit:disabled, QComboBox:disabled { color: #536978; background: #edf2f5; }
QComboBox QLineEdit { padding: 0; background: transparent; border: 0; }
QPushButton { background: white; font-weight: 600; color: #204862; padding: 0 15px;
  border: 1px solid #b4c8d6; border-radius: 6px; min-height: 34px; }
QPushButton:hover { background: #eff7fc; }
QPushButton#connect { background: #175f9f; color: white; border-color: #175f9f; }
QPushButton#connect:hover { background: #114f86; }
QPushButton#lock:checked { background: #087762; color: white; border-color: #087762; }
QPushButton:disabled, QPushButton#connect:disabled { background: #e8eef2; color: #8093a0;
  border-color: #d7e1e8; }
QProgressBar { background: #e8eff4; border: 0; border-radius: 3px; }
QProgressBar::chunk { background: #138575; border-radius: 3px; }
"""


def label(text, style="muted"):
    w = W.QLabel(text)
    w.setObjectName(style)
    w.setTextFormat(C.Qt.PlainText)
    return w


def card():
    frame = W.QFrame()
    frame.setObjectName("card")
    box = W.QGridLayout(frame)
    box.setContentsMargins(16, 13, 16, 14)
    box.setHorizontalSpacing(14)
    box.setVerticalSpacing(7)
    return frame, box


def number(v):
    return f"{v:.12g}"


class Ports(W.QComboBox):
    def showPopup(self):
        current = self.currentText()
        ports = ["auto"] + sorted(p.device for p in list_ports.comports())
        self.clear()
        self.addItems(ports)
        self.setCurrentText(current)
        super().showPopup()


class Window(W.QWidget):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.session = Session(args.config)
        self.bridge = None
        self.connected = self.locked = self.pending = self.closing = False
        self.count = 0
        self.fields = {}
        self.setObjectName("main")
        self.setWindowTitle("AtomPI  ·  Atoms number stabilization")
        self.setMinimumWidth(570)
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(19, 16, 19, 14)
        layout.setSpacing(11)
        header = W.QHBoxLayout()
        header.addWidget(label("Atoms number stabilization", "title"))
        self.mode = label("Disconnected", "mode")
        header.addStretch()
        header.addWidget(self.mode)
        layout.addLayout(header)

        link, row = card()
        row.addWidget(label("COM port"), 0, 0)
        self.port = Ports()
        self.port.setEditable(True)
        self.port.setEditText(self.cfg.port)
        self.port.setToolTip("Select the UNO port or use auto detection")
        row.addWidget(self.port, 0, 1)
        row.setColumnStretch(1, 1)
        self.connect_btn = W.QPushButton("Connect")
        self.connect_btn.setObjectName("connect")
        self.connect_btn.setMinimumWidth(125)
        self.connect_btn.clicked.connect(self.toggle_connect)
        row.addWidget(self.connect_btn, 0, 2)
        layout.addWidget(link)

        live, group = card()
        self.atoms = label("—", "number")
        self.pwm = label("—", "number")
        self.count_text = label("Frames  0")
        self.gauge = W.QProgressBar()
        self.gauge.setRange(0, 255)
        self.gauge.setValue(0)
        self.gauge.setTextVisible(False)
        self.gauge.setFixedHeight(7)
        for i, caption in enumerate(("Atom count", "PWM on D9")):
            group.addWidget(label(caption), 0, i)
            group.setColumnStretch(i, 1)
        group.addWidget(self.atoms, 1, 0)
        group.addWidget(self.pwm, 1, 1)
        group.addWidget(self.count_text, 2, 0)
        group.addWidget(self.gauge, 2, 1)
        layout.addWidget(live)

        base_box, base_row = card()
        base_row.addWidget(label("Base  ·  0–255", "heading"), 0, 0)
        base_row.addWidget(label("Manual PWM  ·  Saved on exit"), 1, 0)
        base_row.setColumnStretch(0, 1)
        base_row.setColumnStretch(1, 1)
        self.base = self.field("base", "Integer from 0 to 255. Press Enter or move the pointer out of the field to apply.")
        base_row.addWidget(self.base, 0, 1, 2, 1)
        layout.addWidget(base_box)

        pi_box, pi = card()
        pi.addWidget(label("PI controller", "heading"), 0, 0, 1, 2)
        self.lock_btn = W.QPushButton("Lock")
        self.lock_btn.setObjectName("lock")
        self.lock_btn.setCheckable(True)
        self.lock_btn.setMinimumWidth(125)
        self.lock_btn.clicked.connect(self.toggle_lock)
        self.lock_btn.setToolTip("Enable PI control or return to Base")
        pi.addWidget(self.lock_btn, 0, 3)
        items = [("target", "Set Point", "Target atom count"),
                 ("timeout_ms", "Timeout, ms", "Maximum gap between measurements while locked (100–60000 ms)"),
                 ("kp", "Kp", "PWM counts per atom"),
                 ("ki", "Ki", "PWM counts per atom per frame")]
        self.tips = {key: tip for key, _, tip in items}
        for i, (name, title, tip) in enumerate(items):
            r, c = i // 2 + 1, (i % 2) * 2
            pi.addWidget(label(title), r, c)
            pi.addWidget(self.field(name, tip), r, c+1)
            pi.setColumnStretch(c+1, 1)
        self.queue_note = label("")
        self.queue_note.setStyleSheet("color: #915602; font-size: 13px;")
        self.queue_note.setWordWrap(True)
        self.queue_note.hide()
        pi.addWidget(self.queue_note, 3, 0, 1, 4)
        layout.addWidget(pi_box)

        self.note = label("Connect to the UNO to read measurements.")
        self.note.setWordWrap(True)
        self.note.setMinimumHeight(20)
        layout.addWidget(self.note)
        file_info = label("Input file   ·   " + args.file.name)
        file_info.setTextInteractionFlags(C.Qt.TextSelectableByMouse)
        file_info.setWordWrap(True)
        file_info.setToolTip(str(args.file))
        file_info.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Preferred)
        layout.addWidget(file_info)
        self.ticker = C.QTimer(self)
        self.ticker.timeout.connect(self.receive)
        self.ticker.start(30)
        self.controls()
        self.resize(600, self.sizeHint().height())
        self.connect_btn.setFocus()

    @property
    def cfg(self):
        return self.session.active

    def show_drafts(self, restore=False):
        drafts = self.session.queued
        for key in PI_FIELDS:
            field = self.fields[key]
            active = number(getattr(self.cfg, key))
            if restore:
                field.setText(active)
            if key in drafts:
                field.setStyleSheet("background: #fff4d9; border: 1px solid #d59c37;")
                field.setToolTip(f"Active value: {active}. The new value applies on unlock.")
            else:
                field.setStyleSheet("")
                field.setToolTip(self.tips[key])
        self.queue_note.setText("Highlighted changes will be applied and saved on unlock.")
        self.queue_note.setVisible(bool(drafts))

    def discard_drafts(self):
        self.session.queued.clear()
        self.show_drafts(restore=True)

    def field(self, key, tip):
        entry = W.QLineEdit(number(getattr(self.cfg, key)))
        entry.setToolTip(tip)
        entry.setMinimumWidth(106)
        if key == "base":
            entry.returnPressed.connect(lambda: self.commit("base"))
            entry.installEventFilter(self)
        else:
            entry.editingFinished.connect(lambda k=key: self.commit(k))
        self.fields[key] = entry
        return entry

    def msg(self, text, error=False):
        self.note.setText(text)
        self.note.setStyleSheet("color: #ac3729" if error else "color: #475f71")

    def eventFilter(self, source, event):
        # Leaving with the mouse confirms a complete edit. Typing never sends PWM.
        if source is getattr(self, "base", None) and source.isEnabled() and source.isModified():
            if event.type() == C.QEvent.Leave or (
                event.type() == C.QEvent.FocusOut and event.reason() == C.Qt.MouseFocusReason
            ):
                self.commit("base")
        return super().eventFilter(source, event)

    def commit(self, key):
        if self.pending or (key == "base" and self.locked):
            return False
        field = self.fields[key]
        try:
            raw = field.text().strip().replace(",", ".")
            value = int(raw) if key in ("base", "timeout_ms") else float(raw)
            if self.locked:
                self.session.stage(**{key: value})
                self.show_drafts()
            elif value != getattr(self.cfg, key):
                cfg = self.session.apply(**{key: value})
                if self.connected and not self.bridge.halt.is_set():
                    self.bridge.commands.put(("cfg", cfg))
                elif key == "base":
                    self.msg("Base updated. It will be saved on exit.")
                else:
                    self.msg("Settings saved.")
            field.setModified(False)
            return True
        except (ValueError, OverflowError, OSError) as exc:
            value = self.session.queued.get(key, getattr(self.cfg, key))
            field.setText(number(value))
            self.msg(f"Value not applied. {exc}", True)
            return False

    def controls(self):
        busy = self.bridge is not None and not self.connected
        self.port.setEnabled(self.bridge is None)
        self.connect_btn.setEnabled(not busy and not self.pending)
        self.connect_btn.setText("Disconnect" if self.connected else "Connect")
        self.lock_btn.setEnabled(self.connected and not self.pending)
        self.lock_btn.setChecked(self.locked)
        for key, field in self.fields.items():
            field.setEnabled(not busy and not self.pending and (key != "base" or not self.locked))

    def toggle_connect(self):
        if self.bridge is not None:
            self.stop()
            return
        try:
            cfg = self.session.apply(port=self.port.currentText().strip())
        except (ValueError, OSError) as exc:
            self.msg(str(exc), True)
            return
        if self.base.isModified():
            self.base.setText(number(self.cfg.base))
        self.count = 0
        self.count_text.setText("Frames  0")
        self.atoms.setText("—")
        self.bridge = Bridge(cfg, self.args.file, self.args.poll_ms, self.args.max_age_ms)
        self.mode.setText("Connecting…")
        self.msg("Waiting for the UNO to respond…")
        self.controls()
        self.bridge.start()

    def toggle_lock(self):
        for key in PI_FIELDS:
            if self.fields[key].isModified():
                self.commit(key)
        # A keyboard-only focus change cannot silently confirm an unfinished edit.
        if self.base.isModified():
            self.base.setText(number(self.cfg.base))
        self.pending = True
        self.controls()
        self.bridge.commands.put(("lock", not self.locked))

    def stop(self):
        self.connected = False
        self.bridge.halt.set()
        self.controls()
        self.mode.setText("Disconnecting…")

    def show_state(self, state, first=False):
        self.locked = state.locked
        self.pwm.setText(str(state.pwm))
        self.gauge.setValue(state.pwm)
        self.pwm.setToolTip(f"PWM code {state.pwm} / 255")
        view = {
            "BASE": ("Base", "Manual mode. PWM follows Base."),
            "ARMED": ("Lock", "Waiting for the first frame. PWM is set to Base."),
            "PI": ("Lock", "First frame. Integral initialized to Base." if first else "PI control active."),
            "TIMEOUT": ("Lock · Timeout", "No recent measurements. PWM is off."),
        }
        title, note = view[state.mode]
        self.mode.setText(f"{self.real_port}   ·   {title}")
        self.mode.setStyleSheet("color: #b55116" if state.mode == "TIMEOUT" else "color: #087762")
        self.msg(note)
        self.controls()

    def receive(self):
        while self.bridge is not None:
            try:
                kind, data = self.bridge.events.get_nowait()
            except queue.Empty:
                break
            if kind == "closed":
                self.bridge = None
                self.discard_drafts()
                self.connected = self.locked = self.pending = False
                self.mode.setText("Disconnected")
                self.mode.setStyleSheet("")
                self.pwm.setText("—")
                self.pwm.setToolTip("")
                self.gauge.setValue(0)
                self.msg(data or "Port closed. PWM is off.", bool(data))
                self.controls()
                if self.closing:
                    self.close()
                return
            if self.bridge.halt.is_set():
                continue
            if kind == "notice":
                self.msg(data, True)
                continue
            if kind == "connected":
                self.real_port, data = data
                self.connected = True
            elif kind == "lock":
                self.pending = False
                # LOCK 0 must be acknowledged before any deferred CFG is sent.
                if not data.locked and self.session.queued:
                    try:
                        cfg = self.session.unlock_confirmed()
                    except OSError as exc:
                        self.discard_drafts()
                        W.QMessageBox.warning(self, "Settings unchanged", str(exc))
                    else:
                        self.bridge.commands.put(("cfg", cfg))
                        self.show_drafts(restore=True)
            elif kind == "sample":
                n, data = data
                self.atoms.setText(f"{n:,.10g}".replace(",", " "))
                self.count += 1
                self.count_text.setText(f"Frames  {self.count}")
            self.show_state(data, kind == "sample" and data.dt == 0)
            if self.closing and not self.pending:
                self.stop()

    def closeEvent(self, event):
        if self.bridge is None:
            try:
                self.session.finish()
            except OSError as exc:
                self.closing = False
                W.QMessageBox.warning(self, "Could not save Base", str(exc))
                event.ignore()
                return
            event.accept()
        else:
            self.closing = True
            if not self.pending:
                self.stop()
            event.ignore()


def launch(args):
    W.QApplication.setAttribute(C.Qt.AA_EnableHighDpiScaling)
    app = W.QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    app.setFont(G.QFont("Segoe UI", 10))
    app.setStyleSheet(STYLE)
    try:
        window = Window(args)
    except Exception as exc:
        W.QMessageBox.critical(None, "AtomPI", f"Could not load settings from {args.config}\n{exc}")
        return 1
    window.show()
    return app.exec_()
