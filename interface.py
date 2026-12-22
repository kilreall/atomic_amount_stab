"""Окно AtomPI.

Путь настройки: commit → Session → Bridge.configure → подтверждение в receive.
Путь измерения: Bridge.events → receive → handle_event → show_state.
Все изменения виджетов выполняются в главном потоке Qt.
"""

import queue
import sys
from pathlib import Path

from PyQt5 import QtCore, QtGui, QtWidgets
from serial.tools import list_ports

from atom_pi import PI_FIELDS, Bridge, Session, State, parse_setting

# 1. Оформление и общие элементы

UI_POLL_MS = 30  # это только период чтения очереди окна, а не шаг ПИ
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
QLineEdit#path, QPushButton#browse {
  min-height: 22px; padding: 1px 7px; font-size: 13px;
}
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
    """Вернуть метку с обычным текстом text и стилем style."""
    w = QtWidgets.QLabel(text)
    w.setObjectName(style)
    w.setTextFormat(QtCore.Qt.PlainText)
    return w


def card():
    """Создать рамку и сетку для одного блока настроек."""
    frame = QtWidgets.QFrame()
    frame.setObjectName("card")
    box = QtWidgets.QGridLayout(frame)
    box.setContentsMargins(16, 13, 16, 14)
    box.setHorizontalSpacing(14)
    box.setVerticalSpacing(7)
    return frame, box


def number(v):
    """Записать число v компактно для поля ввода."""
    return f"{v:.12g}"


class Ports(QtWidgets.QComboBox):
    """Список портов, которые сейчас видит операционная система."""

    def showPopup(self):
        """Обновить порты перед раскрытием списка, сохранив текущий выбор."""
        current = self.currentText()
        ports = ["auto"] + sorted(p.device for p in list_ports.comports())
        self.clear()
        self.addItems(ports)
        self.setCurrentText(current)
        super().showPopup()


# 2. Сборка окна


class Window(QtWidgets.QWidget):
    """Главное окно. Session хранит значения, Bridge обслуживает COM-порт."""

    def __init__(self, args):
        """Загрузить настройки из args.config и запустить опрос событий интерфейса."""
        super().__init__()
        self.args = args
        self.session = Session(args.config)
        self.input_path = self.cfg.measurement_path(args.file)
        self.bridge = None
        self.connected = False  # получили подтверждение от UNO
        self.locked = False  # подтверждённое состояние Lock
        self.pending = False  # ждём подтверждения нажатия Lock
        self.closing = False  # закрываем окно после завершения потока
        self.count = 0
        self.fields = {}
        self.build_layout()
        self.ticker = QtCore.QTimer(self)
        self.ticker.timeout.connect(self.receive)
        self.ticker.start(UI_POLL_MS)
        self.controls()
        self.resize(600, self.sizeHint().height())
        self.connect_btn.setFocus()

    def build_layout(self):
        """Собрать блоки сверху вниз в том же порядке, что и на экране."""
        self.setObjectName("main")
        self.setWindowTitle("AtomPI  ·  Atoms number stabilization")
        self.setMinimumWidth(570)
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(19, 16, 19, 14)
        layout.setSpacing(11)
        layout.addLayout(self.build_header())
        layout.addWidget(self.build_connection())
        layout.addWidget(self.build_monitor())
        layout.addWidget(self.build_base())
        layout.addWidget(self.build_pi())
        self.add_footer(layout)

    def build_header(self):
        """Заголовок и текущий режим подключения."""
        header = QtWidgets.QHBoxLayout()
        header.addWidget(label("Atoms number stabilization", "title"))
        self.mode = label("Disconnected", "mode")
        header.addStretch()
        header.addWidget(self.mode)
        return header

    def build_connection(self):
        """Выбор порта и кнопка подключения."""
        link, row = card()
        row.addWidget(label("COM port"), 0, 0)
        self.port = Ports()
        self.port.setEditable(True)
        self.port.setEditText(self.cfg.port)
        self.port.setToolTip("Select the UNO port or use auto detection")
        row.addWidget(self.port, 0, 1)
        row.setColumnStretch(1, 1)
        self.connect_btn = QtWidgets.QPushButton("Connect")
        self.connect_btn.setObjectName("connect")
        self.connect_btn.setMinimumWidth(125)
        self.connect_btn.clicked.connect(self.toggle_connect)
        row.addWidget(self.connect_btn, 0, 2)
        return link

    def build_monitor(self):
        """Последнее N, число принятых кадров и подтверждённый код D9."""
        live, group = card()
        self.atoms = label("—", "number")
        self.pwm = label("—", "number")
        self.count_text = label("Frames  0")
        self.gauge = QtWidgets.QProgressBar()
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
        return live

    def build_base(self):
        """Поле ручного ШИМ, которым задаётся начальное значение интегратора."""
        base_box, base_row = card()
        base_row.addWidget(label("Base  ·  0–255", "heading"), 0, 0)
        base_row.addWidget(label("Manual PWM  ·  Saved on exit"), 1, 0)
        base_row.setColumnStretch(0, 1)
        base_row.setColumnStretch(1, 1)
        self.base = self.field(
            "base",
            "Integer from 0 to 255. Press Enter or move the pointer out of the field to apply.",
        )
        base_row.addWidget(self.base, 0, 1, 2, 1)
        return base_box

    def build_pi(self):
        """Кнопка Lock, четыре параметра и подсказка об отложенных правках."""
        pi_box, pi = card()
        pi.addWidget(label("PI controller", "heading"), 0, 0, 1, 2)
        self.lock_btn = QtWidgets.QPushButton("Lock")
        self.lock_btn.setObjectName("lock")
        self.lock_btn.setCheckable(True)
        self.lock_btn.setMinimumWidth(125)
        self.lock_btn.clicked.connect(self.toggle_lock)
        self.lock_btn.setToolTip("Enable PI control or return to Base")
        pi.addWidget(self.lock_btn, 0, 3)
        items = [
            ("target", "Set Point", "Target atom count"),
            (
                "timeout_ms",
                "Timeout, ms",
                "Maximum gap between measurements while locked (100–60000 ms)",
            ),
            ("kp", "Kp", "PWM counts per atom"),
            ("ki", "Ki", "PWM counts per atom per frame"),
        ]
        self.tips = {key: tip for key, _, tip in items}
        for i, (name, title, tip) in enumerate(items):
            r, c = i // 2 + 1, (i % 2) * 2
            pi.addWidget(label(title), r, c)
            pi.addWidget(self.field(name, tip), r, c + 1)
            pi.setColumnStretch(c + 1, 1)
        self.queue_note = label("")
        self.queue_note.setStyleSheet("color: #915602; font-size: 13px;")
        self.queue_note.setWordWrap(True)
        self.queue_note.hide()
        pi.addWidget(self.queue_note, 3, 0, 1, 4)
        return pi_box

    def add_footer(self, layout):
        """Поместить статус и одну компактную строку пути внизу окна."""
        self.note = label("Connect to the UNO to read measurements.")
        self.note.setWordWrap(True)
        self.note.setMinimumHeight(20)
        layout.addWidget(self.note)

        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        row.addWidget(label("Input file"))
        self.path_edit = QtWidgets.QLineEdit(str(self.input_path))
        self.path_edit.setObjectName("path")
        self.path_edit.setAccessibleName("Input file")
        self.path_edit.setToolTip(str(self.input_path))
        self.path_edit.textChanged.connect(self.path_edit.setToolTip)
        self.path_edit.returnPressed.connect(self.commit_path)
        row.addWidget(self.path_edit, 1)
        self.browse_btn = QtWidgets.QPushButton("Browse…")
        self.browse_btn.setObjectName("browse")
        self.browse_btn.clicked.connect(self.browse_file)
        row.addWidget(self.browse_btn)
        layout.addLayout(row)

    def browse_file(self):
        """Выбрать готовый файл обмена. При отмене оставить текст поля как есть."""
        start = self.input_path if self.input_path.parent.is_dir() else self.args.config.parent
        name, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Select measurement file", str(start), "Text files (*.txt)"
        )
        if name:
            self.path_edit.setText(name)
            self.commit_path()

    def commit_path(self):
        """Проверить путь перед подключением или выходом. Запись в JSON только при выходе."""
        text = self.path_edit.text().strip()
        if text == str(self.input_path):
            return True
        try:
            # Проводник Windows может копировать путь вместе с кавычками.
            if text.startswith('"') and text.endswith('"'):
                text = text[1:-1]
            path = Path(text).expanduser().absolute()
            if path.suffix.lower() != ".txt" or not path.parent.is_dir():
                raise ValueError("Enter a .txt file path in an existing folder.")
            if path.exists() and not path.is_file():
                raise ValueError("Select a file, not a folder.")
            self.session.apply(input_file=str(path))
        except (ValueError, RuntimeError, OSError) as exc:
            self.msg(str(exc), True)
            self.path_edit.setFocus()
            self.path_edit.selectAll()
            return False

        self.input_path = path
        self.path_edit.setText(str(path))
        self.msg("Input file updated. The path will be saved on exit.")
        return True

    # 3. Настройки и подтверждение ввода

    @property
    def cfg(self):
        """Настройки текущего опыта без ожидающих применения правок."""
        return self.session.active

    def show_drafts(self, restore=False):
        """Подсветить отложенные поля. При restore заполнить их активными значениями."""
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
        """Отменить неподтверждённые правки при разрыве связи или ошибке записи."""
        self.session.queued.clear()
        self.show_drafts(restore=True)

    def field(self, key, tip):
        """Связать поле настройки key с правилами ввода и подсказкой tip."""
        entry = QtWidgets.QLineEdit(number(getattr(self.cfg, key)))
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
        """Вывести строку состояния text, выделив ошибку цветом при error=True."""
        self.note.setText(text)
        self.note.setStyleSheet("color: #ac3729" if error else "color: #475f71")

    def eventFilter(self, source, event):
        """Обработать уход мыши из Base, передать остальные события механизму Qt."""
        # Набор цифр и пауза между ними не должны менять яркость.
        if source is getattr(self, "base", None) and source.isEnabled() and source.isModified():
            mouse_left = event.type() == QtCore.QEvent.Leave
            clicked_elsewhere = (
                event.type() == QtCore.QEvent.FocusOut
                and event.reason() == QtCore.Qt.MouseFocusReason
            )
            if mouse_left or clicked_elsewhere:
                self.commit("base")
        return super().eventFilter(source, event)

    def commit(self, key):
        """Проверить ввод для key и применить или отложить его. Вернуть признак успеха."""
        if self.pending or (key == "base" and self.locked):
            return False
        field = self.fields[key]
        try:
            value = parse_setting(key, field.text())
            if self.locked:
                self.session.stage(**{key: value})
                self.show_drafts()
            elif value != getattr(self.cfg, key):
                self.apply_field(key, value)
            field.setModified(False)
            return True
        except (ValueError, OverflowError, OSError) as exc:
            value = self.session.queued.get(key, getattr(self.cfg, key))
            field.setText(number(value))
            self.msg(f"Value not applied. {exc}", True)
            return False

    def apply_field(self, key, value):
        """Обновить параметр при снятом Lock. При подключении передать набор на UNO."""
        settings = self.session.apply(**{key: value})
        if self.connected and not self.bridge.halt.is_set():
            self.bridge.configure(settings)
        elif key == "base":
            self.msg("Base updated. It will be saved on exit.")
        else:
            self.msg("Settings saved.")

    # 4. Подключение и переключение режима

    def controls(self):
        """Обновить доступность кнопок и полей, пока плате отправляются команды."""
        busy = self.bridge is not None and not self.connected
        self.port.setEnabled(self.bridge is None)
        self.browse_btn.setEnabled(self.bridge is None)
        self.path_edit.setReadOnly(self.bridge is not None)
        self.browse_btn.setToolTip(
            "Select the measurement TXT file" if self.bridge is None
            else "Disconnect to change the input file"
        )
        self.connect_btn.setEnabled(not busy and not self.pending)
        self.connect_btn.setText("Disconnect" if self.connected else "Connect")
        self.lock_btn.setEnabled(self.connected and not self.pending)
        self.lock_btn.setChecked(self.locked)
        self.lock_btn.setText("Unlock" if self.locked else "Lock")
        for key, field in self.fields.items():
            field.setEnabled(not busy and not self.pending and (key != "base" or not self.locked))

    def toggle_connect(self):
        """Запустить поток с выбранным портом или запросить остановку текущего."""
        if self.bridge is not None:
            self.stop()
            return
        if not self.commit_path():
            return
        try:
            if not self.input_path.parent.is_dir():
                self.msg("Input folder unavailable. Select a different file.", True)
                return
            if self.input_path.exists() and not self.input_path.is_file():
                self.msg("The selected input path is not a file.", True)
                return
            cfg = self.session.apply(port=self.port.currentText().strip())
        except (ValueError, OSError) as exc:
            self.msg(str(exc), True)
            return
        if self.base.isModified():
            self.base.setText(number(self.cfg.base))
        self.count = 0
        self.count_text.setText("Frames  0")
        self.atoms.setText("—")
        self.bridge = Bridge(cfg, self.input_path, self.args.poll_ms, self.args.max_age_ms)
        self.mode.setText("Connecting…")
        self.msg("Waiting for the UNO to respond…")
        self.controls()
        self.bridge.start()

    def toggle_lock(self):
        """Завершить ввод параметров ПИ и запросить смену режима на плате."""
        for key in PI_FIELDS:
            if self.fields[key].isModified():
                self.commit(key)
        # Переключение с клавиатуры не подтверждает незавершённый ввод Base.
        if self.base.isModified():
            self.base.setText(number(self.cfg.base))
        self.pending = True
        self.controls()
        self.bridge.set_lock(not self.locked)

    def stop(self):
        """Попросить поток отправить STOP и освободить порт."""
        self.connected = False
        self.bridge.halt.set()
        self.controls()
        self.mode.setText("Disconnecting…")

    # 5. Ответы Arduino и завершение работы

    def show_state(self, state: State, first=False):
        """Отобразить состояние UNO. При first показать начало нового цикла ПИ."""
        self.locked = state.locked
        self.pwm.setText(str(state.pwm))
        self.gauge.setValue(state.pwm)
        self.pwm.setToolTip(f"PWM code {state.pwm} / 255")
        view = {
            "BASE": ("Base", "Manual mode. PWM follows Base."),
            "ARMED": ("Lock", "Waiting for the first frame. PWM is set to Base."),
            "PI": (
                "Lock",
                "First frame. Integral initialized to Base." if first else "PI control active.",
            ),
            "TIMEOUT": ("Lock · Timeout", "No recent measurements. PWM is off."),
        }
        title, note = view[state.mode]
        self.mode.setText(f"{self.real_port}   ·   {title}")
        self.mode.setStyleSheet("color: #b55116" if state.mode == "TIMEOUT" else "color: #087762")
        self.msg(note)
        self.controls()

    def receive(self):
        """Вызов по таймеру Qt. Прочитать готовые события без ожидания Serial."""
        while self.bridge is not None:
            try:
                kind, data = self.bridge.events.get_nowait()
            except queue.Empty:
                return

            if kind == "closed":
                self.on_disconnected(data)
                return
            if not self.bridge.halt.is_set():
                self.handle_event(kind, data)

    def handle_event(self, kind, data):
        """Разобрать одно сообщение потока, затем показать подтверждённый режим."""
        if kind == "notice":
            self.msg(data, True)
            return

        if kind == "connected":
            self.real_port, state = data
            self.connected = True
        elif kind == "sample":
            atom_count, state = data
            self.atoms.setText(f"{atom_count:,.10g}".replace(",", " "))
            self.count += 1
            self.count_text.setText(f"Frames  {self.count}")
        else:
            # Ответы на LOCK, CFG и PING содержат только объект State.
            state = data

        if kind == "lock":
            self.on_lock_confirmed(state)

        self.show_state(state, first=(kind == "sample" and state.dt == 0))
        if self.closing and not self.pending:
            self.stop()

    def on_lock_confirmed(self, state: State):
        """Ожидать подтверждение LOCK 0 до записи отложенных правок в JSON."""
        self.pending = False
        if state.locked or not self.session.queued:
            return

        try:
            settings = self.session.unlock_confirmed()
        except OSError as exc:
            self.discard_drafts()
            QtWidgets.QMessageBox.warning(self, "Settings unchanged", str(exc))
            return

        self.bridge.configure(settings)
        self.show_drafts(restore=True)

    def on_disconnected(self, error):
        """Сбросить состояние окна после закрытия порта. При сбое показать причину."""
        self.bridge = None
        self.discard_drafts()
        self.connected = self.locked = self.pending = False
        self.mode.setText("Disconnected")
        self.mode.setStyleSheet("")
        self.pwm.setText("—")
        self.pwm.setToolTip("")
        self.gauge.setValue(0)
        self.msg(error or "Port closed. PWM is off.", bool(error))
        self.controls()
        if self.closing:
            self.close()

    def closeEvent(self, event):
        """При запросе закрытия окна сначала дождаться остановки платы и сохранить Base и путь."""
        # После STOP поток пришлёт closed. Тогда on_disconnected снова вызовет close().
        if self.bridge is not None:
            self.closing = True
            if not self.pending:
                self.stop()
            event.ignore()
            return

        if not self.commit_path():
            # Не записывать ошибочный путь. Повторное закрытие оставит прежний.
            self.path_edit.setText(str(self.input_path))
            self.msg("Invalid path. Previous path restored. Close again or edit the path.", True)
            event.ignore()
            return
        try:
            self.session.finish()
        except OSError as exc:
            self.closing = False
            QtWidgets.QMessageBox.warning(self, "Could not save settings", str(exc))
            event.ignore()
            return
        event.accept()


def launch(args):
    """Запустить цикл Qt с параметрами командной строки args и вернуть код выхода."""
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling)
    app = QtWidgets.QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    app.setFont(QtGui.QFont("Segoe UI", 10))
    app.setStyleSheet(STYLE)
    try:
        window = Window(args)
    except Exception as exc:
        QtWidgets.QMessageBox.critical(
            None, "AtomPI", f"Could not load settings from {args.config}\n{exc}"
        )
        return 1
    window.show()
    return app.exec_()
