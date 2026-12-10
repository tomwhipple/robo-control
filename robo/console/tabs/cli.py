"""Command line tab: the robot's own text command line (docs/interfaces.md §12), for a robot whose adapter offers
the `cli` topic (Info.limits `cli`: the biped's bipedd).

The robot's lines (`cli/out`) scroll here live, whoever holds control, in a bounded buffer. A line typed here goes out
as a `CliLine` (robo.cli_relay.CliClient) only while this console holds control as a person with no stop latched,
and while the adapter has a way to the robot; otherwise the input is off and says why. The adapter checks the same
rules (core/'s ControlLease::accept_cli) and answers a refused line with `CLI_DENIED`, which shows under that line.
Up and Down walk the lines typed in this window."""
from __future__ import annotations

from collections import OrderedDict

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtGui import QColor, QKeyEvent, QTextCharFormat, QTextCursor
from PyQt6.QtWidgets import (QHBoxLayout, QLabel, QLineEdit, QPlainTextEdit, QPushButton, QSizePolicy, QVBoxLayout,
                             QWidget)

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import cli_relay
from robo.console import theme

MAX_LINES = 2000          # the transcript keeps the newest this many lines
MAX_HISTORY = 200         # lines typed, for Up and Down
MAX_MINE = 200            # this window's lines remembered for their echo and their refusal
PATHS = {"uart": "over the board's header UART", "wifi": "over the board's Wi-Fi CLI"}
NO_TAG = -1


def input_state(info: pb.Info | None, cs: pb.ControlState | None, holding: bool, me: str,
                role: int) -> tuple[bool, str]:
    """Whether this console may type a line now, and if not why, in a sentence. `cs` is None when the robot's
    control state is not known (none yet, or stale)."""
    if cli_relay.cli_path(info) is None:
        return False, "The robot's adapter has not said it has a command line."
    why = cli_relay.no_path(info)
    if why:
        return False, f"The robot's adapter has no way to its command line: {why}."
    if cs is None:
        return False, "No control state from the robot."
    if not cs.holder_id:
        return False, "Nobody holds control. Take control (T) to type here."
    if cs.holder_id != me:
        who = cs.holder_label or cs.holder_id
        if cs.holder_role == pb.ROLE_AGENT:
            return False, (f"An agent ({who}) holds control, and only a person may use the robot's command line. "
                           "Take control (T) to type here.")
        return False, f"{who} holds control. Take control (T) to type here."
    if not holding:
        return False, "Taking control…"
    if role != pb.ROLE_HUMAN:
        return False, "This console holds control as an agent: only a person may use the robot's command line."
    if cs.stopped:
        return False, "A stop is latched. Take control again (T) to clear it, then type."
    return True, ""


class HistoryLine(QLineEdit):
    """A line input with Up / Down through what was typed in it; Down past the newest brings back the draft."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.history: list[str] = []
        self._at = 0            # index into history; len(history) = the draft
        self._draft = ""

    def remember(self, text: str) -> None:
        if not self.history or self.history[-1] != text:
            self.history.append(text)
            del self.history[:-MAX_HISTORY]
        self._at = len(self.history)
        self._draft = ""

    def keyPressEvent(self, ev: QKeyEvent) -> None:
        key = ev.key()
        if key in (Qt.Key.Key_Up, Qt.Key.Key_Down) and self.history:
            if self._at == len(self.history):
                self._draft = self.text()
            step = -1 if key == Qt.Key.Key_Up else 1
            self._at = max(0, min(len(self.history), self._at + step))
            self.setText(self.history[self._at] if self._at < len(self.history) else self._draft)
            return
        super().keyPressEvent(ev)


class CliTab(QWidget):
    _output = pyqtSignal(object)       # cli_relay.Output, from the bus's threads
    _denied = pyqtSignal(str)

    def __init__(self, bus: busmod.Bus, robot_id: str, controller_id: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._bus, self._robot_id, self.controller_id = bus, robot_id, controller_id
        self.client: cli_relay.CliClient | None = None
        self._closed = False
        self._empty = True
        self._next_tag = 1
        self._mine: OrderedDict[int, list] = OrderedDict()     # line_seq -> [block tag, echoed]
        self._path: str | None = None
        self._max_line: int | None = None
        self._input: tuple[bool, str] | None = None

        lay = QVBoxLayout(self)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(8)
        top = QHBoxLayout()
        self.header = QLabel("The robot's command line")
        self.header.setStyleSheet(f"color:{theme.MUTED};")
        top.addWidget(self.header, 1)
        clear = QPushButton("Clear")
        clear.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        clear.clicked.connect(self.clear)
        top.addWidget(clear)
        lay.addLayout(top)

        self.view = QPlainTextEdit()
        self.view.setReadOnly(True)
        self.view.setMaximumBlockCount(MAX_LINES)
        self.view.setFont(theme.mono_font(12))
        self.view.setLineWrapMode(QPlainTextEdit.LineWrapMode.WidgetWidth)
        self.view.setFocusPolicy(Qt.FocusPolicy.ClickFocus)
        self.view.setStyleSheet(f"QPlainTextEdit {{ background:{theme.PANEL}; border:1px solid {theme.BORDER}; "
                                f"border-radius:6px; padding:4px; }}")
        lay.addWidget(self.view, 1)

        row = QHBoxLayout()
        prompt = QLabel(">")
        prompt.setFont(theme.mono_font(12))
        prompt.setStyleSheet(f"color:{theme.INFO}; font-weight:700;")
        row.addWidget(prompt)
        self.line = HistoryLine()
        self.line.setFont(theme.mono_font(12))
        self.line.returnPressed.connect(self.send)
        row.addWidget(self.line, 1)
        self.send_button = QPushButton("Send")
        self.send_button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.send_button.clicked.connect(self.send)
        row.addWidget(self.send_button)
        lay.addLayout(row)
        self.reason = QLabel()
        self.reason.setWordWrap(True)
        self.reason.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Minimum)
        lay.addWidget(self.reason)

        self._output.connect(self._show_output)
        self._denied.connect(self._show_denied)
        self.set_input(False, "The robot's adapter has not said it has a command line.")

    # -- wiring ------------------------------------------------------------------------------------
    def start(self) -> None:
        """Subscribe to the robot's command line (once): the window calls it when the robot's Info offers one."""
        if self.client is None and not self._closed:
            self.client = cli_relay.CliClient(self._bus, self._robot_id, self.controller_id, keep=False,
                                              on_output=self._forward(self._output),
                                              on_denied=self._forward(self._denied))

    def _forward(self, signal):
        def cb(msg) -> None:
            if self._closed:
                return
            try:
                signal.emit(msg)
            except RuntimeError:      # the window is gone
                self._closed = True
        return cb

    def close_client(self) -> None:
        self._closed = True

    def set_info(self, info: pb.Info) -> None:
        if self.client is not None:
            self.client.info = info       # its line limit from the first Info on, not the next one
        path, max_line = cli_relay.cli_path(info), cli_relay.max_line(info)
        if (path, max_line) == (self._path, self._max_line):
            return
        self._path, self._max_line = path, max_line
        parts = ["The robot's command line"]
        if path is not None:
            parts.append(PATHS.get(path, "no way to it now" if path.startswith("none") else path))
        if max_line is not None:
            parts.append(f"lines up to {max_line} characters")
        self.header.setText(" · ".join(parts))

    def set_input(self, enabled: bool, why: str) -> None:
        """The input on, or off saying why (the window says, at its 10 Hz refresh; only a change restyles)."""
        if (enabled, why) == self._input:
            return
        self._input = (enabled, why)
        self.line.setEnabled(enabled)
        self.send_button.setEnabled(enabled)
        self.line.setPlaceholderText("Type a line for the robot (Enter sends)" if enabled else "Input is off")
        if enabled:
            self.reason.setText("Enter sends the line · Up and Down recall lines typed here · Esc stops the robot")
            self.reason.setStyleSheet(f"color:{theme.DIM}; font-size:11px;")
        else:
            self.reason.setText(why)
            self.reason.setStyleSheet(f"color:{theme.WARN};")
        self.line.setToolTip("" if enabled else why)
        self.send_button.setToolTip("" if enabled else why)

    # -- sending -----------------------------------------------------------------------------------
    def send(self) -> None:
        text = self.line.text()
        if not self.line.isEnabled() or self.client is None or not text.strip():
            return
        self.line.remember(text)
        self.line.clear()
        tag = self._tag()
        self._append(f"> {text}", theme.INFO, tag)
        try:
            seq = self.client.send(text)
        except ValueError as err:
            self._insert_under(tag, f"  ! not sent: {err}", theme.WARN)
            return
        self._mine[seq] = [tag, False]
        while len(self._mine) > MAX_MINE:
            self._mine.popitem(last=False)

    def _tag(self) -> int:
        tag = self._next_tag
        self._next_tag = tag + 1 if tag < 2 ** 30 else 1
        return tag

    # -- what comes back ---------------------------------------------------------------------------
    def _show_output(self, o: cli_relay.Output) -> None:
        if o.input:
            mine = self._mine.get(o.line_seq) if o.controller_id == self.controller_id else None
            if mine is not None and not mine[1]:
                mine[1] = True            # already shown when it was typed
                return
            self._append(f"> {o.text}", theme.COMMANDED)
        else:
            self._append(o.text, theme.TEXT)

    def _show_denied(self, text: str) -> None:
        d = cli_relay.parse_denial(text)
        if d is None or d[0] != self.controller_id:
            return                        # another sender's: the Events tab has it
        mine = self._mine.get(d[1])
        if mine is None:
            self._append(f"  ! refused (line {d[1]}): {d[2]}", theme.WARN)
        else:
            self._insert_under(mine[0], f"  ! refused: {d[2]}", theme.WARN)

    # -- the transcript ----------------------------------------------------------------------------
    def lines(self) -> list[str]:
        """The transcript's lines, oldest first (for tests)."""
        return [] if self._empty else self.view.toPlainText().split("\n")

    def clear(self) -> None:
        self.view.clear()
        self._empty = True

    def _fmt(self, colour: str) -> QTextCharFormat:
        f = QTextCharFormat()
        f.setForeground(QColor(colour))
        return f

    def _append(self, text: str, colour: str, tag: int = NO_TAG) -> None:
        sb = self.view.verticalScrollBar()
        follow = sb.value() >= sb.maximum() - 4
        cur = QTextCursor(self.view.document())
        cur.movePosition(QTextCursor.MoveOperation.End)
        if not self._empty:
            cur.insertBlock()
        cur.insertText(text, self._fmt(colour))
        cur.block().setUserState(tag)
        self._empty = False
        if follow:
            sb.setValue(sb.maximum())

    def _insert_under(self, tag: int, text: str, colour: str) -> None:
        """A note right under the line tagged `tag`, or at the end when that line has gone from the buffer."""
        b = self.view.document().lastBlock()
        while b.isValid() and b.userState() != tag:
            b = b.previous()
        if not b.isValid():
            self._append(text, colour)
            return
        cur = QTextCursor(b)
        cur.movePosition(QTextCursor.MoveOperation.EndOfBlock)
        cur.insertBlock()
        cur.insertText(text, self._fmt(colour))
        cur.block().setUserState(NO_TAG)
