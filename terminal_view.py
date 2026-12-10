#!/usr/bin/env python3
"""Embedded terminal for a button's process.

The process runs on a hidden pseudo-terminal (see ProcessRunner in
autoware_gui.py). This module provides the window that shows that terminal:
a small ANSI/VT100 emulator (colours, \\r overwrite, erase-line, ...) plus
keyboard forwarding, so Ctrl+C and typed input reach the process like in a
normal terminal. It is not a full emulator: line-oriented output such as
`ros2 launch` / `ros2 bag record` is shown correctly, full-screen programs
(htop, vim) are not.
"""
import codecs
import re

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QFontMetrics, QTextCharFormat, QTextCursor
from PyQt5.QtWidgets import (
    QApplication, QDialog, QHBoxLayout, QLabel, QPushButton, QTextEdit, QVBoxLayout
)

MAX_LINES = 10000
DEFAULT_FG = "#cfcfcf"
DEFAULT_BG = "#111111"

_PALETTE16 = [
    "#2e3436", "#cc0000", "#4e9a06", "#c4a000", "#3465a4", "#75507b", "#06989a", "#d3d7cf",
    "#555753", "#ef2929", "#8ae234", "#fce94f", "#729fcf", "#ad7fa8", "#34e2e2", "#eeeeee",
]

# one token per match: CSI sequence | OSC | charset select | 2-char escape | control char | text run
_TOKEN_RE = re.compile(
    r"\x1b\[(?P<args>[0-9;:?<=>]*)[ -/]*(?P<final>[@-~])"
    r"|\x1b\][^\x07\x1b]*(?:\x07|\x1b\\)"
    r"|\x1b[()][0-9A-Za-z]"
    r"|\x1b[=>78MDEHc]"
    r"|(?P<ctl>[\x00-\x1f\x7f])"
    r"|(?P<text>[^\x00-\x1f\x7f]+)"
)

_ANSI_RE = re.compile(
    r"\x1b\[[0-9;:?<=>]*[ -/]*[@-~]|\x1b\][^\x07\x1b]*(?:\x07|\x1b\\)|\x1b[()][0-9A-Za-z]|\x1b[=>78MDEHc]"
)

_CTL_RE = re.compile(r"[\x00-\x08\x0b-\x1f\x7f]")          # control chars except \n and \t


def _xterm256(n):
    if n < 16:
        return _PALETTE16[n]
    if n < 232:
        n -= 16
        lv = [0, 95, 135, 175, 215, 255]
        return "#%02x%02x%02x" % (lv[n // 36], lv[(n // 6) % 6], lv[n % 6])
    g = 8 + (n - 232) * 10
    return "#%02x%02x%02x" % (g, g, g)


class AnsiStripper:
    """Turns raw terminal bytes into plain text for the log files."""

    def __init__(self):
        self._dec = codecs.getincrementaldecoder("utf-8")(errors="replace")
        self._pending = ""

    def feed(self, data):
        s = self._pending + self._dec.decode(data)
        self._pending = ""
        i = s.rfind("\x1b")
        if i != -1 and i > len(s) - 32 and not _ANSI_RE.match(s, i):
            self._pending, s = s[i:], s[:i]                 # escape sequence cut by the chunk boundary
        elif s.endswith("\r"):
            self._pending, s = "\r", s[:-1]                 # maybe the first half of \r\n
        s = _ANSI_RE.sub("", s).replace("\r\n", "\n").replace("\r", "\n")
        return _CTL_RE.sub("", s)


class AnsiEmulator:
    """Writes terminal output into a QTextDocument, interpreting the escape
    sequences that line-oriented programs use."""

    def __init__(self, doc):
        self.doc = doc
        self.cur = QTextCursor(doc)
        self._dec = codecs.getincrementaldecoder("utf-8")(errors="replace")
        self._pending = ""
        self._fmt = None
        self._reset_attrs()

    # ---- attributes ----
    def _reset_attrs(self):
        self.fg = self.bg = None
        self.bold = self.italic = self.underline = self.reverse = False
        self._fmt = None

    def _format(self):
        if self._fmt is None:
            f = QTextCharFormat()
            fg, bg = self.fg, self.bg
            if self.reverse:
                fg, bg = (bg or DEFAULT_BG), (fg or DEFAULT_FG)
            f.setForeground(QColor(fg or DEFAULT_FG))
            if bg:
                f.setBackground(QColor(bg))
            if self.bold:
                f.setFontWeight(QFont.Bold)
            f.setFontItalic(self.italic)
            f.setFontUnderline(self.underline)
            self._fmt = f
        return self._fmt

    def clear(self):
        self.doc.clear()
        self.cur.setPosition(0)
        self._pending = ""
        self._reset_attrs()

    # ---- input ----
    def feed(self, data):
        s = self._pending + self._dec.decode(data)
        self._pending = ""
        i = s.rfind("\x1b")
        if i != -1 and i > len(s) - 64:
            m = _TOKEN_RE.match(s, i)
            if m is None or m.group("ctl") == "\x1b":       # incomplete escape sequence -> wait for more
                self._pending, s = s[i:], s[:i]
        cur = self.cur
        cur.beginEditBlock()                                # one undo/layout pass per chunk
        try:
            for m in _TOKEN_RE.finditer(s):
                if m.group("text") is not None:
                    self._write(m.group("text"))
                elif m.group("ctl") is not None:
                    self._control(m.group("ctl"))
                elif m.group("final") is not None:
                    self._csi(m.group("args"), m.group("final"))
        finally:
            cur.endEditBlock()

    # ---- primitives ----
    def _write(self, text):
        cur = self.cur
        remaining = cur.block().length() - 1 - cur.positionInBlock()
        if remaining > 0:                                   # overwrite what is under the cursor
            cur.movePosition(QTextCursor.Right, QTextCursor.KeepAnchor, min(remaining, len(text)))
            cur.removeSelectedText()
        cur.insertText(text, self._format())

    def _control(self, ch):
        cur = self.cur
        if ch == "\n":
            nxt = cur.block().next()
            if nxt.isValid():
                cur.setPosition(nxt.position())
            else:
                cur.movePosition(QTextCursor.EndOfBlock)
                cur.insertBlock()
        elif ch == "\r":
            cur.movePosition(QTextCursor.StartOfBlock)
        elif ch == "\b":
            if cur.positionInBlock() > 0:
                cur.movePosition(QTextCursor.Left)
        elif ch == "\t":
            self._write(" " * (8 - cur.positionInBlock() % 8))

    def _move_right(self, n):
        cur = self.cur
        room = cur.block().length() - 1 - cur.positionInBlock()
        k = min(n, room)
        if k:
            cur.movePosition(QTextCursor.Right, QTextCursor.MoveAnchor, k)
        if n > k:
            self._write(" " * (n - k))

    def _move_vertical(self, n):
        cur = self.cur
        col = cur.positionInBlock()
        for _ in range(abs(n)):
            if n < 0:
                prev = cur.block().previous()
                if not prev.isValid():
                    break
                cur.setPosition(prev.position())
            else:
                nxt = cur.block().next()
                if not nxt.isValid():
                    cur.movePosition(QTextCursor.EndOfBlock)
                    cur.insertBlock()
                else:
                    cur.setPosition(nxt.position())
        room = cur.block().length() - 1
        cur.movePosition(QTextCursor.Right, QTextCursor.MoveAnchor, min(col, room))

    def _csi(self, args, final):
        if args and args[0] in "?<=>":                      # private modes (cursor visibility etc.) -> ignore
            return
        p = [int(x) if x.isdigit() else 0 for x in args.replace(":", ";").split(";")] if args else []
        n = p[0] if p and p[0] > 0 else 1
        cur = self.cur
        if final == "m":
            self._sgr(p or [0])
        elif final == "K":
            mode = p[0] if p else 0
            if mode == 0:
                cur.movePosition(QTextCursor.EndOfBlock, QTextCursor.KeepAnchor)
                cur.removeSelectedText()
            elif mode == 1:
                k = cur.positionInBlock()
                cur.movePosition(QTextCursor.Left, QTextCursor.KeepAnchor, k)
                cur.removeSelectedText()
                cur.insertText(" " * k)
            else:
                cur.movePosition(QTextCursor.StartOfBlock)
                cur.movePosition(QTextCursor.EndOfBlock, QTextCursor.KeepAnchor)
                cur.removeSelectedText()
        elif final == "J":
            mode = p[0] if p else 0
            if mode in (2, 3):
                self.clear_screen()
            elif mode == 0:
                cur.movePosition(QTextCursor.End, QTextCursor.KeepAnchor)
                cur.removeSelectedText()
        elif final == "A":
            self._move_vertical(-n)
        elif final == "B":
            self._move_vertical(n)
        elif final == "C":
            self._move_right(n)
        elif final == "D":
            cur.movePosition(QTextCursor.Left, QTextCursor.MoveAnchor, min(n, cur.positionInBlock()))
        elif final == "G":
            cur.movePosition(QTextCursor.StartOfBlock)
            self._move_right(n - 1)
        # everything else (absolute positioning, scrolling regions, ...) is not supported

    def clear_screen(self):
        keep = (self.fg, self.bg, self.bold, self.italic, self.underline, self.reverse)
        self.doc.clear()
        self.cur.setPosition(0)
        (self.fg, self.bg, self.bold, self.italic, self.underline, self.reverse) = keep
        self._fmt = None

    def _sgr(self, codes):
        i = 0
        while i < len(codes):
            c = codes[i]
            if c == 0:
                self.fg = self.bg = None
                self.bold = self.italic = self.underline = self.reverse = False
            elif c == 1:
                self.bold = True
            elif c == 3:
                self.italic = True
            elif c == 4:
                self.underline = True
            elif c == 7:
                self.reverse = True
            elif c == 22:
                self.bold = False
            elif c == 23:
                self.italic = False
            elif c == 24:
                self.underline = False
            elif c == 27:
                self.reverse = False
            elif 30 <= c <= 37:
                self.fg = _PALETTE16[c - 30]
            elif c == 39:
                self.fg = None
            elif 40 <= c <= 47:
                self.bg = _PALETTE16[c - 40]
            elif c == 49:
                self.bg = None
            elif 90 <= c <= 97:
                self.fg = _PALETTE16[c - 90 + 8]
            elif 100 <= c <= 107:
                self.bg = _PALETTE16[c - 100 + 8]
            elif c in (38, 48) and i + 1 < len(codes):
                color = None
                if codes[i + 1] == 5 and i + 2 < len(codes):
                    color, i = _xterm256(codes[i + 2]), i + 2
                elif codes[i + 1] == 2 and i + 4 < len(codes):
                    color, i = "#%02x%02x%02x" % tuple(min(255, v) for v in codes[i + 2:i + 5]), i + 4
                if color:
                    if c == 38:
                        self.fg = color
                    else:
                        self.bg = color
            i += 1
        self._fmt = None


_KEYS = {
    Qt.Key_Return: b"\r", Qt.Key_Enter: b"\r", Qt.Key_Backspace: b"\x7f", Qt.Key_Tab: b"\t",
    Qt.Key_Escape: b"\x1b", Qt.Key_Up: b"\x1b[A", Qt.Key_Down: b"\x1b[B", Qt.Key_Right: b"\x1b[C",
    Qt.Key_Left: b"\x1b[D", Qt.Key_Home: b"\x1b[H", Qt.Key_End: b"\x1b[F", Qt.Key_Delete: b"\x1b[3~",
    Qt.Key_PageUp: b"\x1b[5~", Qt.Key_PageDown: b"\x1b[6~", Qt.Key_Insert: b"\x1b[2~",
}


class TerminalView(QTextEdit):
    """Shows terminal output and forwards key presses (Ctrl+C included)."""
    key_bytes = pyqtSignal(bytes)
    size_changed = pyqtSignal(int, int)          # columns, rows

    def __init__(self):
        super().__init__()
        self.setReadOnly(True)
        self.setAcceptRichText(False)
        self.setLineWrapMode(QTextEdit.NoWrap)
        self.document().setMaximumBlockCount(MAX_LINES)
        self.document().setUndoRedoEnabled(False)             # no undo history for terminal output
        font = QFont("Monospace", 9)
        font.setStyleHint(QFont.TypeWriter)
        self.setFont(font)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setStyleSheet(f"QTextEdit{{background:{DEFAULT_BG};color:{DEFAULT_FG};border:1px solid #333;}}")
        self.emu = AnsiEmulator(self.document())
        self._size = (0, 0)

    def feed(self, data):
        bar = self.verticalScrollBar()
        stick = bar.value() >= bar.maximum() - 4
        self.emu.feed(data)
        if stick:
            bar.setValue(bar.maximum())

    def clear_view(self):
        self.emu.clear()

    def resizeEvent(self, e):
        super().resizeEvent(e)
        fm = QFontMetrics(self.font())
        cols = max(20, self.viewport().width() // max(1, fm.horizontalAdvance("M")))
        rows = max(5, self.viewport().height() // max(1, fm.lineSpacing()))
        if (cols, rows) != self._size:
            self._size = (cols, rows)
            self.size_changed.emit(cols, rows)

    def keyPressEvent(self, e):
        mods, key = e.modifiers(), e.key()
        ctrl, shift = bool(mods & Qt.ControlModifier), bool(mods & Qt.ShiftModifier)
        if ctrl and shift and key == Qt.Key_C:               # copy (plain Ctrl+C goes to the program)
            self.copy()
            return
        if (ctrl and shift and key == Qt.Key_V) or (shift and key == Qt.Key_Insert):
            text = QApplication.clipboard().text()
            if text:
                self.key_bytes.emit(text.replace("\r\n", "\n").replace("\n", "\r").encode("utf-8", "replace"))
            return
        if ctrl and Qt.Key_A <= key <= Qt.Key_Z:
            self.key_bytes.emit(bytes([key - Qt.Key_A + 1]))
            return
        if ctrl and key == Qt.Key_Backslash:
            self.key_bytes.emit(b"\x1c")
            return
        if key in _KEYS:
            self.key_bytes.emit(_KEYS[key])
            return
        text = e.text()
        if text and not ctrl:
            self.key_bytes.emit(text.encode("utf-8", "replace"))
        # anything else is ignored; the view is read-only

    def focusNextPrevChild(self, nxt):                       # let Tab reach the program
        return False


class TerminalDialog(QDialog):
    """Window onto a button's hidden terminal."""

    def __init__(self, parent, name, runner):
        super().__init__(parent)
        self.setAttribute(Qt.WA_DeleteOnClose, True)
        self.setWindowTitle(f"Terminal — {name}")
        avail = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1000, int(avail.width() * 0.9)), min(650, int(avail.height() * 0.85)))
        self._runner = runner
        self._run_id = runner.run_id

        lay = QVBoxLayout(self)
        top = QHBoxLayout()
        self.status = QLabel("")
        self.status.setStyleSheet("font-weight:600;")
        top.addWidget(self.status, 1)
        for text, tip, slot in (
            ("Ctrl+C", "Send Ctrl+C (SIGINT) to the program", lambda: runner.send_input(b"\x03")),
            ("Stop", "Polite stop (SIGTERM)", runner.stop),
            ("Force kill", "SIGKILL everything this button started", runner.kill),
            ("Clear", "Clear this window (the log file is untouched)", self._clear),
        ):
            b = QPushButton(text)
            b.setToolTip(tip)
            b.clicked.connect(slot)
            top.addWidget(b)
        lay.addLayout(top)

        self.view = TerminalView()
        lay.addWidget(self.view, 1)
        hint = QLabel("Click inside the terminal and type — Ctrl+C interrupts the program, "
                      "Ctrl+Shift+C / Ctrl+Shift+V copy / paste. Closing this window does not stop the program.")
        hint.setStyleSheet("color:#888;font-size:10px;")
        hint.setWordWrap(True)
        lay.addWidget(hint)

        self.view.key_bytes.connect(runner.send_input)
        self.view.size_changed.connect(runner.resize)
        runner.output.connect(self.view.feed)
        runner.changed.connect(self._on_changed)
        self.view.feed(runner.history_bytes())
        self._on_changed()
        self.view.setFocus()

    def _clear(self):
        self.view.clear_view()

    def _on_changed(self):
        r = self._runner
        if r.run_id != self._run_id:                         # a new run started: show it from the top
            self._run_id = r.run_id
            self.view.clear_view()
            self.view.feed(r.history_bytes())
        if r.state == "running":
            self.status.setText(f"● Running  (PID {r.process.pid if r.process else '?'})")
            self.status.setStyleSheet("font-weight:600;color:#4caf50;")
        elif r.state == "stopping":
            self.status.setText("● Stopping…")
            self.status.setStyleSheet("font-weight:600;color:#e0a030;")
        else:
            self.status.setText("○ Not running — showing the last output")
            self.status.setStyleSheet("font-weight:600;color:#888;")
