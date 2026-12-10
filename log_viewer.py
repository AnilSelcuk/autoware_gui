#!/usr/bin/env python3
"""Per-run log files for every button, plus a live log viewer window.

Each time a button is started its output (stdout + stderr) goes to its own file:
    ~/.autoware_gui_logs/<button name>/<YYYYmmdd_HHMMSS>.log
`latest.log` always points at the newest run, and the last KEEP_RUNS runs are
kept so a failure can still be inspected after the button was restarted.
"""
import os
import re
import subprocess
from collections import deque
from datetime import datetime
from pathlib import Path

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QSyntaxHighlighter, QTextCharFormat
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDialog, QHBoxLayout, QLabel,
    QLineEdit, QPlainTextEdit, QPushButton, QVBoxLayout
)

LOG_DIR = Path.home() / ".autoware_gui_logs"
KEEP_RUNS = 10
MAX_LINES = 20000
INITIAL_READ_BYTES = 1024 * 1024

ERROR_RE = re.compile(r"\b(ERROR|FATAL|CRITICAL)\b|Traceback|\berror:|process has died|exited on its own", re.I)
WARN_RE = re.compile(r"\bWARN(ING)?\b", re.I)


def button_log_dir(name):
    safe = "".join(c if c.isalnum() or c in "-_." else "_" for c in name) or "button"
    return LOG_DIR / safe


def list_runs(name):
    """Log files of a button, newest first."""
    d = button_log_dir(name)
    if not d.is_dir():
        return []
    return sorted((p for p in d.glob("2*.log")), reverse=True)


def new_run_log(name):
    """Create the log file for a new run, point latest.log at it, prune old runs."""
    d = button_log_dir(name)
    d.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    path, n = d / f"{stamp}.log", 1
    while path.exists():                       # two starts within the same second
        n += 1
        path = d / f"{stamp}_{n}.log"
    path.touch()
    link = d / "latest.log"
    try:
        if link.is_symlink() or link.exists():
            link.unlink()
        link.symlink_to(path.name)
    except OSError:
        pass
    for old in list_runs(name)[KEEP_RUNS:]:
        try:
            old.unlink()
        except OSError:
            pass
    return path


class _Highlighter(QSyntaxHighlighter):
    def __init__(self, doc):
        super().__init__(doc)
        self._err = QTextCharFormat(); self._err.setForeground(QColor("#ff6b6b"))
        self._warn = QTextCharFormat(); self._warn.setForeground(QColor("#e0a030"))
        self._hdr = QTextCharFormat(); self._hdr.setForeground(QColor("#6cc"))
        self._hdr.setFontWeight(QFont.Bold)

    def highlightBlock(self, text):
        if text.startswith("====="):
            self.setFormat(0, len(text), self._hdr)
        elif ERROR_RE.search(text):
            self.setFormat(0, len(text), self._err)
        elif WARN_RE.search(text):
            self.setFormat(0, len(text), self._warn)


class LogViewerDialog(QDialog):
    """Live (tail -f style) viewer for a button's log files."""

    def __init__(self, parent, name, runner=None):
        super().__init__(parent)
        self.setAttribute(Qt.WA_DeleteOnClose, True)
        self.setWindowTitle(f"Logs — {name}")
        avail = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1000, int(avail.width() * 0.9)), min(700, int(avail.height() * 0.85)))
        self._name = name
        self._runner = runner
        self._path = None
        self._offset = 0
        self._partial = ""
        self._lines = deque(maxlen=MAX_LINES)
        self._runs_sig = None

        lay = QVBoxLayout(self)
        top = QHBoxLayout()
        top.addWidget(QLabel("Run:"))
        self.run_combo = QComboBox()
        self.run_combo.setMinimumWidth(240)
        self.run_combo.activated.connect(self._on_run_selected)
        top.addWidget(self.run_combo)
        top.addSpacing(12)
        top.addWidget(QLabel("Filter:"))
        self.filter_edit = QLineEdit()
        self.filter_edit.setPlaceholderText("show only lines containing…")
        self.filter_edit.textChanged.connect(self._rebuild)
        top.addWidget(self.filter_edit, 1)
        self.err_check = QCheckBox("Warnings / errors only")
        self.err_check.toggled.connect(self._rebuild)
        top.addWidget(self.err_check)
        self.follow_check = QCheckBox("Follow")
        self.follow_check.setChecked(True)
        top.addWidget(self.follow_check)
        lay.addLayout(top)

        self.text = QPlainTextEdit()
        self.text.setReadOnly(True)
        self.text.setLineWrapMode(QPlainTextEdit.NoWrap)
        self.text.setMaximumBlockCount(MAX_LINES)
        self.text.setFont(QFont("Monospace", 9))
        self.text.setStyleSheet("QPlainTextEdit{background:#111;color:#cfcfcf;border:1px solid #333;}")
        self._hl = _Highlighter(self.text.document())
        lay.addWidget(self.text, 1)

        bottom = QHBoxLayout()
        self.path_label = QLabel("")
        self.path_label.setStyleSheet("color:#888;font-size:10px;")
        self.path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        bottom.addWidget(self.path_label, 1)
        copy_btn = QPushButton("Copy path"); copy_btn.clicked.connect(self._copy_path)
        folder_btn = QPushButton("Open folder"); folder_btn.clicked.connect(self._open_folder)
        close_btn = QPushButton("Close"); close_btn.clicked.connect(self.close)
        for b in (copy_btn, folder_btn, close_btn):
            bottom.addWidget(b)
        lay.addLayout(bottom)

        self._refresh_runs(select_newest=True)
        self._timer = QTimer(self)
        self._timer.setInterval(400)
        self._timer.timeout.connect(self._tick)
        self._timer.start()

    # ---- runs list ----
    def _run_label(self, p):
        live = (self._runner is not None and self._runner.log_path is not None
                and Path(self._runner.log_path) == p and self._runner.is_active())
        try:
            n = p.stat().st_size
        except OSError:
            n = 0
        size = f"{n} B" if n < 1024 else (f"{n / 1024:,.0f} KB" if n < 1024 * 1024 else f"{n / 1048576:,.1f} MB")
        stamp = datetime.strptime(p.stem[:15], "%Y%m%d_%H%M%S").strftime("%Y-%m-%d %H:%M:%S")
        return f"{stamp}   ({size}){'   ● running' if live else ''}"

    def _refresh_runs(self, select_newest=False):
        runs = list_runs(self._name)
        sig = tuple(runs)
        if sig == self._runs_sig and not select_newest:
            return
        previously_on_newest = (not self._runs_sig) or (self._path is not None and runs and self._path == runs[0]) \
            or (self._runs_sig and self._path == self._runs_sig[0])
        self._runs_sig = sig
        self.run_combo.blockSignals(True)
        self.run_combo.clear()
        for p in runs:
            self.run_combo.addItem(self._run_label(p), p)
        self.run_combo.blockSignals(False)
        if not runs:
            self._path = None
            self.text.setPlainText("No log yet — start this button and its output will appear here.")
            self.path_label.setText(str(button_log_dir(self._name)))
            return
        if select_newest or previously_on_newest or self._path not in runs:
            self.run_combo.setCurrentIndex(0)
            self._load(runs[0])
        else:
            self.run_combo.setCurrentIndex(runs.index(self._path))

    def _on_run_selected(self, idx):
        p = self.run_combo.itemData(idx)
        if p is not None:
            self._load(p)

    # ---- loading / following ----
    def _load(self, path):
        self._path = path
        self._lines.clear()
        self._partial = ""
        self.path_label.setText(str(path))
        try:
            size = path.stat().st_size
            with open(path, "rb") as f:
                f.seek(max(0, size - INITIAL_READ_BYTES))
                data = f.read()
            self._offset = size
        except OSError:
            data, self._offset = b"", 0
        text = data.decode(errors="replace")
        if size > INITIAL_READ_BYTES and "\n" in text:      # drop the cut first line
            text = text.split("\n", 1)[1]
        self._ingest(text, rebuild=True)

    def _tick(self):
        if self._path is None:
            self._refresh_runs()
            return
        try:
            size = self._path.stat().st_size
            if size < self._offset:                         # file was truncated (size cap) -> start over
                self._offset = 0
                self._lines.clear()
                self.text.clear()
            if size > self._offset:
                with open(self._path, "rb") as f:
                    f.seek(self._offset)
                    data = f.read(8 * 1024 * 1024)
                self._offset += len(data)
                self._ingest(data.decode(errors="replace"), rebuild=False)
        except OSError:
            pass
        self._refresh_runs()
        for i in range(self.run_combo.count()):                 # keep size / "running" labels current
            p = self.run_combo.itemData(i)
            if p is not None:
                self.run_combo.setItemText(i, self._run_label(p))

    def _ingest(self, text, rebuild):
        text = self._partial + text
        parts = text.split("\n")
        self._partial = parts.pop()                         # last piece may be an unfinished line
        new = [l.rstrip("\r") for l in parts]
        self._lines.extend(new)
        if rebuild:
            self._rebuild()
        else:
            self._append([l for l in new if self._match(l)])

    # ---- filtering / rendering ----
    def _match(self, line):
        flt = self.filter_edit.text().strip().lower()
        if flt and flt not in line.lower():
            return False
        if self.err_check.isChecked() and not (ERROR_RE.search(line) or WARN_RE.search(line)):
            return False
        return True

    def _append(self, lines):
        if not lines:
            return
        bar = self.text.verticalScrollBar()
        self.text.appendPlainText("\n".join(lines))
        if self.follow_check.isChecked():
            bar.setValue(bar.maximum())

    def _rebuild(self, *_):
        self.text.clear()
        self._append([l for l in self._lines if self._match(l)])

    # ---- buttons ----
    def _copy_path(self):
        if self._path is not None:
            QApplication.clipboard().setText(str(self._path))

    def _open_folder(self):
        try:
            subprocess.Popen(["xdg-open", str(button_log_dir(self._name))],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError:
            pass
