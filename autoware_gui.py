#!/usr/bin/env python3
import sys
import json
import subprocess
import collections
import fcntl
import os
import pty
import re
import shlex
import struct
import termios
import signal
import time
import uuid
from datetime import datetime
from pathlib import Path

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QDialog, QLabel, QLineEdit, QTextEdit, QScrollArea,
    QFrame, QMessageBox, QSizePolicy, QComboBox, QStackedWidget,
    QListWidget, QListWidgetItem, QAbstractItemView, QProgressDialog,
    QFileDialog, QGridLayout
)
from PyQt5.QtCore import Qt, QPoint, QThread, QObject, QSocketNotifier, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QCursor

from map_picker_dialog import MapPickerDialog
from rough_goal_publisher import RoughGoalPublisher
from log_viewer import LogViewerDialog, new_run_log
from terminal_view import AnsiStripper, TerminalDialog

CONFIG_FILE = Path.home() / ".autoware_gui_buttons.json"
SETTINGS_FILE = Path.home() / ".autoware_gui_settings.json"

# Whole-interface zoom (useful on a TV / 4K screen). Qt reads the scale at
# start-up, so changing it in the GUI takes effect after a restart.
SCALE_CHOICES = [1.0, 1.25, 1.5, 1.75, 2.0, 2.5, 3.0]
UI_SCALE = 1.0
RESTART_ARGS = []


def load_settings():
    try:
        with open(SETTINGS_FILE, "r") as f:
            data = json.load(f)
            return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def save_settings(settings):
    with open(SETTINGS_FILE, "w") as f:
        json.dump(settings, f, indent=2)


def resolve_ui_scale(argv):
    """Scale priority: --scale X (this run only) > saved setting (Display scale
    selector) > AUTOWARE_GUI_SCALE env > QT_SCALE_FACTOR env > 1.0.
    Returns (scale, argv_without_--scale)."""
    args, cli = [argv[0]], None
    it = iter(argv[1:])
    for a in it:
        if a == "--scale":
            cli = next(it, None)
        elif a.startswith("--scale="):
            cli = a.split("=", 1)[1]
        else:
            args.append(a)
    for cand in (cli, load_settings().get("ui_scale"),
                 os.environ.get("AUTOWARE_GUI_SCALE"), os.environ.get("QT_SCALE_FACTOR")):
        try:
            v = float(cand)
        except (TypeError, ValueError):
            continue
        if 0.5 <= v <= 4.0:
            return v, args
    return 1.0, args

CMD_TEMPLATES = {
    "planning_sim": (
        "ros2 launch autoware_launch planning_simulator.launch.xml"
        " map_path:={MAP_PATH}"
        " vehicle_model:=pacifica_vehicle sensor_model:=pacifica_sensor_kit"
    ),
    "autoware": (
        "ros2 launch autoware_launch autoware.launch.xml"
        " map_path:={MAP_PATH}"
        " vehicle_model:=pacifica_vehicle sensor_model:=pacifica_sensor_kit"
    ),
}

_PILL = "border:none;border-radius:16px;padding:0 18px;font-weight:600;"
STYLE_IDLE_REGULAR   = f"QPushButton{{background:#3a7bd5;color:white;{_PILL}}}QPushButton:hover{{background:#4a8be5;}}"
STYLE_IDLE_PLANNING  = f"QPushButton{{background:#7a5fa0;color:white;{_PILL}}}QPushButton:hover{{background:#9a7fc0;}}"
STYLE_IDLE_AUTOWARE  = f"QPushButton{{background:#1a7a6a;color:white;{_PILL}}}QPushButton:hover{{background:#2a9a8a;}}"
STYLE_RUNNING        = f"QPushButton{{background:#b84040;color:white;{_PILL}}}QPushButton:hover{{background:#d05050;}}"
STYLE_KILL           = f"QPushButton{{background:#3a1f1f;color:#ff8f8f;border:1px solid #b84040;border-radius:16px;padding:0 14px;font-weight:700;}}QPushButton:hover{{background:#c0392b;color:white;}}QPushButton:pressed{{background:#8e2a20;}}"
STYLE_STOPPING       = f"QPushButton{{background:#b9741a;color:white;{_PILL}}}QPushButton:hover{{background:#d08a2a;}}"
STYLE_START_GREEN    = f"QPushButton{{background:#2a7a2a;color:white;{_PILL}}}QPushButton:hover{{background:#3a9a3a;}}QPushButton:disabled{{background:#333;color:#666;}}"
STYLE_STOP_RED       = f"QPushButton{{background:#993333;color:white;{_PILL}}}QPushButton:hover{{background:#bb4444;}}QPushButton:disabled{{background:#333;color:#666;}}"
STYLE_ROUGH_GOAL_BTN = f"QPushButton{{background:#c23fae;color:white;{_PILL}}}QPushButton:hover{{background:#d24fbe;}}"

IDLE_STYLES   = {"regular": STYLE_IDLE_REGULAR, "planning_sim": STYLE_IDLE_PLANNING, "autoware": STYLE_IDLE_AUTOWARE}
ACCENT_COLORS = {"regular": "#3a7bd5", "planning_sim": "#9a6fd0", "autoware": "#1fae98", "record_bag": "#e0902a", "rough_goal": "#c23fae"}
BORDER_COLORS = ACCENT_COLORS
TYPE_ICONS    = {"regular": "⚙", "planning_sim": "🗺", "autoware": "🛣", "record_bag": "⏺", "rough_goal": "⚑"}
TYPE_LABELS   = {"regular": "REGULAR LAUNCH", "planning_sim": "PLANNING SIMULATOR", "autoware": "AUTOWARE",
                 "record_bag": "BAG RECORDER", "rough_goal": "ROUGH GOAL MAP"}


def load_buttons():
    if CONFIG_FILE.exists():
        with open(CONFIG_FILE, "r") as f:
            data = json.load(f)
        for b in data:                      # stable id: lets a running process outlive list rebuilds
            b.setdefault("id", uuid.uuid4().hex)
        return data
    return []


def save_buttons(buttons):
    with open(CONFIG_FILE, "w") as f:
        json.dump(buttons, f, indent=2, ensure_ascii=False)


def build_command(btn_type, map_folder):
    """map_folder is either a bare name (inside ~/autoware_map/) or an
    absolute / ~-prefixed path picked with the folder browser."""
    map_folder = map_folder.strip()
    if map_folder.startswith("/") or map_folder.startswith("~"):
        map_path = shlex.quote(str(Path(map_folder).expanduser()) + "/")
    else:
        map_path = f"$HOME/autoware_map/{map_folder}/"
    return CMD_TEMPLATES[btn_type].replace("{MAP_PATH}", map_path)


def build_bag_command(bag_path, bag_name, topics):
    out = f"{bag_path}/{bag_name}"
    if topics:
        topic_str = " ".join(topics)
        return f"ros2 bag record -o {out} {topic_str}"
    else:
        return f"ros2 bag record -a -o {out}"


# Button types that get a KILL button next to Run.
KILL_TYPES = ("autoware",)


def _proc_table():
    """{pid: (ppid, pgrp, session_id, state)} for every process, read from /proc."""
    table = {}
    for name in os.listdir("/proc"):
        if not name.isdigit():
            continue
        try:
            with open(f"/proc/{name}/stat") as f:
                stat = f.read()
            # the command name may contain spaces/parentheses -> split after the last ')'
            rest = stat[stat.rindex(")") + 2:].split()
            table[int(name)] = (int(rest[1]), int(rest[2]), int(rest[3]), rest[0])
        except (OSError, ValueError, IndexError):
            continue
    return table


def session_members(sid):
    """{pid: pgrp} of the live (non-zombie) processes in session `sid`."""
    return {pid: pgrp for pid, (_, pgrp, ssid, st) in _proc_table().items()
            if ssid == sid and st != "Z"}


def kill_session(sid):
    """SIGKILL everything a launched button started: every process in session
    `sid` (the button's shell is a session leader) plus all of their descendants,
    including children that detached into their own session / process group.
    Returns the number of processes killed. Never touches this GUI itself."""
    me = os.getpid()
    killed = set()
    for _ in range(5):
        table = _proc_table()
        targets = {pid for pid, (_, _, ssid, st) in table.items() if ssid == sid and st != "Z"}
        grew = True
        while grew:                     # add descendants of everything found so far
            grew = False
            for pid, (ppid, _, _, st) in table.items():
                if ppid in targets and pid not in targets and st != "Z":
                    targets.add(pid)
                    grew = True
        targets -= {me, 1}
        if not targets:
            break
        try:
            os.killpg(sid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
        for pid in targets:
            try:
                os.kill(pid, signal.SIGKILL)
                killed.add(pid)
            except (ProcessLookupError, PermissionError):
                pass
        time.sleep(0.15)
    return len(killed)


# ---------------------------------------------------------------------------
# Guards against starting the same thing twice
# ---------------------------------------------------------------------------

INSTANCE_LOCK_FILE = Path.home() / ".autoware_gui.lock"


def acquire_instance_lock():
    """Only one GUI at a time: two GUIs can each start the same button and
    produce duplicate nodes. Returns (lock_fd, None) for the first GUI, or
    (None, pid_of_the_other_gui). The lock is released automatically when the
    process dies, so it can never go stale."""
    fd = os.open(INSTANCE_LOCK_FILE, os.O_RDWR | os.O_CREAT, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        try:
            other = int(os.read(fd, 32).decode().strip() or 0)
        except (OSError, ValueError):
            other = 0
        os.close(fd)
        return None, other
    os.ftruncate(fd, 0)
    os.write(fd, str(os.getpid()).encode())
    return fd, None


_ROS2_CMD_RE = re.compile(r"ros2\s+(launch|run|bag)\s+(\S+)(?:\s+(\S+))?")


def command_signature(cmd):
    """Substrings that identify the ROS 2 command inside a button's shell
    command in a process list, or [] if it has none (nothing to compare)."""
    m = None
    for m in _ROS2_CMD_RE.finditer(cmd):       # the last ros2 command is the one that matters
        pass
    if m is None:
        return []
    kind, a, b = m.groups()
    if kind == "launch" and b:
        return [f"ros2 launch {a} {b}"]
    if kind == "run" and b:
        return [f"ros2 run {a} {b}", f"/lib/{a}/{b}"]
    if kind == "bag":
        return [f"ros2 bag {a}"]
    return []


def _proc_age(pid):
    """Human-readable time since the process started."""
    try:
        with open(f"/proc/{pid}/stat") as f:
            st = f.read()
        ticks = int(st[st.rindex(")") + 2:].split()[19])
        with open("/proc/stat") as f:
            btime = next(int(l.split()[1]) for l in f if l.startswith("btime"))
        secs = max(0, int(time.time() - (btime + ticks / os.sysconf("SC_CLK_TCK"))))
    except (OSError, ValueError, StopIteration, IndexError):
        return "?"
    h, rem = divmod(secs, 3600)
    return f"{h}h {rem // 60:02d}m" if h else f"{rem // 60}m {rem % 60:02d}s"


def find_running_duplicates(cmd):
    """Processes that look like `cmd` is already running (started by another
    button, a terminal, a leftover from an old session...). Returns a list of
    (pid, age, command line) for the top-level matches."""
    needles = command_signature(cmd)
    if not needles:
        return []
    me, table, hits = os.getpid(), _proc_table(), {}
    for pid, (ppid, _, _, st) in table.items():
        if pid == me or st == "Z":
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                line = f.read().replace(b"\0", b" ").decode(errors="replace").strip()
        except OSError:
            continue
        if any(n in line for n in needles):
            hits[pid] = (ppid, line)
    roots = [pid for pid, (ppid, _) in hits.items() if ppid not in hits]     # drop children of a match
    return [(pid, _proc_age(pid), hits[pid][1]) for pid in sorted(roots)]


class NodeListWorker(QThread):
    """Runs `ros2 node list` off the GUI thread and reports node names that
    appear more than once (the same node running twice)."""
    result = pyqtSignal(list)

    def run(self):
        try:
            out = subprocess.run(["bash", "-c", "ros2 node list"], capture_output=True,
                                 text=True, timeout=20).stdout
        except Exception:
            self.result.emit([])
            return
        names = [l.strip() for l in out.splitlines() if l.strip().startswith("/")]
        counts = collections.Counter(names)
        self.result.emit(sorted((n, c) for n, c in counts.items() if c > 1))


# Seconds after a start at which the node graph is checked for duplicate names
DUP_CHECK_DELAYS_MS = (12000, 40000)


def resolve_map_path(map_folder):
    """rough_goal maps may be given as a bare folder name (resolved under
    ~/autoware_map/) or as an absolute / ~-prefixed path."""
    map_folder = map_folder.strip()
    if map_folder.startswith("/") or map_folder.startswith("~"):
        return Path(map_folder).expanduser()
    return Path.home() / "autoware_map" / map_folder


# ---------------------------------------------------------------------------
# Background worker: fetch topic list
# ---------------------------------------------------------------------------

class TopicFetcher(QThread):
    done = pyqtSignal(list)
    error = pyqtSignal(str)

    def run(self):
        try:
            result = subprocess.run(
                ["bash", "-c", "ros2 topic list"],
                capture_output=True, text=True, timeout=10
            )
            topics = [t.strip() for t in result.stdout.splitlines() if t.strip()]
            self.done.emit(topics)
        except Exception as e:
            self.error.emit(str(e))


# ---------------------------------------------------------------------------
# Topic selection dialog
# ---------------------------------------------------------------------------

class TopicSelectionDialog(QDialog):
    def __init__(self, parent=None, selected_topics=None):
        super().__init__(parent)
        self.setWindowTitle("Topic Selection")
        self.setMinimumSize(500, 500)
        layout = QVBoxLayout(self)
        layout.setSpacing(8)
        layout.setContentsMargins(16, 16, 16, 16)

        info = QLabel("Check the topics to record. Leave all unchecked to record everything.")
        info.setWordWrap(True)
        info.setStyleSheet("color:#aaa; font-size:10px;")
        layout.addWidget(info)

        self.filter_input = QLineEdit()
        self.filter_input.setPlaceholderText("Filter topics…")
        self.filter_input.textChanged.connect(self._filter)
        layout.addWidget(self.filter_input)

        self.list_widget = QListWidget()
        self.list_widget.setSelectionMode(QAbstractItemView.NoSelection)
        self.list_widget.setStyleSheet("""
            QListWidget { background:#1a1a1a; color:#eee; border:1px solid #555; border-radius:4px; }
            QListWidget::item { padding: 2px 4px; }
            QListWidget::item:hover { background:#2a2a2a; }
        """)
        layout.addWidget(self.list_widget, stretch=1)

        self.status_label = QLabel("Fetching topics…")
        self.status_label.setStyleSheet("color:#aaa; font-size:10px;")
        layout.addWidget(self.status_label)

        btn_row = QHBoxLayout()
        self.select_all_btn = QPushButton("Check All")
        self.select_all_btn.clicked.connect(self._check_all)
        self.clear_btn = QPushButton("Uncheck All")
        self.clear_btn.clicked.connect(self._uncheck_all)
        ok_btn = QPushButton("Apply")
        ok_btn.clicked.connect(self.accept)
        ca_btn = QPushButton("Cancel")
        ca_btn.clicked.connect(self.reject)
        for b in (self.select_all_btn, self.clear_btn, ok_btn, ca_btn):
            btn_row.addWidget(b)
        layout.addLayout(btn_row)

        self._all_topics = []
        self._selected_topics = selected_topics or []

        self._fetcher = TopicFetcher()
        self._fetcher.done.connect(self._on_topics)
        self._fetcher.error.connect(self._on_error)
        self._fetcher.start()

    def _on_topics(self, topics):
        self._all_topics = topics
        self.list_widget.clear()
        for t in topics:
            item = QListWidgetItem(t)
            item.setFlags(item.flags() | Qt.ItemIsUserCheckable)
            item.setCheckState(Qt.Checked if t in self._selected_topics else Qt.Unchecked)
            self.list_widget.addItem(item)
        count = len(topics)
        self.status_label.setText(f"{count} topic{'s' if count != 1 else ''} found")

    def _on_error(self, msg):
        self.status_label.setText(f"Error: {msg}")

    def _filter(self, text):
        for i in range(self.list_widget.count()):
            item = self.list_widget.item(i)
            item.setHidden(text.lower() not in item.text().lower())

    def _check_all(self):
        for i in range(self.list_widget.count()):
            item = self.list_widget.item(i)
            if not item.isHidden():
                item.setCheckState(Qt.Checked)

    def _uncheck_all(self):
        for i in range(self.list_widget.count()):
            self.list_widget.item(i).setCheckState(Qt.Unchecked)

    def get_selected_topics(self):
        return [self.list_widget.item(i).text()
                for i in range(self.list_widget.count())
                if self.list_widget.item(i).checkState() == Qt.Checked]


# ---------------------------------------------------------------------------
# Dialogs
# ---------------------------------------------------------------------------

MAP_FOLDER_HINT = "Map folder: a name inside ~/autoware_map/, or click Browse… to pick any folder"


def default_browse_dir(current=""):
    """Where the folder picker should start: the current map folder if it
    exists, else the parent of any already-configured absolute map folder,
    else ~/autoware_map, else the home directory."""
    current = (current or "").strip()
    if current:
        p = resolve_map_path(current)
        if p.is_dir():
            return str(p)
    try:
        for b in load_buttons():
            mf = (b.get("map_folder") or "").strip()
            if mf.startswith("/") or mf.startswith("~"):
                parent = Path(mf).expanduser().parent
                if parent.is_dir():
                    return str(parent)
    except Exception:
        pass
    default = Path.home() / "autoware_map"
    return str(default if default.is_dir() else Path.home())


class MapFolderInput(QWidget):
    """Line edit + 'Browse…' button for choosing a map folder."""
    def __init__(self, text="", placeholder="e.g. mlk_sim_UTM", parent=None):
        super().__init__(parent)
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(6)
        self.edit = QLineEdit(text)
        self.edit.setPlaceholderText(placeholder)
        row.addWidget(self.edit, stretch=1)
        self.browse_btn = QPushButton("Browse…")
        self.browse_btn.setStyleSheet("QPushButton{background:#444;color:#ddd;border:none;border-radius:4px;padding:5px 12px;}QPushButton:hover{background:#666;}")
        self.browse_btn.clicked.connect(self._browse)
        row.addWidget(self.browse_btn)

    def _browse(self):
        folder = QFileDialog.getExistingDirectory(
            self, "Select map folder", default_browse_dir(self.edit.text()))
        if folder:
            self.edit.setText(folder)

    def text(self):
        return self.edit.text().strip()

    def setText(self, t):
        self.edit.setText(t)


class ChangeMapDialog(QDialog):
    def __init__(self, parent=None, current_map=""):
        super().__init__(parent)
        self.setWindowTitle("Change Map")
        self.setMinimumWidth(460)
        layout = QVBoxLayout(self)
        layout.setSpacing(10)
        layout.setContentsMargins(20, 20, 20, 20)
        hint = QLabel(MAP_FOLDER_HINT)
        hint.setWordWrap(True)
        layout.addWidget(hint)
        self.map_input = MapFolderInput(current_map)
        layout.addWidget(self.map_input)
        row = QHBoxLayout()
        ok = QPushButton("Apply");  ok.clicked.connect(self.accept)
        ca = QPushButton("Cancel"); ca.clicked.connect(self.reject)
        row.addWidget(ok); row.addWidget(ca)
        layout.addLayout(row)

    def get_map(self):
        return self.map_input.text().strip()


class AddButtonDialog(QDialog):
    def __init__(self, parent=None, entry=None):
        super().__init__(parent)
        self.setWindowTitle("Add / Edit Button")
        self.setMinimumWidth(480)
        layout = QVBoxLayout(self)
        layout.setSpacing(10)
        layout.setContentsMargins(20, 20, 20, 20)

        layout.addWidget(QLabel("Button Type:"))
        self.type_combo = QComboBox()
        self.type_combo.addItem("Regular",      "regular")
        self.type_combo.addItem("Planning Sim", "planning_sim")
        self.type_combo.addItem("Autoware",     "autoware")
        self.type_combo.addItem("Record Bag",   "record_bag")
        self.type_combo.addItem("Rough Goal Map", "rough_goal")
        layout.addWidget(self.type_combo)

        layout.addWidget(QLabel("Button Name:"))
        self.name_input = QLineEdit()
        self.name_input.setPlaceholderText("e.g. My Launch")
        layout.addWidget(self.name_input)

        self.stack = QStackedWidget()

        # Page 0 — regular
        reg_page = QWidget()
        rl = QVBoxLayout(reg_page); rl.setContentsMargins(0,0,0,0)
        rl.addWidget(QLabel("Workspace path  (directory containing install/setup.bash):"))
        self.workspace_input = QLineEdit()
        self.workspace_input.setPlaceholderText("e.g. /home/user/autoware")
        rl.addWidget(self.workspace_input)
        rl.addWidget(QLabel("Terminal Command:"))
        self.cmd_input = QTextEdit()
        self.cmd_input.setPlaceholderText("e.g. ros2 launch my_pkg my_launch.py")
        self.cmd_input.setFixedHeight(70)
        rl.addWidget(self.cmd_input)
        self.stack.addWidget(reg_page)      # index 0

        # Page 1 — planning_sim / autoware
        map_page = QWidget()
        ml = QVBoxLayout(map_page); ml.setContentsMargins(0,0,0,0)
        hint = QLabel(MAP_FOLDER_HINT)
        hint.setWordWrap(True)
        ml.addWidget(hint)
        self.map_input = MapFolderInput()
        ml.addWidget(self.map_input)
        self.stack.addWidget(map_page)      # index 1

        # Page 2 — record_bag
        bag_page = QWidget()
        bl = QVBoxLayout(bag_page); bl.setContentsMargins(0,0,0,0)
        bl.addWidget(QLabel("Bag save path:"))
        self.bag_path_input = QLineEdit()
        self.bag_path_input.setPlaceholderText("e.g. /home/user/Desktop/Data_records")
        bl.addWidget(self.bag_path_input)
        self.stack.addWidget(bag_page)      # index 2

        # Page 3 — rough_goal
        goal_page = QWidget()
        gl = QVBoxLayout(goal_page); gl.setContentsMargins(0,0,0,0)
        goal_hint = QLabel(MAP_FOLDER_HINT)
        goal_hint.setWordWrap(True)
        gl.addWidget(goal_hint)
        self.goal_map_input = MapFolderInput()
        gl.addWidget(self.goal_map_input)
        note = QLabel(
            "Needs a lanelet2_map.osm + map_projector_info.yaml in that folder. "
            "Opens an OpenStreetMap view — click a point (or search an address) "
            "and a Rough Goal is sent to Autoware, aligned with the nearest lane."
        )
        note.setWordWrap(True)
        note.setStyleSheet("color:#999; font-size:10px;")
        gl.addWidget(note)
        self.stack.addWidget(goal_page)     # index 3

        layout.addWidget(self.stack)
        self.type_combo.currentIndexChanged.connect(self._on_type_change)

        row = QHBoxLayout()
        ok = QPushButton("Save");   ok.clicked.connect(self.accept)
        ca = QPushButton("Cancel"); ca.clicked.connect(self.reject)
        row.addWidget(ok); row.addWidget(ca)
        layout.addLayout(row)

        if entry:
            t = entry.get("type", "regular")
            idx = self.type_combo.findData(t)
            if idx >= 0:
                self.type_combo.setCurrentIndex(idx)
            self.name_input.setText(entry.get("name", ""))
            if t == "regular":
                self.workspace_input.setText(entry.get("workspace", ""))
                self.cmd_input.setPlainText(entry.get("command", ""))
            elif t in ("planning_sim", "autoware"):
                self.map_input.setText(entry.get("map_folder", ""))
            elif t == "record_bag":
                self.bag_path_input.setText(entry.get("bag_path", ""))
            elif t == "rough_goal":
                self.goal_map_input.setText(entry.get("map_folder", ""))
        else:
            self._on_type_change(0)

    def _on_type_change(self, _):
        t = self.type_combo.currentData()
        page = {"regular": 0, "planning_sim": 1, "autoware": 1, "record_bag": 2, "rough_goal": 3}.get(t, 0)
        self.stack.setCurrentIndex(page)
        defaults = {"planning_sim": "Planning Sim", "autoware": "Autoware",
                    "record_bag": "Record Bag", "rough_goal": "Rough Goal Map"}
        if t in defaults and not self.name_input.text():
            self.name_input.setText(defaults[t])

    def get_entry(self):
        t    = self.type_combo.currentData()
        name = self.name_input.text().strip()
        if t == "regular":
            ws  = self.workspace_input.text().strip()
            cmd = self.cmd_input.toPlainText().strip()
            return {"type": "regular", "name": name, "workspace": ws, "command": cmd}
        if t in ("planning_sim", "autoware"):
            mf = self.map_input.text().strip()
            return {"type": t, "name": name, "command": build_command(t, mf), "map_folder": mf}
        if t == "rough_goal":
            mf = self.goal_map_input.text().strip()
            return {"type": "rough_goal", "name": name, "map_folder": mf}
        # record_bag
        bp = self.bag_path_input.text().strip()
        return {"type": "record_bag", "name": name, "bag_path": bp, "bag_name": "", "topics": []}


# ---------------------------------------------------------------------------
# Drag handle
# ---------------------------------------------------------------------------

class DragHandle(QLabel):
    def __init__(self, parent=None):
        super().__init__("⠿", parent)
        self.setFixedWidth(18)
        self.setAlignment(Qt.AlignCenter)
        self.setCursor(QCursor(Qt.SizeVerCursor))
        self.setStyleSheet("color:#666; font-size:16px; padding:0;")
        self.setToolTip("Drag to reorder")


# ---------------------------------------------------------------------------
# Process runner. Lives outside the button widgets, so a running process keeps
# being tracked when the button list is rebuilt after an add / edit / delete.
# ---------------------------------------------------------------------------

LOG_CAP_BYTES = 64 * 1024 * 1024
HISTORY_CAP = 2 * 1024 * 1024        # raw terminal output kept in memory for the Terminal window
TERM_COLS, TERM_ROWS = 200, 50


def _pty_child_setup():
    """Runs in the child between fork and exec (Popen already did setsid and
    wired the pty to stdin/stdout/stderr): make the pty the controlling
    terminal, and ignore SIGHUP so that a crashing GUI does not take the
    program (e.g. Autoware) down with it."""
    fcntl.ioctl(0, termios.TIOCSCTTY, 0)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)


class ProcessRunner(QObject):
    """Runs one button's command on a hidden pseudo-terminal, in its own session,
    and keeps tracking it until every process of that session is gone (not just
    the starting shell). The terminal can be shown any time (TerminalDialog)."""
    changed = pyqtSignal()
    output = pyqtSignal(bytes)           # raw terminal output, for open Terminal windows
    started = pyqtSignal(str)            # a run began (argument: button name)

    def __init__(self, log_fn):
        super().__init__()
        self._log = log_fn
        self.process = None
        self.sid = None
        self.stopping = False
        self.name = ""
        self.log_path = None
        self.run_id = 0
        self._master = None
        self._notifier = None
        self._log_fh = None
        self._stripper = AnsiStripper()
        self._hist = collections.deque()
        self._hist_size = 0
        self._size = (TERM_COLS, TERM_ROWS)
        self._timer = QTimer(self)
        self._timer.setInterval(700)
        self._timer.timeout.connect(self._poll)

    @property
    def state(self):
        if self.sid is None:
            return "idle"
        return "stopping" if self.stopping else "running"

    def is_active(self):
        """True while the shell OR anything it started (same session) is alive."""
        if self.sid is None:
            return False
        if self.process is not None and self.process.poll() is None:
            return True
        return bool(session_members(self.sid))

    # ---- terminal plumbing ----
    def history_bytes(self):
        return b"".join(self._hist)

    def send_input(self, data):
        """Type into the program's terminal (Ctrl+C is b'\\x03')."""
        if self._master is None:
            return False
        try:
            os.write(self._master, data)
            return True
        except OSError:
            return False

    def resize(self, cols, rows):
        self._size = (cols, rows)
        if self._master is not None:
            self._set_winsize(self._master)

    def _set_winsize(self, fd):
        cols, rows = self._size
        try:
            fcntl.ioctl(fd, termios.TIOCSWINSZ, struct.pack("HHHH", rows, cols, 0, 0))
        except OSError:
            pass

    def _on_readable(self):
        if self._master is None:
            return
        try:
            data = os.read(self._master, 65536)
        except BlockingIOError:
            return
        except OSError:                  # EIO: every copy of the slave side is closed
            data = b""
        if not data:
            self._close_master()
            return
        self._hist.append(data)
        self._hist_size += len(data)
        while self._hist_size > HISTORY_CAP and len(self._hist) > 1:
            self._hist_size -= len(self._hist.popleft())
        if self._log_fh is not None:
            try:
                self._log_fh.write(self._stripper.feed(data).encode("utf-8", "replace"))
                self._log_fh.flush()
            except (OSError, ValueError):
                pass
        self.output.emit(data)

    def _close_master(self):
        if self._notifier is not None:
            self._notifier.setEnabled(False)
            self._notifier.deleteLater()
            self._notifier = None
        if self._master is not None:
            try:
                os.close(self._master)
            except OSError:
                pass
            self._master = None

    def _close_log(self):
        if self._log_fh is not None:
            try:
                self._log_fh.close()
            except OSError:
                pass
            self._log_fh = None

    # ---- lifecycle ----
    def start(self, cmd, name):
        if self.is_active():
            self._log(f"'{name}' is already running")
            return False
        self.name = name
        master = slave = None
        try:
            self.log_path = new_run_log(name)               # ~/.autoware_gui_logs/<name>/<timestamp>.log
            self._log_fh = open(self.log_path, "ab")        # O_APPEND, so truncating it later is safe
            self._log_fh.write(f"===== {datetime.now():%Y-%m-%d %H:%M:%S}  $ {cmd}\n".encode())
            self._log_fh.flush()
            master, slave = pty.openpty()
            self._set_winsize(master)
            env = dict(os.environ, TERM="xterm-256color")
            self.process = subprocess.Popen(
                ["bash", "-c", cmd], stdin=slave, stdout=slave, stderr=slave, env=env,
                start_new_session=True, preexec_fn=_pty_child_setup)
        except Exception as e:
            for fd in (master, slave):
                if fd is not None:
                    try:
                        os.close(fd)
                    except OSError:
                        pass
            self._close_log()
            self.process = None
            self._log(f"✗ Error: {e}")
            return False
        os.close(slave)                                     # the child owns the slave side now
        os.set_blocking(master, False)
        self._master = master
        self._notifier = QSocketNotifier(master, QSocketNotifier.Read, self)
        self._notifier.activated.connect(self._on_readable)
        self._hist.clear()
        self._hist_size = 0
        self._stripper = AnsiStripper()
        self.run_id += 1
        self.sid = self.process.pid          # setsid -> pid == session id == process group id
        self.stopping = False
        self._timer.start()
        self._log(f"✓ '{name}' started (PID {self.process.pid}) — output: {self.log_path}")
        self.changed.emit()
        self.started.emit(name)
        return True

    def stop(self):
        """Polite stop (SIGTERM). Call kill() / click again to force."""
        if not self.is_active():
            self._finish()
            return
        self.stopping = True
        members = session_members(self.sid)
        try:
            os.killpg(self.sid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            pass
        for pid, pgrp in members.items():          # anything that left the process group
            if pgrp != self.sid and pid != os.getpid():
                try:
                    os.kill(pid, signal.SIGTERM)
                except (ProcessLookupError, PermissionError):
                    pass
        self._log(f"■ stopping '{self.name}'… (click again to force kill)")
        self.changed.emit()

    def kill(self):
        """SIGKILL everything this button started."""
        if self.sid is None:
            self._log("✖ nothing to kill (not started from this GUI session)")
            return
        name = self.name
        n = kill_session(self.sid)
        if self.process is not None:
            try:
                self.process.wait(timeout=1)       # reap the shell
            except Exception:
                pass
        self._finish()
        if n:
            self._log(f"✖ '{name}' KILLED — {n} process{'es' if n != 1 else ''} terminated (SIGKILL)")
        else:
            self._log(f"✖ '{name}': no running processes found")

    def shutdown(self, grace=5.0):
        """For GUI exit: SIGTERM, wait up to `grace` seconds, then SIGKILL leftovers."""
        if not self.is_active():
            self._close_master()
            self._close_log()
            return
        self._timer.stop()
        self.stop()
        deadline = time.time() + grace
        while time.time() < deadline and self.is_active():
            time.sleep(0.1)
        if self.is_active():
            kill_session(self.sid)
        self._close_master()
        self._close_log()
        self.process = None
        self.sid = None

    def _finish(self):
        self._timer.stop()
        self._drain()
        self._close_master()
        self._close_log()
        self.process = None
        self.sid = None
        self.stopping = False
        self.changed.emit()

    def _drain(self):
        """Pick up output the program wrote just before it exited."""
        while self._master is not None:
            try:
                data = os.read(self._master, 65536)
            except (BlockingIOError, OSError):
                break
            if not data:
                break
            self._hist.append(data)
            self._hist_size += len(data)
            if self._log_fh is not None:
                try:
                    self._log_fh.write(self._stripper.feed(data).encode("utf-8", "replace"))
                except (OSError, ValueError):
                    pass
            self.output.emit(data)

    def _poll(self):
        if self.sid is None:
            self._timer.stop()
            return
        if self.is_active():
            self._cap_log()
            return
        code = self.process.returncode if self.process is not None else None
        was_stopping, name = self.stopping, self.name
        tail = "" if was_stopping else self._tail()
        self._finish()
        if was_stopping:
            self._log(f"■ '{name}' stopped")
        elif code in (-signal.SIGINT, 128 + signal.SIGINT):
            self._log(f"■ '{name}' interrupted (Ctrl+C)")
        elif code in (-signal.SIGTERM, 128 + signal.SIGTERM):
            self._log(f"■ '{name}' terminated")
        elif code == 0:
            self._log(f"✓ '{name}' finished (exit code 0)")
        else:
            self._log(f"⚠ '{name}' exited on its own (exit code {code}). Full output: {self.log_path}")
            if tail:
                self._log(tail)

    def _tail(self):
        try:
            with open(self.log_path, "rb") as f:
                f.seek(0, 2)
                size = f.tell()
                f.seek(max(0, size - 4096))
                lines = f.read().decode(errors="replace").splitlines()
        except (OSError, TypeError):
            return ""
        lines = [l for l in lines if l.strip() and not l.startswith("=====")][-8:]
        return "\n".join("   | " + l for l in lines)

    def _cap_log(self):
        try:
            if self.log_path and os.path.getsize(self.log_path) > LOG_CAP_BYTES:
                os.truncate(self.log_path, 0)       # we append (O_APPEND), so writing just continues
        except OSError:
            pass


# ---------------------------------------------------------------------------
# Elided label (long paths / names are cut with an ellipsis, full text in tooltip)
# ---------------------------------------------------------------------------

class ElidedLabel(QLabel):
    def __init__(self, text="", mode=Qt.ElideMiddle):
        super().__init__()
        self._full = text
        self._mode = mode
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.setMinimumWidth(20)
        self._apply()

    def setText(self, text):
        self._full = text
        self._apply()

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._apply()

    def _apply(self):
        self.setToolTip(self._full)
        w = max(self.width() - 24, 20)
        super().setText(self.fontMetrics().elidedText(self._full, self._mode, w))


# ---------------------------------------------------------------------------
# Button tile
# ---------------------------------------------------------------------------

TILE_MIN_W = 250
TILE_SPACING = 12


class CommandButton(QFrame):
    def __init__(self, entry, runner, on_edit, on_delete, on_map_changed, log_fn,
                 is_autoware_running_fn, get_rough_goal_publisher_fn=None):
        super().__init__()
        self._entry               = entry
        self.runner               = runner
        self._log                 = log_fn
        self._on_map_changed      = on_map_changed
        self._is_autoware_running = is_autoware_running_fn
        self._get_publisher       = get_rough_goal_publisher_fn

        btn_type = entry.get("type", "regular")
        self._btn_type   = btn_type
        self._idle_style = IDLE_STYLES.get(btn_type, STYLE_IDLE_REGULAR)
        accent           = ACCENT_COLORS.get(btn_type, "#444")

        self.setFrameShape(QFrame.StyledPanel)
        self.setObjectName("card")
        self.setStyleSheet(
            f"QFrame#card{{border:1px solid #3a3a3a;border-top:4px solid {accent};"
            f"border-radius:12px;background:#262626;}}"
        )
        self.setMinimumWidth(TILE_MIN_W)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)

        outer = QVBoxLayout(self)
        outer.setContentsMargins(12, 10, 12, 12)
        outer.setSpacing(8)
        self._build_header(outer, btn_type, on_edit, on_delete)
        self._build_body(outer, btn_type)
        outer.addStretch()
        self._build_footer(outer, btn_type)

        runner.changed.connect(self._refresh_ui)
        self._refresh_ui()

    # ---- helpers ----
    def _make_badge(self, btn_type):
        accent = ACCENT_COLORS.get(btn_type, "#444")
        badge = QLabel(TYPE_ICONS.get(btn_type, "⚙"))
        badge.setFixedSize(32, 32)
        badge.setAlignment(Qt.AlignCenter)
        badge.setStyleSheet(f"QLabel{{background:{accent};color:white;border-radius:16px;font-size:14px;}}")
        return badge

    def _make_icon_btn(self, icon, tip, slot, danger=False):
        b = QPushButton(icon)
        b.setFixedSize(22, 22)
        b.setToolTip(tip)
        bg, hov = ("#5a2a2a", "#a33") if danger else ("#3a3a3a", "#555")
        b.setStyleSheet(f"QPushButton{{background:{bg};color:#ddd;border:none;border-radius:11px;font-size:10px;}}QPushButton:hover{{background:{hov};}}")
        b.clicked.connect(slot)
        return b

    def _chip(self, outer, text, slot=None, tip=""):
        row = QHBoxLayout()
        row.setSpacing(6)
        chip = ElidedLabel(text)
        chip.setStyleSheet("QLabel{background:#3a3a3a;color:#ccc;font-size:10px;border-radius:9px;padding:3px 10px;}")
        row.addWidget(chip, 1)
        if slot is not None:
            row.addWidget(self._make_icon_btn("✎" if tip != "Topic Selection" else "☰", tip, slot))
        outer.addLayout(row)
        return chip

    def _topic_summary(self, topics):
        if not topics:
            return "Topics:  all  (no filter)"
        return f"Topics:  {len(topics)} selected"

    # ---- layout ----
    def _build_header(self, outer, btn_type, on_edit, on_delete):
        row = QHBoxLayout()
        row.setSpacing(6)
        self.handle = DragHandle()
        row.addWidget(self.handle)
        row.addWidget(self._make_badge(btn_type))
        box = QVBoxLayout()
        box.setSpacing(0)
        name = ElidedLabel(self._entry["name"], Qt.ElideRight)
        name.setStyleSheet("color:#f0f0f0;font-size:12px;font-weight:bold;")
        box.addWidget(name)
        sub = QLabel(TYPE_LABELS.get(btn_type, "LAUNCH"))
        sub.setStyleSheet(f"color:{ACCENT_COLORS.get(btn_type, '#888')};font-size:9px;font-weight:600;letter-spacing:1px;")
        box.addWidget(sub)
        row.addLayout(box, 1)
        row.addWidget(self._make_icon_btn("✎", "Edit", lambda: on_edit(self._entry)))
        row.addWidget(self._make_icon_btn("✕", "Delete", lambda: on_delete(self._entry), danger=True))
        outer.addLayout(row)

    def _build_body(self, outer, btn_type):
        entry = self._entry
        if btn_type == "regular":
            ws = entry.get("workspace", "")
            self.ws_label = self._chip(outer, f"🗀 {ws if ws else 'no workspace set'}",
                                       self._change_workspace, "Change Workspace")
            self._chip(outer, f"$ {entry.get('command', '')}")
        elif btn_type in ("planning_sim", "autoware", "rough_goal"):
            self.map_label = self._chip(outer, f"🗺 {entry.get('map_folder', '—')}",
                                        self._change_map, "Change Map")
        elif btn_type == "record_bag":
            self.path_label = self._chip(outer, f"🗀 {entry.get('bag_path', 'no path set')}",
                                         self._change_bag_path, "Change Path")
            self.bag_name_label = self._chip(outer, f"🏷 {entry.get('bag_name', '') or 'no name set'}",
                                             self._change_bag_name, "Change Name")
            self.topic_label = self._chip(outer, self._topic_summary(entry.get("topics", [])),
                                          self._select_topics, "Topic Selection")

    def _build_footer(self, outer, btn_type):
        self.status_label = QLabel("")
        self.status_label.setStyleSheet("font-size:10px;font-weight:600;color:#888;")
        status_row = QHBoxLayout()
        status_row.setSpacing(6)
        status_row.addWidget(self.status_label, 1)
        if btn_type != "rough_goal":
            term_btn = QPushButton("Terminal")
            term_btn.setFixedHeight(22)
            term_btn.setToolTip("Open this button's terminal: see the live output, type, press Ctrl+C")
            term_btn.setStyleSheet("QPushButton{background:#2f3b4a;color:#cfe3ff;border:1px solid #46607f;border-radius:11px;padding:0 12px;font-size:10px;}QPushButton:hover{background:#3d5068;color:white;}")
            term_btn.clicked.connect(self._open_terminal)
            status_row.addWidget(term_btn)
            logs_btn = QPushButton("Logs")
            logs_btn.setFixedHeight(22)
            logs_btn.setToolTip("Open the live output / past runs of this button")
            logs_btn.setStyleSheet("QPushButton{background:#333;color:#bbb;border:1px solid #4a4a4a;border-radius:11px;padding:0 12px;font-size:10px;}QPushButton:hover{background:#444;color:white;}")
            logs_btn.clicked.connect(self._open_logs)
            status_row.addWidget(logs_btn)
        outer.addLayout(status_row)
        row = QHBoxLayout()
        row.setSpacing(8)
        if btn_type == "record_bag":
            self.start_btn = QPushButton("●  Start")
            self.start_btn.setFixedHeight(34)
            self.start_btn.setStyleSheet(STYLE_START_GREEN)
            self.start_btn.clicked.connect(self._start)
            row.addWidget(self.start_btn, 1)
            self.stop_btn = QPushButton("■  Stop")
            self.stop_btn.setFixedHeight(34)
            self.stop_btn.setStyleSheet(STYLE_STOP_RED)
            self.stop_btn.clicked.connect(self._stop_clicked)
            row.addWidget(self.stop_btn, 1)
        elif btn_type == "rough_goal":
            self.open_map_btn = QPushButton("🗺  Open Map")
            self.open_map_btn.setFixedHeight(34)
            self.open_map_btn.setStyleSheet(STYLE_ROUGH_GOAL_BTN)
            self.open_map_btn.clicked.connect(self._open_rough_goal_map)
            row.addWidget(self.open_map_btn, 1)
        else:
            self.run_btn = QPushButton("▶  Run")
            self.run_btn.setFixedHeight(34)
            self.run_btn.setStyleSheet(self._idle_style)
            self.run_btn.clicked.connect(self._toggle)
            row.addWidget(self.run_btn, 1)
            if btn_type in KILL_TYPES:
                self.kill_btn = QPushButton("✖  KILL")
                self.kill_btn.setFixedHeight(34)
                self.kill_btn.setToolTip("Force-kill (SIGKILL) everything this button started, including leftover nodes")
                self.kill_btn.setStyleSheet(STYLE_KILL)
                self.kill_btn.clicked.connect(self.runner.kill)
                row.addWidget(self.kill_btn)
        outer.addLayout(row)

    # ---- state -> UI ----
    def _refresh_ui(self):
        state = self.runner.state
        if self._btn_type == "rough_goal":
            return
        if self._btn_type == "record_bag":
            self.start_btn.setEnabled(state == "idle")
            self.stop_btn.setEnabled(state != "idle")
            self.stop_btn.setText("✖  Force stop" if state == "stopping" else "■  Stop")
            text = {"idle": "", "running": "● Recording", "stopping": "● Stopping…"}[state]
        else:
            if state == "idle":
                self.run_btn.setText("▶  Run")
                self.run_btn.setStyleSheet(self._idle_style)
            elif state == "running":
                self.run_btn.setText("■  Stop")
                self.run_btn.setStyleSheet(STYLE_RUNNING)
            else:
                self.run_btn.setText("✖  Force stop")
                self.run_btn.setStyleSheet(STYLE_STOPPING)
            text = {"idle": "", "running": "● Running", "stopping": "● Stopping…"}[state]
        color = {"idle": "#888", "running": "#4caf50", "stopping": "#e0a030"}[state]
        self.status_label.setStyleSheet(f"font-size:10px;font-weight:600;color:{color};")
        self.status_label.setText(text)

    def _open_terminal(self):
        dlg = getattr(self, "_term_dialog", None)
        if dlg is not None:
            try:
                if dlg.isVisible():
                    dlg.raise_(); dlg.activateWindow()
                    return
            except RuntimeError:            # underlying window already deleted
                pass
        self._term_dialog = TerminalDialog(self.window(), self._entry["name"], self.runner)
        self._term_dialog.show()

    def _open_logs(self):
        dlg = getattr(self, "_log_dialog", None)
        if dlg is not None:
            try:
                if dlg.isVisible():
                    dlg.raise_(); dlg.activateWindow()
                    return
            except RuntimeError:            # underlying window already deleted
                pass
        self._log_dialog = LogViewerDialog(self.window(), self._entry["name"], self.runner)
        self._log_dialog.show()

    # ---- rough goal map picker ----
    def _open_rough_goal_map(self):
        if self._is_autoware_running is not None and not self._is_autoware_running():
            QMessageBox.warning(self, "Autoware Not Running",
                "Rough Goal needs Autoware to be running first (so it can receive the goal).")
            return
        map_folder = self._entry.get("map_folder", "").strip()
        if not map_folder:
            QMessageBox.warning(self, "No Map Set", "Please set a map folder first.")
            return
        resolved = resolve_map_path(map_folder)
        if not resolved.exists():
            QMessageBox.warning(self, "Map Not Found", f"Couldn't find:\n{resolved}")
            return
        try:
            publisher = self._get_publisher() if self._get_publisher else RoughGoalPublisher()
            dlg = MapPickerDialog(self, resolved, log_fn=self._log, publisher=publisher)
            dlg.exec_()
        except Exception as e:
            QMessageBox.critical(self, "Error", f"Couldn't open the map:\n{e}")

    # ---- workspace change ----
    def _change_workspace(self):
        dlg = QDialog(self)
        dlg.setWindowTitle("Change Workspace")
        dlg.setMinimumWidth(420)
        layout = QVBoxLayout(dlg)
        layout.setContentsMargins(16,16,16,16); layout.setSpacing(8)
        layout.addWidget(QLabel("Workspace path  (directory containing install/setup.bash):"))
        inp = QLineEdit(self._entry.get("workspace", ""))
        inp.setPlaceholderText("e.g. /home/user/autoware")
        layout.addWidget(inp)
        row = QHBoxLayout()
        ok = QPushButton("Apply");  ok.clicked.connect(dlg.accept)
        ca = QPushButton("Cancel"); ca.clicked.connect(dlg.reject)
        row.addWidget(ok); row.addWidget(ca)
        layout.addLayout(row)
        if dlg.exec_() == QDialog.Accepted:
            ws = inp.text().strip()
            self._entry["workspace"] = ws
            self.ws_label.setText(f"🗀 {ws if ws else 'no workspace set'}")
            self._on_map_changed()

    # ---- map change (planning_sim / autoware / rough_goal) ----
    def _change_map(self):
        btn_type = self._entry.get("type")
        dlg = ChangeMapDialog(self, self._entry.get("map_folder", ""))
        if dlg.exec_() == QDialog.Accepted:
            new_map = dlg.get_map()
            if not new_map:
                return
            self._entry["map_folder"] = new_map
            if btn_type in ("planning_sim", "autoware"):
                self._entry["command"] = build_command(btn_type, new_map)
            self.map_label.setText(f"🗺 {new_map}")
            self._log(f"✓ Map changed to '{new_map}'")
            self._on_map_changed()

    # ---- bag path change ----
    def _change_bag_path(self):
        dlg = QDialog(self)
        dlg.setWindowTitle("Change Bag Path")
        dlg.setMinimumWidth(400)
        layout = QVBoxLayout(dlg)
        layout.setContentsMargins(16,16,16,16); layout.setSpacing(8)
        layout.addWidget(QLabel("Bag save path:"))
        inp = QLineEdit(self._entry.get("bag_path", ""))
        inp.setPlaceholderText("e.g. /home/user/Desktop/Data_records")
        layout.addWidget(inp)
        row = QHBoxLayout()
        ok = QPushButton("Apply");  ok.clicked.connect(dlg.accept)
        ca = QPushButton("Cancel"); ca.clicked.connect(dlg.reject)
        row.addWidget(ok); row.addWidget(ca)
        layout.addLayout(row)
        if dlg.exec_() == QDialog.Accepted:
            new_path = inp.text().strip()
            if new_path:
                self._entry["bag_path"] = new_path
                self.path_label.setText(f"🗀 {new_path}")
                self._on_map_changed()

    # ---- bag name change ----
    def _change_bag_name(self):
        dlg = QDialog(self)
        dlg.setWindowTitle("Change Bag Name")
        dlg.setMinimumWidth(380)
        layout = QVBoxLayout(dlg)
        layout.setContentsMargins(16,16,16,16); layout.setSpacing(8)
        layout.addWidget(QLabel("Bag folder name:"))
        inp = QLineEdit(self._entry.get("bag_name", ""))
        inp.setPlaceholderText("e.g. my_recording")
        layout.addWidget(inp)
        row = QHBoxLayout()
        ok = QPushButton("Apply");  ok.clicked.connect(dlg.accept)
        ca = QPushButton("Cancel"); ca.clicked.connect(dlg.reject)
        row.addWidget(ok); row.addWidget(ca)
        layout.addLayout(row)
        if dlg.exec_() == QDialog.Accepted:
            new_name = inp.text().strip()
            if new_name:
                self._entry["bag_name"] = new_name
                self.bag_name_label.setText(f"🏷 {new_name}")
                self._on_map_changed()

    # ---- topic selection ----
    def _select_topics(self):
        dlg = TopicSelectionDialog(self, self._entry.get("topics", []))
        if dlg.exec_() == QDialog.Accepted:
            topics = dlg.get_selected_topics()
            self._entry["topics"] = topics
            self.topic_label.setText(self._topic_summary(topics))
            self._on_map_changed()
            self._log(f"✓ Topic selection updated: {len(topics) if topics else 'all'} topic(s)")

    # ---- process control ----
    def _is_running(self):
        return self.runner.is_active()

    def _toggle(self):
        if self.runner.is_active():
            self._stop_clicked()
        else:
            self._start()

    def _stop_clicked(self):
        """First click: polite SIGTERM. Click again while it is stopping: force kill."""
        if self.runner.stopping:
            self.runner.kill()
        else:
            self.runner.stop()

    def _start(self):
        btn_type = self._btn_type
        if btn_type == "record_bag":
            if not self._is_autoware_running():
                QMessageBox.warning(self, "Autoware Not Running",
                    "Bag recording requires Autoware to be running first.")
                return
            bag_path = self._entry.get("bag_path", "").strip()
            if not bag_path:
                QMessageBox.warning(self, "No Bag Path", "Please set a bag save path first.")
                return
            bag_name = self._entry.get("bag_name", "").strip()
            if not bag_name:
                QMessageBox.warning(self, "No Bag Name", "Please set a bag name first.")
                return
            os.makedirs(bag_path, exist_ok=True)
            cmd = build_bag_command(bag_path, bag_name, self._entry.get("topics", []))
        elif btn_type == "regular":
            ws  = self._entry.get("workspace", "").strip()
            raw = self._entry["command"]
            cmd = f"cd {ws} && source install/setup.bash && {raw}" if ws else raw
        else:
            cmd = self._entry["command"]
        dups = find_running_duplicates(cmd)
        if dups and not self._confirm_duplicates(dups):
            self._log(f"✖ '{self._entry['name']}' not started: it already seems to be running "
                      f"(PID {', '.join(str(d[0]) for d in dups)})")
            return
        self._log(f"\n$ {cmd}")
        self.runner.start(cmd, self._entry["name"])

    def _confirm_duplicates(self, dups):
        lines = "\n".join(f"  PID {pid}  (running for {age})\n    {line[:110]}" for pid, age, line in dups[:5])
        box = QMessageBox(self)
        box.setIcon(QMessageBox.Warning)
        box.setWindowTitle("Already running?")
        box.setText(f"'{self._entry['name']}' looks like it is already running "
                    f"({len(dups)} matching process{'es' if len(dups) != 1 else ''}).")
        box.setInformativeText("Starting it again will create duplicate nodes (and usually errors).\n"
                               "It may have been started by another button, a terminal, or an old GUI session.")
        box.setDetailedText(lines)
        cancel = box.addButton("Cancel", QMessageBox.RejectRole)
        box.addButton("Start anyway", QMessageBox.AcceptRole)
        box.setDefaultButton(cancel)
        box.exec_()
        return box.clickedButton() is not cancel


# ---------------------------------------------------------------------------
# Tile grid (drag a tile by its handle to reorder)
# ---------------------------------------------------------------------------

class ButtonList(QWidget):
    reordered = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self._grid = QGridLayout(self)
        self._grid.setContentsMargins(0, 0, 0, 0)
        self._grid.setSpacing(TILE_SPACING)
        self._widgets = []
        self._hint = None
        self._cols = 0
        self._drag_widget = None

    def widgets(self):
        return list(self._widgets)

    def clear(self):
        for w in self._widgets:
            self._grid.removeWidget(w)
            w.deleteLater()
        self._widgets = []
        if self._hint is not None:
            self._grid.removeWidget(self._hint)
            self._hint.deleteLater()
            self._hint = None
        self._cols = 0

    def set_hint(self, text):
        self._hint = QLabel(text)
        self._hint.setAlignment(Qt.AlignCenter)
        self._hint.setStyleSheet("color:#666; font-size:12px;")
        self._grid.addWidget(self._hint, 0, 0)

    def add_widget(self, w):
        w.handle.installEventFilter(self)
        self._widgets.append(w)
        self._reflow()

    def _calc_cols(self):
        avail = max(self.width(), TILE_MIN_W)
        return max(1, (avail + TILE_SPACING) // (TILE_MIN_W + TILE_SPACING))

    def _reflow(self):
        for w in self._widgets:
            self._grid.removeWidget(w)
        cols = self._calc_cols()
        for c in range(max(cols, self._cols) + 1):
            self._grid.setColumnStretch(c, 1 if c < cols else 0)
        for r in range(len(self._widgets) + 2):
            self._grid.setRowStretch(r, 0)
        for i, w in enumerate(self._widgets):
            self._grid.addWidget(w, i // cols, i % cols)
        self._grid.setRowStretch((len(self._widgets) + cols - 1) // cols, 1)   # keep tiles top-aligned
        self._cols = cols
        self._grid.activate()

    def resizeEvent(self, e):
        super().resizeEvent(e)
        if self._widgets and self._calc_cols() != self._cols:
            self._reflow()

    def eventFilter(self, obj, event):
        from PyQt5.QtCore import QEvent
        if event.type() == QEvent.MouseButtonPress and event.button() == Qt.LeftButton:
            tile = obj.parent()
            while tile and not isinstance(tile, CommandButton):
                tile = tile.parent()
            if tile:
                self._drag_widget = tile
                return True
        elif event.type() == QEvent.MouseMove and self._drag_widget:
            pos = self.mapFromGlobal(event.globalPos())
            for i, w in enumerate(self._widgets):
                if w is not self._drag_widget and w.geometry().contains(pos):
                    self._widgets.remove(self._drag_widget)
                    self._widgets.insert(i, self._drag_widget)
                    self._reflow()
                    break
            return True
        elif event.type() == QEvent.MouseButtonRelease and self._drag_widget:
            self._drag_widget = None
            self.reordered.emit()
            return True
        return super().eventFilter(obj, event)


# ---------------------------------------------------------------------------
# Main window
# ---------------------------------------------------------------------------

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Autoware GUI")
        self.setMinimumSize(700, 560)
        # Start at a comfortable size, but never larger than the screen
        # (available geometry is in scaled/logical pixels).
        avail = QApplication.primaryScreen().availableGeometry()
        self.resize(min(900, int(avail.width() * 0.95)), min(820, int(avail.height() * 0.92)))
        self.buttons_data       = load_buttons()
        self._button_widgets    = []
        self._rough_goal_publisher = None
        self._runners = {}      # button id -> ProcessRunner (survives list rebuilds)
        self._dup_worker = None
        self._last_dups = None
        self._setup_ui()

    def _setup_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(16, 16, 16, 16)
        main_layout.setSpacing(12)

        self.setStyleSheet("""
            QMainWindow, QWidget { background:#1e1e1e; color:#ddd; }
            QLabel { color:#ddd; background:transparent; }
            QLineEdit, QTextEdit, QComboBox {
                background:#2b2b2b; color:#eee;
                border:1px solid #555; border-radius:4px; padding:4px;
            }
            QComboBox::drop-down { border:none; }
            QPushButton { font-size:11px; }
        """)

        top = QHBoxLayout()
        title = QLabel("Autoware Command Panel")
        title.setFont(QFont("Sans", 14, QFont.Bold))
        top.addWidget(title)
        top.addStretch()
        scale_label = QLabel("Display scale:")
        scale_label.setStyleSheet("color:#aaa;font-size:10px;")
        top.addWidget(scale_label)
        self.scale_combo = QComboBox()
        self.scale_combo.setToolTip("Zoom the whole interface (e.g. for a TV). Applies after restarting the GUI.")
        for sc in sorted(set(SCALE_CHOICES + [UI_SCALE])):
            self.scale_combo.addItem(f"{round(sc * 100)}%", sc)
        self.scale_combo.setCurrentIndex(self.scale_combo.findData(UI_SCALE))
        self.scale_combo.activated.connect(self._on_scale_changed)
        top.addWidget(self.scale_combo)
        top.addSpacing(8)
        add_btn = QPushButton("+ Add Button")
        add_btn.setFixedHeight(36)
        add_btn.setStyleSheet("QPushButton{background:#2a7a2a;color:white;border:none;border-radius:4px;padding:0 16px;font-size:12px;}QPushButton:hover{background:#3a9a3a;}")
        add_btn.clicked.connect(self.add_button)
        top.addWidget(add_btn)
        main_layout.addLayout(top)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setStyleSheet("QScrollArea { border:none; }")
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.btn_list = ButtonList()
        self.btn_list.reordered.connect(self._on_reordered)
        scroll.setWidget(self.btn_list)
        main_layout.addWidget(scroll, stretch=2)

        log_label = QLabel("Terminal Output:")
        log_label.setFont(QFont("Sans", 10, QFont.Bold))
        main_layout.addWidget(log_label)

        self.log_area = QTextEdit()
        self.log_area.setReadOnly(True)
        self.log_area.setFont(QFont("Monospace", 9))
        self.log_area.setFixedHeight(180)
        self.log_area.setStyleSheet("QTextEdit{background:#111;color:#0f0;border:1px solid #333;border-radius:4px;}")
        main_layout.addWidget(self.log_area)

        self._rebuild_buttons()

    def _on_scale_changed(self, index):
        new = self.scale_combo.itemData(index)
        if new is None or abs(new - UI_SCALE) < 1e-6:
            return
        settings = load_settings()
        settings["ui_scale"] = new
        save_settings(settings)
        pct = f"{round(new * 100)}%"
        running = [w._entry["name"] for w in self._button_widgets if w._is_running()]
        if running:
            QMessageBox.information(
                self, "Display scale saved",
                f"Display scale {pct} is saved and will apply the next time the GUI starts.\n\n"
                f"Restarting now would stop: {', '.join(running)}.")
            self._log(f"✓ Display scale set to {pct} — restart the GUI to apply.")
            return
        reply = QMessageBox.question(
            self, "Restart GUI?", f"Restart the GUI now to apply {pct}?",
            QMessageBox.Yes | QMessageBox.No)
        if reply == QMessageBox.Yes:
            self._restart_app()
        else:
            self._log(f"✓ Display scale set to {pct} — restart the GUI to apply.")

    def _restart_app(self):
        for r in list(self._runners.values()):
            r.shutdown()
        if self._rough_goal_publisher is not None:
            self._rough_goal_publisher.shutdown()
        os.execv(sys.executable, [sys.executable, os.path.abspath(sys.argv[0])] + RESTART_ARGS)

    def _is_autoware_running(self):
        for w in self._button_widgets:
            if w._entry.get("type") == "autoware" and w._is_running():
                return True
        return False

    def _get_rough_goal_publisher(self):
        if self._rough_goal_publisher is None:
            self._rough_goal_publisher = RoughGoalPublisher()
            self._rough_goal_publisher.start()
        return self._rough_goal_publisher

    def _on_reordered(self):
        self.buttons_data = [w._entry for w in self.btn_list.widgets()]
        save_buttons(self.buttons_data)

    def _get_runner(self, entry):
        eid = entry.get("id")
        if eid not in self._runners:
            runner = ProcessRunner(self._log)
            runner.started.connect(self._schedule_dup_check)
            self._runners[eid] = runner
        return self._runners[eid]

    # ---- duplicate-node watch (the same node started from two places) ----
    def _schedule_dup_check(self, _name):
        for delay in DUP_CHECK_DELAYS_MS:
            QTimer.singleShot(delay, self._run_dup_check)

    def _run_dup_check(self):
        if self._dup_worker is not None and self._dup_worker.isRunning():
            return
        if not any(r.is_active() for r in self._runners.values()):
            return
        self._dup_worker = NodeListWorker()
        self._dup_worker.result.connect(self._on_dup_result)
        self._dup_worker.start()

    def _on_dup_result(self, dups):
        key = tuple(dups) or None
        if key and key != self._last_dups:
            shown = ", ".join(f"{n} (×{c})" for n, c in dups[:6]) + (" …" if len(dups) > 6 else "")
            self._log(f"⚠ Duplicate ROS node names: {shown}")
            self._log("   The same node is probably running twice (two buttons, a terminal, or a "
                      "leftover process). Find them with:  ros2 node list | sort | uniq -d")
        self._last_dups = key

    def _log(self, msg):
        self.log_area.append(msg)

    def _rebuild_buttons(self):
        self._button_widgets.clear()
        self.btn_list.clear()

        if not self.buttons_data:
            self.btn_list.set_hint("No buttons yet. Click '+ Add Button' to get started.")
            return

        for entry in self.buttons_data:
            widget = CommandButton(
                entry,
                runner=self._get_runner(entry),
                on_edit=self.edit_button,
                on_delete=self.delete_button,
                on_map_changed=lambda: save_buttons(self.buttons_data),
                log_fn=self._log,
                is_autoware_running_fn=self._is_autoware_running,
                get_rough_goal_publisher_fn=self._get_rough_goal_publisher,
            )
            self._button_widgets.append(widget)
            self.btn_list.add_widget(widget)

    def add_button(self):
        dlg = AddButtonDialog(self)
        if dlg.exec_() == QDialog.Accepted:
            entry = dlg.get_entry()
            if not entry["name"]:
                QMessageBox.warning(self, "Error", "Name cannot be empty.")
                return
            if entry["type"] == "regular" and not entry.get("command"):
                QMessageBox.warning(self, "Error", "Command cannot be empty.")
                return
            entry["id"] = uuid.uuid4().hex
            self.buttons_data.append(entry)
            save_buttons(self.buttons_data)
            self._rebuild_buttons()

    def edit_button(self, entry):
        idx = next((i for i, b in enumerate(self.buttons_data) if b is entry), None)
        if idx is None:
            return
        dlg = AddButtonDialog(self, entry=entry)
        if dlg.exec_() == QDialog.Accepted:
            new_entry = dlg.get_entry()
            if not new_entry["name"]:
                QMessageBox.warning(self, "Error", "Name cannot be empty.")
                return
            # preserve topics when editing a record_bag
            if new_entry["type"] == "record_bag" and entry.get("type") == "record_bag":
                new_entry["topics"] = entry.get("topics", [])
            new_entry["id"] = entry.get("id") or uuid.uuid4().hex      # keep the running process attached
            self.buttons_data[idx] = new_entry
            save_buttons(self.buttons_data)
            self._rebuild_buttons()

    def delete_button(self, entry):
        runner = self._runners.get(entry.get("id"))
        if runner is not None and runner.is_active():
            QMessageBox.warning(self, "Still running",
                f"'{entry['name']}' is still running. Stop it before deleting the button.")
            return
        reply = QMessageBox.question(
            self, "Delete", f"Are you sure you want to delete '{entry['name']}'?",
            QMessageBox.Yes | QMessageBox.No
        )
        if reply == QMessageBox.Yes:
            self.buttons_data = [b for b in self.buttons_data if b is not entry]
            self._runners.pop(entry.get("id"), None)
            save_buttons(self.buttons_data)
            self._rebuild_buttons()

    def closeEvent(self, event):
        for r in list(self._runners.values()):
            r.shutdown()
        if self._rough_goal_publisher is not None:
            self._rough_goal_publisher.shutdown()
        event.accept()


if __name__ == "__main__":
    UI_SCALE, _args = resolve_ui_scale(sys.argv)
    RESTART_ARGS = _args[1:]
    os.environ["QT_SCALE_FACTOR"] = f"{UI_SCALE:g}"   # must be set before QApplication
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(_args)
    _lock_fd, _other = (None, 0)
    if not os.environ.get("AUTOWARE_GUI_ALLOW_MULTIPLE"):
        _lock_fd, _other = acquire_instance_lock()
        if _lock_fd is None:
            _msg = (f"The Autoware GUI is already running{f' (PID {_other})' if _other else ''}.\n\n"
                    "Close it first: two GUIs can each start the same button and create duplicate nodes.")
            print(_msg, file=sys.stderr)
            QMessageBox.warning(None, "Already running", _msg)
            sys.exit(1)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())
