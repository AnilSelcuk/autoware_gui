#!/usr/bin/env python3
import sys
import json
import subprocess
import os
import shlex
import signal
from datetime import datetime
from pathlib import Path

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QDialog, QLabel, QLineEdit, QTextEdit, QScrollArea,
    QFrame, QMessageBox, QSizePolicy, QComboBox, QStackedWidget,
    QListWidget, QListWidgetItem, QAbstractItemView, QProgressDialog,
    QFileDialog
)
from PyQt5.QtCore import Qt, QPoint, QThread, pyqtSignal
from PyQt5.QtGui import QFont, QCursor

from map_picker_dialog import MapPickerDialog
from rough_goal_publisher import RoughGoalPublisher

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
            return json.load(f)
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
# Command button row
# ---------------------------------------------------------------------------

class CommandButton(QFrame):
    def __init__(self, entry, on_edit, on_delete, on_map_changed, log_fn,
                 is_autoware_running_fn, get_rough_goal_publisher_fn=None):
        super().__init__()
        self._entry               = entry
        self._process             = None
        self._log                 = log_fn
        self._on_map_changed      = on_map_changed
        self._is_autoware_running = is_autoware_running_fn
        self._get_publisher       = get_rough_goal_publisher_fn

        btn_type = entry.get("type", "regular")
        self._idle_style = IDLE_STYLES.get(btn_type, STYLE_IDLE_REGULAR)
        accent           = ACCENT_COLORS.get(btn_type, "#444")

        self.setFrameShape(QFrame.StyledPanel)
        self.setObjectName("card")
        self.setStyleSheet(
            f"QFrame#card{{border:1px solid #3a3a3a;border-left:4px solid {accent};"
            f"border-radius:10px;background:#262626;padding:2px;}}"
        )

        outer = QVBoxLayout(self)
        outer.setContentsMargins(10, 10, 12, 10)
        outer.setSpacing(8)

        if btn_type == "record_bag":
            self._build_record_bag_ui(outer, on_edit, on_delete)
        elif btn_type == "rough_goal":
            self._build_rough_goal_ui(outer, on_edit, on_delete)
        else:
            self._build_standard_ui(outer, btn_type, on_edit, on_delete)

    # ---- shared helpers ----
    def _make_badge(self, btn_type):
        accent = ACCENT_COLORS.get(btn_type, "#444")
        badge = QLabel(TYPE_ICONS.get(btn_type, "⚙"))
        badge.setFixedSize(40, 40)
        badge.setAlignment(Qt.AlignCenter)
        badge.setStyleSheet(f"QLabel{{background:{accent};color:white;border-radius:20px;font-size:17px;}}")
        return badge

    def _make_chip(self, text):
        chip = QLabel(text)
        chip.setStyleSheet("QLabel{background:#3a3a3a;color:#ccc;font-size:10px;border-radius:9px;padding:3px 10px;}")
        return chip

    def _make_icon_btn(self, icon, tip, slot):
        b = QPushButton(icon)
        b.setFixedSize(26, 26)
        b.setToolTip(tip)
        b.setStyleSheet("QPushButton{background:#3a3a3a;color:#ccc;border:none;border-radius:13px;font-size:10px;}QPushButton:hover{background:#555;}")
        b.clicked.connect(slot)
        return b

    def _make_title(self, btn_type):
        box = QVBoxLayout(); box.setSpacing(0)
        name = QLabel(self._entry["name"])
        name.setFont(QFont("Sans", 11, QFont.Bold))
        name.setStyleSheet("color:#f0f0f0;")
        box.addWidget(name)
        sub = QLabel(TYPE_LABELS.get(btn_type, "LAUNCH"))
        sub.setStyleSheet(f"color:{ACCENT_COLORS.get(btn_type, '#888')};font-size:9px;font-weight:600;letter-spacing:1px;")
        box.addWidget(sub)
        return box

    def _chip_row(self, outer):
        row = QHBoxLayout(); row.setSpacing(6)
        row.addSpacing(50)
        outer.addLayout(row)
        return row

    # ---- standard (regular / planning_sim / autoware) ----
    def _build_standard_ui(self, outer, btn_type, on_edit, on_delete):
        entry = self._entry
        top_row = QHBoxLayout(); top_row.setSpacing(10)
        self.handle = DragHandle()
        top_row.addWidget(self.handle)
        top_row.addWidget(self._make_badge(btn_type))
        top_row.addLayout(self._make_title(btn_type))
        top_row.addStretch()

        self.run_btn = QPushButton("▶  Run")
        self.run_btn.setFixedHeight(32)
        self.run_btn.setMinimumWidth(90)
        self.run_btn.setStyleSheet(self._idle_style)
        self.run_btn.clicked.connect(self._toggle)
        top_row.addWidget(self.run_btn)
        self._add_edit_delete(top_row, on_edit, on_delete)
        outer.addLayout(top_row)

        if btn_type == "regular":
            row = self._chip_row(outer)
            ws = entry.get("workspace", "")
            self.ws_label = self._make_chip(f"🗀 {ws if ws else 'no workspace set'}")
            row.addWidget(self.ws_label)
            row.addWidget(self._make_icon_btn("✎", "Change Workspace", self._change_workspace))
            row.addStretch()

        if btn_type in ("planning_sim", "autoware"):
            row = self._chip_row(outer)
            self.map_label = self._make_chip(f"🗺 {entry.get('map_folder', '—')}")
            row.addWidget(self.map_label)
            row.addWidget(self._make_icon_btn("✎", "Change Map", self._change_map))
            row.addStretch()

    # ---- rough goal map picker ----
    def _build_rough_goal_ui(self, outer, on_edit, on_delete):
        entry = self._entry
        top_row = QHBoxLayout(); top_row.setSpacing(10)
        self.handle = DragHandle()
        top_row.addWidget(self.handle)
        top_row.addWidget(self._make_badge("rough_goal"))
        top_row.addLayout(self._make_title("rough_goal"))
        top_row.addStretch()

        self.open_map_btn = QPushButton("🗺  Open Map")
        self.open_map_btn.setFixedHeight(32)
        self.open_map_btn.setMinimumWidth(110)
        self.open_map_btn.setStyleSheet(STYLE_ROUGH_GOAL_BTN)
        self.open_map_btn.clicked.connect(self._open_rough_goal_map)
        top_row.addWidget(self.open_map_btn)
        self._add_edit_delete(top_row, on_edit, on_delete)
        outer.addLayout(top_row)

        row = self._chip_row(outer)
        self.map_label = self._make_chip(f"🗺 {entry.get('map_folder', '—')}")
        row.addWidget(self.map_label)
        row.addWidget(self._make_icon_btn("✎", "Change Map", self._change_map))
        row.addStretch()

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

    # ---- record bag ----
    def _build_record_bag_ui(self, outer, on_edit, on_delete):
        entry = self._entry
        top_row = QHBoxLayout(); top_row.setSpacing(10)
        self.handle = DragHandle()
        top_row.addWidget(self.handle)
        top_row.addWidget(self._make_badge("record_bag"))
        top_row.addLayout(self._make_title("record_bag"))
        top_row.addStretch()
        self._add_edit_delete(top_row, on_edit, on_delete)
        outer.addLayout(top_row)

        row = self._chip_row(outer)
        self.path_label = self._make_chip(f"🗀 {entry.get('bag_path', 'no path set')}")
        row.addWidget(self.path_label)
        row.addWidget(self._make_icon_btn("✎", "Change Path", self._change_bag_path))
        self.bag_name_label = self._make_chip(f"🏷 {entry.get('bag_name', '') or 'no name set'}")
        row.addWidget(self.bag_name_label)
        row.addWidget(self._make_icon_btn("✎", "Change Name", self._change_bag_name))
        self.topic_label = self._make_chip(self._topic_summary(entry.get("topics", [])))
        row.addWidget(self.topic_label)
        row.addWidget(self._make_icon_btn("☰", "Topic Selection", self._select_topics))
        row.addStretch()

        ctrl = QHBoxLayout(); ctrl.setSpacing(10)
        ctrl.addSpacing(50)
        self.rec_dot = QLabel("⏺")
        self.rec_dot.setFixedSize(28, 28)
        self.rec_dot.setAlignment(Qt.AlignCenter)
        self.rec_dot.setStyleSheet("QLabel{background:#3a3a3a;color:#888;border-radius:14px;font-size:13px;}")
        ctrl.addWidget(self.rec_dot)
        self.rec_status = QLabel("Idle")
        self.rec_status.setStyleSheet("color:#999;font-size:10px;")
        ctrl.addWidget(self.rec_status)
        ctrl.addStretch()

        self.start_btn = QPushButton("●  Start Recording")
        self.start_btn.setFixedHeight(32)
        self.start_btn.setStyleSheet("QPushButton{background:#2a7a2a;color:white;border:none;border-radius:16px;padding:0 18px;font-weight:600;font-size:10px;}QPushButton:hover{background:#3a9a3a;}QPushButton:disabled{background:#333;color:#666;}")
        self.start_btn.clicked.connect(self._start)
        ctrl.addWidget(self.start_btn)
        self.stop_btn = QPushButton("■  Stop")
        self.stop_btn.setFixedHeight(32)
        self.stop_btn.setEnabled(False)
        self.stop_btn.setStyleSheet("QPushButton{background:#933;color:white;border:none;border-radius:16px;padding:0 18px;font-weight:600;font-size:10px;}QPushButton:hover{background:#b44;}QPushButton:disabled{background:#333;color:#666;}")
        self.stop_btn.clicked.connect(self._stop)
        ctrl.addWidget(self.stop_btn)
        outer.addLayout(ctrl)

    def _topic_summary(self, topics):
        if not topics:
            return "Topics:  all  (no filter)"
        return f"Topics:  {len(topics)} selected"

    def _add_edit_delete(self, row, on_edit, on_delete):
        for icon, tip, slot, bg, hov in [
            ("✏", "Edit",   lambda: on_edit(self._entry),   "#555", "#777"),
            ("✕", "Delete", lambda: on_delete(self._entry), "#933", "#b44"),
        ]:
            b = QPushButton(icon)
            b.setFixedSize(32, 36)
            b.setToolTip(tip)
            b.setStyleSheet(f"QPushButton{{background:{bg};color:white;border:none;border-radius:4px;}}QPushButton:hover{{background:{hov};}}")
            b.clicked.connect(slot)
            row.addWidget(b)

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

    # ---- process control (standard) ----
    def _is_running(self):
        return self._process is not None and self._process.poll() is None

    def _toggle(self):
        self._stop() if self._is_running() else self._start()

    def _start(self):
        btn_type = self._entry.get("type")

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
            topics = self._entry.get("topics", [])
            cmd = build_bag_command(bag_path, bag_name, topics)
        elif btn_type == "regular":
            ws  = self._entry.get("workspace", "").strip()
            raw = self._entry["command"]
            if ws:
                cmd = f"cd {ws} && source install/setup.bash && {raw}"
            else:
                cmd = raw
        else:
            cmd = self._entry["command"]

        self._log(f"\n$ {cmd}")
        try:
            self._process = subprocess.Popen(
                ["bash", "-c", cmd],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                preexec_fn=os.setsid
            )
            name = self._entry["name"]
            self._log(f"✓ '{name}' started (PID {self._process.pid})")

            if btn_type == "record_bag":
                self.start_btn.setEnabled(False)
                self.stop_btn.setEnabled(True)
            else:
                self.run_btn.setText("■  Stop")
                self.run_btn.setStyleSheet(STYLE_RUNNING)
        except Exception as e:
            self._log(f"✗ Error: {e}")

    def _stop(self):
        try:
            os.killpg(os.getpgid(self._process.pid), signal.SIGTERM)
            self._process = None
            name = self._entry["name"]
            self._log(f"■ '{name}' stopped")

            if self._entry.get("type") == "record_bag":
                self.start_btn.setEnabled(True)
                self.stop_btn.setEnabled(False)
            else:
                self.run_btn.setText("▶  Run")
                self.run_btn.setStyleSheet(self._idle_style)
        except Exception as e:
            self._log(f"✗ Error stopping: {e}")

    def force_stop(self):
        if self._is_running():
            self._stop()


# ---------------------------------------------------------------------------
# Draggable button list
# ---------------------------------------------------------------------------

class ButtonList(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self._layout = QVBoxLayout(self)
        self._layout.setAlignment(Qt.AlignTop)
        self._layout.setSpacing(8)
        self._layout.setContentsMargins(0, 0, 0, 0)
        self._drag_widget = None

    def add_widget(self, w):
        w.handle.installEventFilter(self)
        self._layout.addWidget(w)

    def clear(self):
        while self._layout.count():
            item = self._layout.takeAt(0)
            if item.widget():
                item.widget().deleteLater()

    def widget_at_index(self, idx):
        item = self._layout.itemAt(idx)
        return item.widget() if item else None

    def index_of(self, w):
        for i in range(self._layout.count()):
            if self._layout.itemAt(i).widget() is w:
                return i
        return -1

    def count(self):
        return self._layout.count()

    def eventFilter(self, obj, event):
        from PyQt5.QtCore import QEvent
        if event.type() == QEvent.MouseButtonPress and event.button() == Qt.LeftButton:
            btn = obj.parent()
            while btn and not isinstance(btn, CommandButton):
                btn = btn.parent()
            if btn:
                self._drag_widget = btn
                return True
        elif event.type() == QEvent.MouseMove and self._drag_widget:
            self._reorder_to(self.mapFromGlobal(event.globalPos()).y())
            return True
        elif event.type() == QEvent.MouseButtonRelease and self._drag_widget:
            self._drag_widget = None
            return True
        return super().eventFilter(obj, event)

    def _reorder_to(self, y):
        target_idx = 0
        for i in range(self._layout.count()):
            w = self._layout.itemAt(i).widget()
            if w is self._drag_widget:
                continue
            if y > w.geometry().center().y():
                target_idx = i + 1
            else:
                break
        cur_idx = self.index_of(self._drag_widget)
        if cur_idx == target_idx or cur_idx == target_idx - 1:
            return
        self._layout.removeWidget(self._drag_widget)
        insert_at = target_idx if target_idx <= cur_idx else target_idx - 1
        self._layout.insertWidget(insert_at, self._drag_widget)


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
        self.btn_list = ButtonList()
        self.btn_list.mouseReleaseEvent = self._on_drag_end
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
        for w in self._button_widgets:
            w.force_stop()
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

    def _on_drag_end(self, event):
        new_order = []
        for i in range(self.btn_list.count()):
            w = self.btn_list.widget_at_index(i)
            if isinstance(w, CommandButton):
                new_order.append(w._entry)
        self.buttons_data = new_order
        save_buttons(self.buttons_data)

    def _log(self, msg):
        self.log_area.append(msg)

    def _rebuild_buttons(self):
        self._button_widgets.clear()
        self.btn_list.clear()

        if not self.buttons_data:
            hint = QLabel("No buttons yet. Click '+ Add Button' to get started.")
            hint.setAlignment(Qt.AlignCenter)
            hint.setStyleSheet("color:#666; font-size:12px;")
            self.btn_list._layout.addWidget(hint)
            return

        for entry in self.buttons_data:
            widget = CommandButton(
                entry,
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
            self.buttons_data[idx] = new_entry
            save_buttons(self.buttons_data)
            self._rebuild_buttons()

    def delete_button(self, entry):
        reply = QMessageBox.question(
            self, "Delete", f"Are you sure you want to delete '{entry['name']}'?",
            QMessageBox.Yes | QMessageBox.No
        )
        if reply == QMessageBox.Yes:
            self.buttons_data = [b for b in self.buttons_data if b is not entry]
            save_buttons(self.buttons_data)
            self._rebuild_buttons()

    def closeEvent(self, event):
        for w in self._button_widgets:
            w.force_stop()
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
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())
