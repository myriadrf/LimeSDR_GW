#!/usr/bin/env python3
"""Graphical front end for the LiteX target scripts in boards/targets/.

Runs under any Python with PyQt6. The targets themselves always run in the repository's .venv.
"""

import codecs
import json
import os
import platform
import re
import shlex
import signal
import subprocess
import sys
import time

try:
    from PyQt6.QtCore import QProcess, QProcessEnvironment, QSettings, Qt, QTimer
    from PyQt6.QtGui import (
        QColor, QFont, QFontDatabase, QSyntaxHighlighter, QTextCharFormat, QTextCursor, QTextDocument
    )
    from PyQt6.QtWidgets import (
        QApplication, QCheckBox, QComboBox, QFileDialog, QGridLayout, QGroupBox, QHBoxLayout,
        QInputDialog, QLabel, QLineEdit, QMainWindow, QMessageBox, QPlainTextEdit, QPushButton,
        QScrollArea, QSplitter, QTabWidget, QVBoxLayout, QWidget
    )
except ImportError as e:
    sys.exit(f"build_gui.py needs PyQt6 ({e}).\nInstall it for this Python: {sys.executable} -m pip install PyQt6")

IS_WINDOWS  = platform.system() == "Windows"
REPO_DIR    = os.path.dirname(os.path.abspath(__file__))
TARGETS_DIR = os.path.join(REPO_DIR, "boards", "targets")
VENV_DIR    = os.path.join(REPO_DIR, ".venv")
INFO_TOOL   = os.path.join(REPO_DIR, "tools", "target_info.py")

STOP_TIMEOUT_S = 5

# Options -------------------------------------------------------------------------------------------

# Tabs are the targets' own argparse groups, in the order the target defines them.
PROGRAM_GROUP = "Program"  # Shown as the "Program hardware" section instead of a tab.
MISC_TAB      = "Misc"     # Options the target did not put in a group.


def long_flag(option):
    return next((f for f in option["flags"] if f.startswith("--")), option["flags"][0])


def may_program(option):
    """True for an ungrouped option that looks like it programs a device.

    It is still shown in the Misc tab, but running with it asks for the same confirmation.
    """
    return option["group"] is None and re.match(r"--(load|flash)(-|$)", long_flag(option)) is not None


def join_command(argv):
    return subprocess.list2cmdline(argv) if IS_WINDOWS else shlex.join(argv)


class ComboBox(QComboBox):
    """Combo box that ignores the wheel, so scrolling the page cannot change a build option."""

    def wheelEvent(self, event):
        event.ignore()


class OptionRow:
    """Label, editor and help text of one command-line option."""

    def __init__(self, option, on_change):
        self.option  = option
        self.flag    = long_flag(option)
        self.kind    = option["type"]
        self.default = option["default"]
        self.label   = QLabel(self.flag)
        self.help    = QLabel(option["help"] or "")
        self.help.setTextFormat(Qt.TextFormat.PlainText)
        self.help.setWordWrap(True)

        if self.kind in ("flag", "toggle"):
            self.widget = QCheckBox()
            self.widget.toggled.connect(on_change)
        elif option["choices"]:
            self.widget = ComboBox()
            if self.default is None:
                self.widget.addItem("(default)", None)
            for choice in option["choices"]:
                self.widget.addItem(str(choice), str(choice))
            self.widget.currentIndexChanged.connect(on_change)
        else:
            self.widget = QLineEdit()
            if self.default is None:
                self.widget.setPlaceholderText("default")
            self.widget.textChanged.connect(on_change)
        self.widget.setToolTip(option["help"] or "")
        self.reset()

    def default_text(self):
        if self.default is None:
            return ""
        if isinstance(self.default, int) and re.search(r"offset|addr", self.flag):
            return hex(self.default)
        return str(self.default)

    def reset(self):
        if self.kind == "flag":
            self.widget.setChecked(False)
        elif self.kind == "toggle":
            self.widget.setChecked(bool(self.default))
        else:
            self.set_value(self.default_text())

    def value(self):
        if isinstance(self.widget, QCheckBox):
            return self.widget.isChecked()
        if isinstance(self.widget, QComboBox):
            return self.widget.currentData() or ""
        return self.widget.text().strip()

    def set_value(self, value):
        if isinstance(self.widget, QCheckBox):
            self.widget.setChecked(value is True)
        elif isinstance(self.widget, QComboBox):
            index = self.widget.findData(str(value))
            self.widget.setCurrentIndex(max(index, 0))
        else:
            self.widget.setText(str(value))

    def is_default(self):
        value = self.value()
        if self.kind == "flag":
            return not value
        if self.kind == "toggle":
            return value == bool(self.default)
        if isinstance(self.default, int):
            try:
                return not value or int(value, 0) == self.default
            except ValueError:
                return False
        return value == self.default_text()

    def args(self):
        """Command-line arguments for this option. Defaults are left to the target."""
        if self.is_default():
            return []
        value = self.value()
        if self.kind == "flag":
            return [self.flag]
        if self.kind == "toggle":
            return [self.flag if value else next(f for f in self.option["flags"] if f.startswith("--no-"))]
        if self.option["nargs"] is not None:
            return [self.flag, *shlex.split(value)]
        if not value or value.startswith("-"):
            return [f"{self.flag}={value}"]
        return [self.flag, value]


# Output log ----------------------------------------------------------------------------------------


class LogHighlighter(QSyntaxHighlighter):
    RULES = [
        (re.compile(r"\b(critical warning|warning|warn)\b", re.IGNORECASE), "#e5c07b"),
        (re.compile(r"\b(error|fatal|failed|traceback)\b|\w+(Error|Exception):|\*\*\* \[", re.IGNORECASE), "#f48771"),
    ]
    # Summary lines such as "0 errors, 0 critical warnings".
    CLEAN = re.compile(r"\b(0|no) (errors?|critical warnings?|warnings?|failed)\b", re.IGNORECASE)

    def highlightBlock(self, text):
        checked = self.CLEAN.sub("", text)
        color   = None
        for pattern, rule_color in self.RULES:
            if pattern.search(checked):
                color = rule_color
        if color:
            text_format = QTextCharFormat()
            text_format.setForeground(QColor(color))
            self.setFormat(0, len(text), text_format)


class LogView(QPlainTextEdit):
    """Read-only process output. Handles split UTF-8, ANSI colours and carriage-return progress bars."""

    ANSI         = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
    PARTIAL_ANSI = re.compile(r"\x1b(\[[0-?]*[ -/]*)?$")

    def __init__(self):
        super().__init__()
        self.setReadOnly(True)
        self.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        self.setFont(QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont))
        self.setStyleSheet("background-color: #1e1e1e; color: #d4d4d4;")
        self.highlighter = LogHighlighter(self.document())
        self.start_stream()

    def start_stream(self):
        self.decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")
        self.pending = ""
        self.at_cr   = False

    def append_bytes(self, data):
        text = self.pending + self.decoder.decode(data)
        self.pending = ""
        partial = self.PARTIAL_ANSI.search(text)
        if partial:
            self.pending = partial.group()
            text = text[:partial.start()]
        self.append_text(self.ANSI.sub("", text))

    def log(self, message):
        if self.document().lastBlock().text():
            message = "\n" + message
        self.append_text(message + "\n")

    def append_text(self, text):
        bar    = self.verticalScrollBar()
        follow = bar.value() >= bar.maximum() - 1
        cursor = QTextCursor(self.document())
        cursor.movePosition(QTextCursor.MoveOperation.End)
        cursor.beginEditBlock()
        for part in re.findall(r"\r|\n|[^\r\n]+", text):
            if part == "\r":
                self.at_cr = True
                continue
            if self.at_cr and part != "\n":
                # A bare carriage return rewrites the current line.
                cursor.movePosition(
                    QTextCursor.MoveOperation.StartOfBlock, QTextCursor.MoveMode.KeepAnchor)
                cursor.removeSelectedText()
            self.at_cr = False
            cursor.insertText(part)
        cursor.endEditBlock()
        if follow:
            bar.setValue(bar.maximum())

    def find_text(self, text, backward=False):
        if not text:
            return True
        flags = QTextDocument.FindFlag.FindBackward if backward else QTextDocument.FindFlag(0)
        if self.find(text, flags):
            return True
        # Wrap around once.
        start = self.textCursor()
        edge  = QTextCursor.MoveOperation.End if backward else QTextCursor.MoveOperation.Start
        self.moveCursor(edge)
        if self.find(text, flags):
            return True
        self.setTextCursor(start)
        return False


# Main window ---------------------------------------------------------------------------------------


class LiteXBuildGUI(QMainWindow):
    def __init__(self, settings=None):
        super().__init__()
        self.settings     = settings or QSettings("LimeSDR_GW", "build_gui")
        self.target       = None   # Module name whose options are on screen, None if there are none.
        self.rows         = []     # Build options.
        self.program_rows = []     # Options of the target's "Program" group.
        self.exclusive    = {}
        self.job          = None   # Description of the running job.
        self.job_programs = False
        self.job_group    = None   # POSIX process group of the running job.
        self.stop_started = None

        self.setWindowTitle("LiteX Build GUI - LimeSDR_GW")
        self.resize(1100, 850)
        self.init_ui()

        self.process = QProcess(self)
        self.process.setWorkingDirectory(REPO_DIR)
        self.process.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels)
        self.process.setStandardInputFile(QProcess.nullDevice())
        self.process.readyRead.connect(self.on_output)
        self.process.finished.connect(self.on_process_finished)
        self.process.errorOccurred.connect(self.on_process_error)

        self.timer = QTimer(self)
        self.timer.setInterval(500)
        self.timer.timeout.connect(self.on_tick)

        self.scan_targets()

    # User interface.

    def init_ui(self):
        top_bar = QHBoxLayout()
        top_bar.addWidget(QLabel("Target:"))
        self.target_combo = ComboBox()
        self.target_combo.setMinimumWidth(220)
        self.target_combo.currentIndexChanged.connect(self.load_target)
        top_bar.addWidget(self.target_combo)
        self.reset_button = QPushButton("Reset to defaults")
        self.reset_button.clicked.connect(self.reset_options)
        top_bar.addWidget(self.reset_button)
        top_bar.addStretch()
        self.toolchain_button = QPushButton("Toolchain scripts...")
        self.toolchain_button.setToolTip("Environment scripts sourced before running the selected target.")
        self.toolchain_button.clicked.connect(self.edit_toolchain_scripts)
        top_bar.addWidget(self.toolchain_button)
        self.setup_button = QPushButton("Run setup_litex.sh")
        self.setup_button.clicked.connect(self.run_setup)
        top_bar.addWidget(self.setup_button)

        self.tabs = QTabWidget()

        self.program_group  = QGroupBox("Program hardware")
        self.program_layout = QHBoxLayout(self.program_group)

        preview_bar = QHBoxLayout()
        preview_bar.addWidget(QLabel("Build command:"))
        self.preview = QLineEdit()
        self.preview.setReadOnly(True)
        self.preview.setFont(QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont))
        self.preview.setToolTip("Run from the repository root with .venv activated.")
        preview_bar.addWidget(self.preview, 1)
        copy_button = QPushButton("Copy")
        copy_button.clicked.connect(lambda: QApplication.clipboard().setText(self.preview.text()))
        preview_bar.addWidget(copy_button)

        actions = QHBoxLayout()
        self.status = QLabel()
        actions.addWidget(self.status, 1)
        self.prepare_button = QPushButton("Prepare")
        self.prepare_button.setToolTip(
            "Elaborate the SoC, generate headers and compile the firmware. No FPGA synthesis.")
        self.prepare_button.clicked.connect(self.start_prepare)
        self.build_button = QPushButton("Build bitstream")
        self.build_button.setToolTip(
            "Prepare, then run the FPGA toolchain. Overwrites the board's files in bitstream/.")
        self.build_button.clicked.connect(self.start_build)
        self.stop_button = QPushButton("Stop")
        self.stop_button.clicked.connect(self.request_stop)
        for button in (self.prepare_button, self.build_button, self.stop_button):
            button.setMinimumSize(120, 36)
            actions.addWidget(button)

        options = QWidget()
        options_layout = QVBoxLayout(options)
        options_layout.setContentsMargins(0, 0, 0, 0)
        options_layout.addLayout(top_bar)
        options_layout.addWidget(self.tabs, 1)
        options_layout.addWidget(self.program_group)
        options_layout.addLayout(preview_bar)
        options_layout.addLayout(actions)

        log_bar = QHBoxLayout()
        log_bar.addWidget(QLabel("Output log:"))
        log_bar.addStretch()
        self.search = QLineEdit()
        self.search.setPlaceholderText("Find in log")
        self.search.setMaximumWidth(260)
        self.search.textEdited.connect(lambda: self.search.setStyleSheet(""))
        self.search.returnPressed.connect(self.find_in_log)
        log_bar.addWidget(self.search)
        for text, slot in (
            ("Previous", lambda: self.find_in_log(backward=True)),
            ("Next",     self.find_in_log),
            ("Save...",  self.save_log),
        ):
            button = QPushButton(text)
            button.clicked.connect(lambda _checked, slot=slot: slot())
            log_bar.addWidget(button)

        log_panel  = QWidget()
        log_layout = QVBoxLayout(log_panel)
        log_layout.setContentsMargins(0, 0, 0, 0)
        log_layout.addLayout(log_bar)
        self.terminal = LogView()
        log_layout.addWidget(self.terminal, 1)

        splitter = QSplitter(Qt.Orientation.Vertical)
        splitter.addWidget(options)
        splitter.addWidget(log_panel)
        splitter.setChildrenCollapsible(False)
        splitter.setSizes([480, 370])
        self.setCentralWidget(splitter)

    def update_controls(self):
        idle  = self.job is None
        ready = idle and self.target is not None
        self.target_combo.setEnabled(idle)
        self.tabs.setEnabled(idle)
        self.program_group.setEnabled(ready)
        self.reset_button.setEnabled(ready)
        self.prepare_button.setEnabled(ready)
        self.build_button.setEnabled(ready)
        self.stop_button.setEnabled(not idle and self.stop_started is None)
        have_venv = self.venv_python() is not None
        self.setup_button.setEnabled(idle and not have_venv)
        self.setup_button.setToolTip("Virtual environment already exists." if have_venv else "")

    def venv_python(self):
        path = os.path.join(VENV_DIR, *(("Scripts", "python.exe") if IS_WINDOWS else ("bin", "python")))
        return path if os.path.exists(path) else None

    # Targets and options.

    def scan_targets(self):
        targets = []
        if os.path.isdir(TARGETS_DIR):
            targets = sorted(
                f[:-3] for f in os.listdir(TARGETS_DIR) if f.endswith(".py") and f != "__init__.py")
        if not targets:
            self.terminal.log(f"Error: No targets found in {TARGETS_DIR}")
        self.target_combo.blockSignals(True)
        self.target_combo.addItems(targets)
        last = self.target_combo.findText(self.settings.value("last_target", "", str))
        self.target_combo.setCurrentIndex(max(last, 0) if targets else -1)
        self.target_combo.blockSignals(False)
        self.load_target()

    def load_target(self):
        """Show the options of the selected target, or nothing at all if they cannot be read."""
        self.save_options()
        self.clear_options()
        name = self.target_combo.currentText()
        if name:
            self.settings.setValue("last_target", name)
            if self.venv_python() is None:
                self.show_message("Virtual environment not found. Run setup_litex.sh first.")
            else:
                options = self.read_options(name)
                if options is None:
                    self.show_message(f"Could not read the options of {name}. See the output log.")
                else:
                    self.show_options(name, options)
        self.update_preview()
        self.update_controls()

    def read_options(self, name):
        env = dict(os.environ, PYTHONPATH=REPO_DIR, VIRTUAL_ENV=VENV_DIR)
        QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
        try:
            result = subprocess.run(
                [self.venv_python(), INFO_TOOL, os.path.join(TARGETS_DIR, name + ".py")],
                capture_output=True, text=True, env=env, cwd=REPO_DIR, timeout=60, check=False)
        except (OSError, subprocess.TimeoutExpired) as e:
            self.terminal.log(f"Error: Reading the options of {name} failed: {e}")
            return None
        finally:
            QApplication.restoreOverrideCursor()
        if result.returncode == 0:
            try:
                return json.loads(result.stdout)
            except json.JSONDecodeError as e:
                self.terminal.log(f"Error: {os.path.basename(INFO_TOOL)} returned invalid JSON: {e}")
        self.terminal.log(f"Error: Reading the options of {name} failed (exit code {result.returncode}).")
        self.terminal.log(result.stderr.strip())
        return None

    def clear_options(self):
        self.target       = None
        self.rows         = []
        self.program_rows = []
        self.exclusive    = {}
        while self.tabs.count():
            page = self.tabs.widget(0)
            self.tabs.removeTab(0)
            page.deleteLater()
        while self.program_layout.count():
            widget = self.program_layout.takeAt(0).widget()
            if widget:
                widget.hide()
                widget.deleteLater()

    def show_message(self, text):
        label = QLabel(text)
        label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.tabs.addTab(label, "Options")

    def show_options(self, name, options):
        pages = {}
        for option in options:
            flag = long_flag(option)
            if flag == "--build":
                continue  # Chosen with the Prepare and Build buttons.
            row = OptionRow(option, self.update_preview)
            if option["group"] == PROGRAM_GROUP:
                self.program_rows.append(row)
            else:
                self.rows.append(row)
                pages.setdefault(option["group"] or MISC_TAB, []).append(row)
            if option["exclusive_group"] is not None and isinstance(row.widget, QCheckBox):
                self.exclusive.setdefault(option["exclusive_group"], []).append(row)
                row.widget.toggled.connect(lambda on, row=row: self.on_exclusive_toggled(row, on))

        for title in sorted(pages, key=lambda title: title == MISC_TAB):  # Misc goes last.
            self.tabs.addTab(self.create_page(pages[title]), title)
        self.create_program_section()
        self.restore_options(name)
        self.target = name

    def create_page(self, rows):
        content = QWidget()
        grid    = QGridLayout(content)
        grid.setColumnStretch(2, 1)
        grid.setHorizontalSpacing(16)
        for index, row in enumerate(rows):
            if not isinstance(row.widget, QCheckBox):
                row.widget.setMinimumWidth(160)
            for column, widget in enumerate((row.label, row.widget, row.help)):
                grid.addWidget(widget, index, column)
        grid.setRowStretch(len(rows), 1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(content)
        return scroll

    def create_program_section(self):
        for row in self.program_rows:
            if isinstance(row.widget, QCheckBox):
                row.widget.setText(row.flag)
            else:
                self.program_layout.addWidget(row.label)
                row.widget.setMaximumWidth(140)
            self.program_layout.addWidget(row.widget)
        self.build_first = QCheckBox("Build bitstream first")
        self.program_layout.addWidget(self.build_first)
        self.program_layout.addWidget(QWidget(), 1)
        self.program_button = QPushButton("Program...")
        self.program_button.clicked.connect(self.start_program)
        self.program_layout.addWidget(self.program_button)
        self.program_group.setVisible(bool(self.program_rows))

    def on_exclusive_toggled(self, changed, checked):
        if checked:
            for row in self.exclusive[changed.option["exclusive_group"]]:
                if row is not changed:
                    row.widget.setChecked(False)

    def program_switches(self):
        """Options that make a run program the device, such as --load and --flash."""
        return [row for row in self.program_rows if isinstance(row.widget, QCheckBox)] + [
            row for row in self.rows if may_program(row.option)]

    def saved_rows(self):
        # Load/flash selections are never saved: programming has to be chosen every time.
        switches = self.program_switches()
        return [row for row in self.rows + self.program_rows if row not in switches]

    def save_options(self):
        if self.target:
            values = {row.flag: row.value() for row in self.saved_rows() if not row.is_default()}
            self.settings.setValue(f"options/{self.target}", json.dumps(values))

    def restore_options(self, name):
        try:
            values = dict(json.loads(self.settings.value(f"options/{name}", "{}", str)))
        except (TypeError, ValueError):
            values = {}
        restored = []
        for row in self.saved_rows():
            if row.flag in values:
                row.set_value(values[row.flag])
                restored += row.args()
        if restored:
            self.terminal.log(f"Restored options for {name}: {join_command(restored)}")

    def reset_options(self):
        for row in self.rows + self.program_rows:
            row.reset()

    def toolchain_scripts(self):
        try:
            return list(json.loads(self.settings.value(f"toolchain/{self.target_combo.currentText()}", "[]", str)))
        except (TypeError, ValueError):
            return []

    def edit_toolchain_scripts(self):
        name = self.target_combo.currentText()
        text, ok = QInputDialog.getMultiLineText(
            self, "Toolchain scripts",
            f"Environment scripts to source before running {name}, one path per line\n"
            "(for example /opt/Xilinx/Vivado/2022.1/settings64.sh). Saved for this target only.",
            "\n".join(self.toolchain_scripts()))
        if ok:
            scripts = [line.strip() for line in text.splitlines() if line.strip()]
            self.settings.setValue(f"toolchain/{name}", json.dumps(scripts))

    # Commands.

    def target_command(self, build=False, program=False):
        command = ["python3", "-m", f"boards.targets.{self.target_combo.currentText()}"]
        for row in self.rows:
            command += row.args()
        if build:
            command.append("--build")
        if program:
            for row in self.program_rows:
                command += row.args()
        return command

    def update_preview(self):
        for row in self.rows:
            font = QFont(row.label.font())
            font.setBold(not row.is_default())
            row.label.setFont(font)
            row.label.setStyleSheet("" if row.is_default() else "color: palette(link);")
        try:
            self.preview.setText(join_command(self.target_command(build=True)) if self.rows else "")
        except ValueError as e:
            self.preview.setText(f"Invalid option value: {e}")
        self.preview.setCursorPosition(0)

    def start_prepare(self):
        self.start_target("Prepare")

    def start_build(self):
        self.start_target("Build", build=True)

    def start_program(self):
        if not any(row.args() for row in self.program_switches()):
            QMessageBox.information(self, "Nothing selected", "Select at least one load or flash option first.")
            return
        self.start_target("Program", build=self.build_first.isChecked(), program=True)

    def start_target(self, job, build=False, program=False):
        """Run the target, after a confirmation if the command programs the device."""
        try:
            command = join_command(self.target_command(build, program))
        except ValueError as e:
            QMessageBox.critical(self, "Invalid option", str(e))
            return
        selected = [
            row.flag for row in self.program_switches()
            if row.args() and (program or row not in self.program_rows)]
        if not selected or self.confirm_program(selected, command, build):
            self.run_target(job, build, program, programs=bool(selected))

    def confirm_program(self, selected, command, build):
        box = QMessageBox(self)
        box.setIcon(QMessageBox.Icon.Warning)
        box.setWindowTitle("Program hardware")
        box.setTextFormat(Qt.TextFormat.PlainText)
        box.setText(f"Program the connected {self.target} board with {', '.join(selected)}?")
        box.setInformativeText(
            f"{'A new bitstream is built first.' if build else 'The existing bitstream files are used.'}\n"
            f"Check that the connected board matches the target.\n\n{command}")
        accept = box.addButton("Program", QMessageBox.ButtonRole.AcceptRole)
        box.setDefaultButton(box.addButton(QMessageBox.StandardButton.Cancel))
        box.exec()
        return box.clickedButton() is accept

    def run_target(self, job, build, program, programs):
        command = self.target_command(build, program)
        scripts = [os.path.expanduser(os.path.expandvars(s)) for s in self.toolchain_scripts()]
        missing = [s for s in scripts if not os.path.isfile(s)]
        if missing:
            QMessageBox.critical(self, "Toolchain script not found", "\n".join(missing))
            return
        self.save_options()

        env = QProcessEnvironment.systemEnvironment()
        env.insert("PYTHONPATH", REPO_DIR)
        env.insert("PYTHONUNBUFFERED", "1")

        shown   = join_command(command)
        # Toolchain scripts may put another python3 in front of the one from .venv.
        command = [self.venv_python(), *command[1:]]
        if IS_WINDOWS:
            scripts = [os.path.join(VENV_DIR, "Scripts", "activate.bat"), *scripts]
            steps   = [f'call "{s}"' for s in scripts]
        else:
            scripts = [os.path.join(VENV_DIR, "bin", "activate"), *scripts]
            steps   = [f"source {shlex.quote(s)}" for s in scripts]
        self.start_job(f"{job} {self.target}", shown, " && ".join([*steps, join_command(command)]), env, programs)

        # Require a new selection before programming again.
        for row in self.program_switches():
            row.reset()

    def run_setup(self):
        self.start_job(
            "Setup", "./setup_litex.sh --install", "./setup_litex.sh --install",
            QProcessEnvironment.systemEnvironment(), shell="bash")

    # Process handling.

    def start_job(self, name, shown, shell_command, env, programs=False, shell=None):
        self.terminal.clear()
        self.terminal.start_stream()
        self.terminal.log(f"Executing: {shown}")
        self.job          = name
        self.job_programs = programs
        self.job_group    = None
        self.stop_started = None
        self.job_started  = time.monotonic()
        self.update_controls()
        self.timer.start()
        self.on_tick()

        self.process.setProcessEnvironment(env)
        if IS_WINDOWS and shell is None:
            self.process.setProgram("cmd")
            self.process.setNativeArguments(f'/s /c "{shell_command}"')
            self.process.start()
        elif IS_WINDOWS:
            self.process.start(shell, ["-c", shell_command])
        else:
            # A session of its own lets Stop reach everything the job starts, FPGA tools included.
            launcher = "import os, sys; os.setsid(); os.execvp(sys.argv[1], sys.argv[1:])"
            self.process.start(sys.executable, ["-c", launcher, "bash", "-c", shell_command])
            if self.process.waitForStarted():
                self.job_group = self.process.processId()

    def signal_group(self, number):
        """Signal every process of the job. Returns False if none is left."""
        if self.job_group is None:
            return False
        try:
            os.killpg(self.job_group, number)
        except ProcessLookupError:
            # Until the launcher has called setsid() there is no group, only the process itself.
            if self.process.state() == QProcess.ProcessState.NotRunning:
                return False
            if number:
                os.kill(self.job_group, number)
        except PermissionError:
            pass  # Something in the group runs as another user, for example through sudo.
        return True

    def request_stop(self):
        if self.job_programs and QMessageBox.warning(
            self, "Stop programming",
            "Interrupting a flash write can leave the board without a valid image. Stop anyway?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        ) != QMessageBox.StandardButton.Yes:
            return
        self.stop_job()

    def stop_job(self):
        if self.job is None or self.stop_started is not None:
            return
        self.terminal.log("Stopping...")
        self.stop_started = time.monotonic()
        self.update_controls()
        if IS_WINDOWS:
            subprocess.run(["taskkill", "/T", "/F", "/PID", str(self.process.processId())],
                capture_output=True, check=False)
        else:
            self.signal_group(signal.SIGTERM)

    def on_tick(self):
        if self.job is None:
            return
        elapsed = self.elapsed()
        self.status.setText(f"{'Stopping' if self.stop_started else 'Running'}: {self.job} ({elapsed})")
        if self.stop_started is None:
            return
        # The shell can exit before the tools it started, so wait for the whole group.
        running  = self.process.state() != QProcess.ProcessState.NotRunning
        waited   = time.monotonic() - self.stop_started
        if not IS_WINDOWS:
            running = self.signal_group(0) or running
            if running and waited > STOP_TIMEOUT_S:
                self.signal_group(signal.SIGKILL)
        if not running:
            self.finish_job("Stopped")
        elif waited > 2 * STOP_TIMEOUT_S and self.process.state() == QProcess.ProcessState.NotRunning:
            self.finish_job(f"Stopped, but some processes of group {self.job_group} are still running")

    def elapsed(self):
        seconds = int(time.monotonic() - self.job_started)
        return f"{seconds // 3600:02}:{seconds // 60 % 60:02}:{seconds % 60:02}"

    def on_output(self):
        self.terminal.append_bytes(self.process.readAll().data())

    def on_process_finished(self, exit_code, exit_status):
        self.on_output()
        if self.job is None or self.stop_started is not None:
            return  # on_tick() finishes stopped jobs.
        if exit_status == QProcess.ExitStatus.CrashExit:
            self.finish_job("Terminated unexpectedly")
        elif exit_code:
            self.finish_job(f"Failed with exit code {exit_code}")
        else:
            self.finish_job("Finished with exit code 0")

    def on_process_error(self, error):
        if error == QProcess.ProcessError.FailedToStart and self.job is not None:
            self.finish_job(f"Could not start: {self.process.errorString()}")

    def finish_job(self, result):
        self.timer.stop()
        message = f"{self.job}: {result} ({self.elapsed()})"
        self.terminal.log(message)
        self.status.setText(message)
        self.job          = None
        self.job_group    = None
        self.stop_started = None
        if self.target is None and self.venv_python():
            self.load_target()  # Setup has just created the virtual environment.
        self.update_controls()

    # Log actions.

    def find_in_log(self, backward=False):
        found = self.terminal.find_text(self.search.text(), backward)
        self.search.setStyleSheet("" if found else "background-color: #f4c7c3; color: black;")

    def save_log(self):
        name    = f"{self.target_combo.currentText() or 'build'}_{time.strftime('%Y%m%d_%H%M%S')}.log"
        path, _ = QFileDialog.getSaveFileName(self, "Save log", os.path.join(REPO_DIR, "build", name))
        if path:
            try:
                with open(path, "w", encoding="utf-8") as f:
                    f.write(self.terminal.toPlainText())
            except OSError as e:
                QMessageBox.critical(self, "Save log", str(e))

    def closeEvent(self, event):
        if self.job is not None:
            text = f"{self.job} is still running. Stop it and close?"
            if self.job_programs:
                text += "\n\nInterrupting a flash write can leave the board without a valid image."
            answer = QMessageBox.warning(
                self, "Job running", text,
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No)
            if answer != QMessageBox.StandardButton.Yes:
                event.ignore()
                return
            self.stop_job()
            while self.job is not None:
                QApplication.processEvents()
                time.sleep(0.02)
        self.save_options()
        event.accept()


def main():
    app    = QApplication(sys.argv)
    window = LiteXBuildGUI()
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
