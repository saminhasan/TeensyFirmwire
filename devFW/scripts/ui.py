import threading
import logging
import numpy as np
import customtkinter as ctk
from tkinter import filedialog

WIDTH, HEIGHT = 1080, 700
NCOLS = 8

INPUTS = {
    "JOG_STEP_SIZE": {"lo": 0.0, "hi": 60.0,   "default": 0.0,  "unit": "deg"},
    "THETA":         {"lo": -60.0, "hi": 60.0, "default": 0.0,  "unit": "deg"},
    "Kp":            {"lo": 0.0, "hi": 1000.0, "default": 10.0, "unit": "1/s"},
    "Kd":            {"lo": 0.0, "hi": 100.0,  "default": 1.0,  "unit": ""},
    "Kv":            {"lo": 0.0, "hi": 1000.0, "default": 0.0,  "unit": ""},
    "Fc":            {"lo": 0.0, "hi": 2000.0, "default": 50.0, "unit": "Hz"},
    "CONTROLLER":    {"lo": 1.0, "hi": 3.0,    "default": 1.0,  "unit": "type"},
    "CAL_LEVEL":     {"lo": 0.0, "hi": 6.0,    "default": 0.0,  "unit": "stage"},
}

INPUT_COLUMNS = (
    ("JOG_STEP_SIZE", "JOG STEP", "jog_step"),
    ("THETA", "THETA", "theta"),
    ("Kp", "Kp", "Kp"),
    ("Kd", "Kd", "Kd"),
    ("Kv", "Kv", "Kv"),
    ("Fc", "Fc", "Fc"),
    ("CONTROLLER", "CTRL TYPE", "controller"),
    ("CAL_LEVEL", "CAL LEVEL", "calibration_level"),
)
INPUT_LABELS = {name: label for name, label, _ in INPUT_COLUMNS}
INPUT_NAMES_BY_LABEL = {label: name for name, label, _ in INPUT_COLUMNS}
INPUT_TARGETS = {name: target for name, _, target in INPUT_COLUMNS}
INPUT_MENU_VALUES = [label for _, label, _ in INPUT_COLUMNS]

UPLOAD_DIR = None

log = logging.getLogger(__name__)


def parse_float(name: str, raw) -> float | None:
    limits = INPUTS[name]

    try:
        v = float(str(raw).strip())
    except Exception:
        return

    if not np.isfinite(v):
        return

    if not limits["lo"] <= v <= limits["hi"]:
        return

    return float(v)


class App(ctk.CTk):
    def __init__(self, pipe=None) -> None:
        super().__init__()
        self.pipe = pipe

        self.running = True
        self.input_values = {k: float(v["default"]) for k, v in INPUTS.items()}
        self.selected_input = INPUT_COLUMNS[0][0]

        self.font = ctk.CTkFont(family="Consolas", size=16, weight="bold")
        self.label_font = ctk.CTkFont(family="Consolas", size=15, weight="bold")

        self.create_widgets()

        self.protocol("WM_DELETE_WINDOW", self.on_closing)

        if self.pipe is not None:
            threading.Thread(target=self._pipe_listener, daemon=True).start()

    def add(self, widget, **grid):
        widget.grid(**grid)
        return widget

    def button(self, parent, text, command, **kw):
        opts = {
            "font": self.font,
            "corner_radius": 6,
        }
        opts.update(kw)

        return ctk.CTkButton(
            parent,
            text=text,
            command=lambda: self._button_command(command),
            **opts,
        )

    def _button_command(self, command) -> None:
        command()
        self.unfocus()

    def entry(self, parent, placeholder_text, **kw):
        e = ctk.CTkEntry(
            parent,
            placeholder_text=placeholder_text,
            font=self.font,
            justify="center",
            corner_radius=6,
            **kw,
        )
        e.bind("<Escape>", self.unfocus)
        return e

    def label(self, parent, text, font=None, **kw):
        return ctk.CTkLabel(parent, text=text, font=font or self.label_font, **kw)

    def section(self, parent, row: int, column: int, columnspan: int = 1):
        frame = self.add(
            ctk.CTkFrame(parent, corner_radius=8),
            row=row,
            column=column,
            columnspan=columnspan,
            padx=6,
            pady=6,
            sticky="nsew",
        )
        frame.grid_columnconfigure(0, weight=1)
        return frame

    def unfocus(self, _event=None):
        self.focus_set()
        return "break"

    def emit(self, event: str, value=None) -> None:
        msg = {"event": event, "value": value}

        if self.pipe is not None:
            try:
                self.pipe.send(msg)
            except (BrokenPipeError, EOFError, OSError):
                log.warning("robot pipe closed while sending %s", msg)
        else:
            log.debug("ui event: %s", msg)

    def do(self, command: str) -> None:
        if command == "stop":
            self.player.set(None)
        self.emit("cmd", command)

    def _pipe_listener(self) -> None:
        assert self.pipe is not None
        try:
            while True:
                msg = self.pipe.recv()
                self.after(0, self._handle_server_msg, msg)
        except (EOFError, OSError):
            pass

    def _handle_server_msg(self, msg: dict) -> None:
        match msg:
            case {"PORTS": ports}:
                self.update_port_list(ports)

            case {"PACKET": _}:
                pass   # TODO: telemetry display
            case _:
                log.debug("server message: %s", msg)

    def restore_entry(self, name: str) -> None:
        self.input_entry.delete(0, "end")
        self.input_entry.configure(placeholder_text=f"{self.input_values[name]:g}")

    def set_entry_value(self, name: str, value: float) -> None:
        self.input_values[name] = value

        if name == self.selected_input:
            self.input_entry.delete(0, "end")
            self.input_entry.configure(placeholder_text=f"{value:g}")

    def commit_values(self, *names: str) -> dict[str, float] | None:
        if len(names) > 1:
            return {name: self.input_values[name] for name in names}

        values = {}

        for name in names:
            raw = self.input_entry.get().strip() or self.input_values[name]

            v = parse_float(name, raw)
            if v is None:
                for n in names:
                    self.restore_entry(n)

                self.focus_set()
                return

            values[name] = v

        for name, value in values.items():
            self.set_entry_value(name, value)

        self.focus_set()
        return values

    def get_input(self, name: str) -> None:
        self.emit("get", INPUT_TARGETS[name])

    def set_input(self, name: str) -> None:
        values = self.commit_values(name)

        if values is None:
            return

        self.emit("set", {"name": INPUT_TARGETS[name], "value": values[name]})

    def select_input(self, label: str) -> None:
        self.selected_input = INPUT_NAMES_BY_LABEL[label]
        self.restore_entry(self.selected_input)
        self.update_selected_input_state()

    def get_selected_input(self) -> None:
        self.get_input(self.selected_input)

    def set_selected_input(self, _event=None):
        self.set_input(self.selected_input)
        return "break"

    def update_selected_input_state(self) -> None:
        limits = INPUTS[self.selected_input]
        unit = limits["unit"]
        info = f"{limits['lo']:g} .. {limits['hi']:g}"

        if unit:
            info = f"{info} {unit}"

        self.input_info.configure(text=info)
        self.get_input_button.configure(state="normal" if limits.get("get", True) else "disabled")

    def update_port_list(self, ports: list[str]) -> None:
        if ports:
            current = self.port_list.get()
            selected = current if current in ports else ports[0]

            self.port_list.configure(values=ports, state="normal")
            self.port_list.set(selected)
            self.connect_button.configure(state="normal")
            self.emit("set", {"name": "port", "value": selected})
        else:
            self.port_list.configure(values=[""], state="disabled")
            self.port_list.set("")
            self.connect_button.configure(state="disabled")

    def upload_file(self):
        path = filedialog.askopenfilename(
            parent=self,
            title="Select upload file",
            initialdir=UPLOAD_DIR,
            filetypes=[
                ("Trajectory Files", "*.csv *.txt *.tsv *.npy *.npz *.xlsx *.xls *.xlsm *.mat"),
                ("Text Tables", "*.csv *.txt *.tsv"),
                ("NumPy", "*.npy *.npz"),
                ("Excel", "*.xlsx *.xls *.xlsm"),
                ("MATLAB", "*.mat"),
                ("All Files", "*.*"),
            ],
        )

        if path:
            self.emit("upload", path)

    def create_widgets(self):
        self.title("Hexapod Controller")
        self.geometry(f"{WIDTH}x{HEIGHT}")
        self.minsize(WIDTH, HEIGHT)
        self.resizable(True, True)

        self.grid_columnconfigure(0, weight=1)
        self.grid_rowconfigure(0, weight=1)

        self.main = self.add(
            ctk.CTkFrame(self, fg_color="transparent"),
            row=0,
            column=0,
            sticky="nsew",
        )

        for c in range(NCOLS):
            self.main.grid_columnconfigure(c, weight=1, uniform="main_cols")

        self.main.grid_rowconfigure(0, weight=0)
        self.main.grid_rowconfigure(1, weight=1)

        # Connection stays global (needed regardless of tab); everything else
        # splits into Operation (commands/motion) and Config (params/gains).
        self.create_connection_row()

        self.tabs = self.add(
            ctk.CTkTabview(self.main, corner_radius=8),
            row=1,
            column=0,
            columnspan=NCOLS,
            padx=6,
            pady=6,
            sticky="nsew",
        )

        op_tab = self.tabs.add("Operation")
        config_tab = self.tabs.add("Config")

        for c in range(NCOLS):
            op_tab.grid_columnconfigure(c, weight=1, uniform="op_cols")
            config_tab.grid_columnconfigure(c, weight=1, uniform="config_cols")

        op_tab.grid_rowconfigure(0, weight=2)
        op_tab.grid_rowconfigure(1, weight=3)
        config_tab.grid_rowconfigure(0, weight=0)

        self.create_command_section(op_tab)
        self.create_motion_section(op_tab)
        self.create_input_section(config_tab)

    def create_connection_row(self) -> None:
        self.port_list = self.add(
            ctk.CTkOptionMenu(
                self.main,
                values=[""],
                command=lambda p: self.emit("set", {"name": "port", "value": p}),
                font=self.font,
                dropdown_font=self.font,
                state="disabled",
            ),
            row=0,
            column=0,
            columnspan=4,
            padx=6,
            pady=(16, 6),
            sticky="ew",
        )

        self.connect_button = self.add(
            self.button(
                self.main,
                "CONNECT",
                lambda: self.do("connect"),
                state="disabled",
            ),
            row=0,
            column=4,
            columnspan=2,
            padx=6,
            pady=(16, 6),
            sticky="nsew",
        )

        self.add(
            self.button(
                self.main,
                "DISCONNECT",
                lambda: self.do("disconnect"),
            ),
            row=0,
            column=6,
            columnspan=2,
            padx=6,
            pady=(16, 6),
            sticky="nsew",
        )

    def create_command_section(self, parent) -> None:
        cmd = self.section(parent, 0, 0, NCOLS)

        for c in range(4):
            cmd.grid_columnconfigure(c, weight=1, uniform="command_groups")
        cmd.grid_rowconfigure(1, weight=1)

        groups = [
            (
                "Power",
                [
                    ("ENABLE", lambda: self.do("enable")),
                    ("DISABLE", lambda: self.do("disable")),
                ],
            ),
            (
                "Setup",
                [
                    ("CALIBRATE", lambda: self.do("calibrate")),
                    ("PARK", lambda: self.do("park")),
                ],
            ),
            (
                "Trajectory",
                [
                    ("UPLOAD", self.upload_file),
                    ("STAGE", lambda: self.do("stage")),
                ],
            ),
            (
                "Manual Jog",
                [
                    ("JOG DN", lambda: self.do("jog_down")),
                    ("JOG UP", lambda: self.do("jog_up")),
                ],
            ),
        ]

        for col, (title, buttons) in enumerate(groups):
            self.make_command_group(cmd, col, title, buttons)

    def make_command_group(self, parent, col: int, title: str, buttons) -> None:
        group = self.add(
            ctk.CTkFrame(parent, fg_color="transparent"),
            row=1,
            column=col,
            padx=6,
            pady=(2, 12),
            sticky="nsew",
        )
        group.grid_columnconfigure(0, weight=1)

        self.add(
            self.label(group, title, font=self.label_font, anchor="center", text_color="#b0b0b0"),
            row=0,
            column=0,
            padx=4,
            pady=(0, 4),
            sticky="ew",
        )

        for row, (text, command) in enumerate(buttons, start=1):
            self.add(
                self.button(group, text, command),
                row=row,
                column=0,
                padx=4,
                pady=4,
                sticky="nsew",
            )

    def create_motion_section(self, parent) -> None:
        motion = self.section(parent, 1, 0, NCOLS)

        for c in range(NCOLS):
            motion.grid_columnconfigure(c, weight=1, uniform="motion")
        for r, wt in enumerate([0, 2, 4, 2]):
            motion.grid_rowconfigure(r, weight=wt)

        self.player = self.add(
            ctk.CTkSegmentedButton(
                motion,
                values=["PLAY", "PAUSE", "STOP"],
                command=lambda x: self._button_command(lambda: self.do(x.lower())),
                font=self.font,
            ),
            row=1,
            column=0,
            columnspan=NCOLS,
            padx=12,
            pady=(2, 10),
            sticky="nsew",
        )

        self.estop_button = self.add(
            self.button(
                motion,
                "ESTOP",
                lambda: self.do("estop"),
                fg_color="#a50000",
                hover_color="#FF0000",
                font=ctk.CTkFont(family="Consolas", size=26, weight="bold"),
            ),
            row=2,
            column=0,
            columnspan=6,
            padx=(12, 6),
            pady=(0, 12),
            sticky="nsew",
        )

        self.reset_button = self.add(
            self.button(
                motion,
                "RESET",
                lambda: self.do("reset"),
                fg_color="#444444",
                hover_color="#333333",
            ),
            row=2,
            column=6,
            columnspan=2,
            padx=(6, 12),
            pady=(0, 12),
            sticky="nsew",
        )

        self.reboot_button = self.add(
            self.button(
                motion,
                "REBOOT",
                lambda: self.do("reboot"),
                fg_color="#8a5a00",
                hover_color="#b37400",
            ),
            row=3,
            column=0,
            columnspan=8,
            padx=12,
            pady=(0, 12),
            sticky="nsew",
        )

    def create_input_section(self, parent) -> None:
        panel = self.section(parent, 0, 0, NCOLS)

        for c, wt in enumerate([0, 2, 0, 2, 2, 1, 1]):
            panel.grid_columnconfigure(c, weight=wt, uniform="inputs" if wt else None)
        panel.grid_rowconfigure(1, weight=1)

        self.add(
            self.label(panel, "SELECT", anchor="w", text_color="#b0b0b0"),
            row=1,
            column=0,
            padx=(12, 6),
            pady=(8, 14),
            sticky="w",
        )

        self.input_selector = self.add(
            ctk.CTkOptionMenu(
                panel,
                values=INPUT_MENU_VALUES,
                command=self.select_input,
                font=self.font,
                dropdown_font=self.font,
                corner_radius=6,
            ),
            row=1,
            column=1,
            padx=6,
            pady=(8, 14),
            sticky="ew",
        )
        self.input_selector.set(INPUT_LABELS[self.selected_input])

        self.add(
            self.label(panel, "VALUE", anchor="w", text_color="#b0b0b0"),
            row=1,
            column=2,
            padx=(14, 6),
            pady=(8, 14),
            sticky="w",
        )

        self.input_entry = self.add(
            self.entry(panel, f"{self.input_values[self.selected_input]:g}"),
            row=1,
            column=3,
            padx=6,
            pady=(8, 14),
            sticky="ew",
        )
        self.input_entry.bind("<Return>", self.set_selected_input)

        self.input_info = self.add(
            self.label(panel, "", anchor="w", text_color="#b0b0b0"),
            row=1,
            column=4,
            padx=6,
            pady=(8, 14),
            sticky="ew",
        )

        self.get_input_button = self.add(
            self.button(panel, "GET", self.get_selected_input),
            row=1,
            column=5,
            padx=6,
            pady=(8, 14),
            sticky="nsew",
        )

        self.add(
            self.button(panel, "SET", self.set_selected_input),
            row=1,
            column=6,
            padx=6,
            pady=(8, 14),
            sticky="nsew",
        )

        self.update_selected_input_state()

    def on_closing(self) -> None:
        self.emit("cmd", "exit")
        self.running = False

        if self.pipe is not None:
            self.pipe.close()

        self.destroy()

    def run(self):
        self.mainloop()


if __name__ == "__main__":
    app = App()
    app.run()
