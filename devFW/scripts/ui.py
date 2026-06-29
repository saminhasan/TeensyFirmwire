import threading
import numpy as np
import customtkinter as ctk
from tkinter import filedialog

WIDTH, HEIGHT = 1024, 640
NCOLS = 8

INPUTS = {
    "JOG_STEP_SIZE": {"lo": 0.0, "hi": 60.0,   "default": 0.0,  "unit": "deg"},
    "P":             {"lo": 0.0, "hi": 1000.0, "default": 10.0, "unit": "1/s"},
    "D":             {"lo": 0.0, "hi": 100.0,  "default": 1.0,  "unit": ""},
    "K":             {"lo": 0.0, "hi": 1000.0, "default": 0.0,  "unit": ""},
    "Fc":            {"lo": 0.0, "hi": 2000.0, "default": 50.0, "unit": "Hz"},
}

UPLOAD_DIR = None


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

        self.font = ctk.CTkFont(family="Consolas", size=16, weight="bold")
        self.label_font = ctk.CTkFont(family="Consolas", size=15, weight="bold")
        self.unit_font = ctk.CTkFont(family="Consolas", size=14)

        self.create_widgets()

        self.protocol("WM_DELETE_WINDOW", self.on_closing)

        if self.pipe is not None:
            threading.Thread(target=self._pipe_listener, daemon=True).start()

    def add(self, widget, **grid):
        widget.grid(**grid)
        return widget

    def button(self, parent, text, command, **kw):
        return ctk.CTkButton(
            parent,
            text=text,
            command=lambda: self._button_command(command),
            font=self.font,
            **kw,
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
            **kw,
        )
        e.bind("<Escape>", self.unfocus)
        return e

    def label(self, parent, text, font=None, **kw):
        return ctk.CTkLabel(parent, text=text, font=font or self.label_font, **kw)

    def unfocus(self, _event=None):
        self.focus_set()
        return "break"

    def emit(self, event: dict) -> None:
        if self.pipe is not None:
            self.pipe.send(event)
        else:
            key, value = next(iter(event.items()))
            print(f" {key} : {value}")

    def do(self, event: dict) -> None:
        if "STOP" in event:
            self.player.set(None)
        self.emit(event)

    def _pipe_listener(self) -> None:
        assert self.pipe is not None
        try:
            while True:
                msg = self.pipe.recv()
                self.after(0, self._handle_server_msg, msg)
        except EOFError:
            pass

    def _handle_server_msg(self, msg: dict) -> None:
        match msg:
            case {"PORTS": ports}:
                self.update_port_list(ports)

            case {"PACKET": _}:
                pass   # TODO: telemetry display
            case _:
                print("Received from server:", msg)

    def restore_entry(self, name: str) -> None:
        entry = self.input_widgets[name]
        entry.delete(0, "end")
        entry.configure(placeholder_text=f"{self.input_values[name]:g}")

    def set_entry_value(self, name: str, value: float) -> None:
        self.input_values[name] = value
        entry = self.input_widgets[name]
        entry.delete(0, "end")
        entry.configure(placeholder_text=f"{value:g}")

    def commit_values(self, *names: str) -> dict[str, float] | None:
        values = {}

        for name in names:
            entry = self.input_widgets[name]
            raw = entry.get().strip() or self.input_values[name]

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

    def set_jog_step_size(self, _event=None):
        values = self.commit_values("JOG_STEP_SIZE")

        if values is not None:
            self.emit({"SET_JOG_STEP_SIZE": values["JOG_STEP_SIZE"]})

        return "break"



    def set_gains(self):
        values = self.commit_values("P", "D", "K", "Fc")

        if values is not None:
            self.emit({"SET_GAINS": values})

    def set_gains_from_enter(self, _event=None):
        self.set_gains()
        return "break"

    def update_port_list(self, ports: list[str]) -> None:
        ports = ports or [""]
        self.port_list.configure(values=ports)
        self.port_list.set(ports[0])

    def make_gain(self, row, col, key, text):
        self.add(
            self.label(self.gain_frame, f"{text} :", anchor="e", font=self.label_font),
            row=row,
            column=col,
            padx=(6, 4),
            pady=4,
            sticky="e",
        )

        entry = self.add(
            self.entry(self.gain_frame, f"{INPUTS[key]['default']:g}"),
            row=row,
            column=col + 1,
            padx=4,
            pady=4,
            sticky="nsew",
        )

        self.add(
            self.label(
                self.gain_frame,
                INPUTS[key]["unit"],
                font=self.unit_font,
                text_color="#b0b0b0",
                anchor="w",
            ),
            row=row,
            column=col + 2,
            padx=(4, 6),
            pady=4,
            sticky="w",
        )

        entry.bind("<Return>", self.set_gains_from_enter)
        return entry

    def upload_file(self):
        path = filedialog.askopenfilename(
            parent=self,
            title="Select upload file",
            initialdir=UPLOAD_DIR,
            filetypes=[
                ("CSV / Text", "*.csv *.txt"),
                ("CSV", "*.csv"),
                ("Text", "*.txt"),
                ("All Files", "*.*"),
            ],
        )

        if path:
            self.emit({"UPLOAD": path})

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

        for r, wt in enumerate([1, 1, 1, 1, 2, 3, 1, 1, 1]):
            self.main.grid_rowconfigure(r, weight=wt)

        self.port_list = self.add(
            ctk.CTkOptionMenu(
                self.main,
                values=[""],
                command=lambda p: self.emit({"PORT": p}),
                font=self.font,
                dropdown_font=self.font,
            ),
            row=0,
            column=0,
            columnspan=4,
            padx=6,
            pady=(20, 6),
            sticky="ew",
        )

        specs = [
            ("CONNECT",    0, 4, 2, lambda: self.do({"CONNECT": self._selected_port()})),
            ("DISCONNECT", 0, 6, 2, lambda: self.do({"DISCONNECT": self._selected_port()})),
            ("ENABLE",     1, 0, 4, lambda: self.do({"ENABLE": None})),
            ("DISABLE",    1, 4, 4, lambda: self.do({"DISABLE": None})),
            ("CALIBRATE",  2, 0, 4, lambda: self.emit({"CALIBRATE": None})),
            ("UPLOAD",     2, 4, 4, self.upload_file),
            ("PARK",       3, 0, 4, lambda: self.emit({"PARK": None})),
            ("STAGE",      3, 4, 4, lambda: self.emit({"STAGE": None})),
            ("JOG DN",     7, 4, 2, lambda: self.do({"JOG_DN": None})),
            ("JOG UP",     7, 6, 2, lambda: self.do({"JOG_UP": None})),
        ]

        for text, row, col, span, cmd in specs:
            self.add(
                self.button(self.main, text, cmd),
                row=row,
                column=col,
                columnspan=span,
                padx=6,
                pady=(20, 6) if row == 0 else 6,
                sticky="nsew",
            )

        self.player = self.add(
            ctk.CTkSegmentedButton(
                self.main,
                values=["PLAY", "PAUSE", "STOP"],
                command=lambda x: self._button_command(lambda: self.do({x: None})),
                font=self.font,
            ),
            row=4,
            column=0,
            columnspan=NCOLS,
            padx=6,
            pady=10,
            sticky="nsew",
        )

        self.estop_button = self.add(
            self.button(
                self.main,
                "ESTOP",
                lambda: self.do({"ESTOP": None}),
                fg_color="#a50000",
                hover_color="#FF0000",
            ),
            row=5,
            column=0,
            columnspan=6,
            rowspan=2,
            padx=6,
            pady=10,
            sticky="nsew",
        )

        self.reset_button = self.add(
            self.button(
                self.main,
                "RESET",
                lambda: self.do({"RESET": None}),
                fg_color="#444444",
                hover_color="#333333",
            ),
            row=5,
            column=6,
            columnspan=2,
            rowspan=2,
            padx=6,
            pady=10,
            sticky="nsew",
        )

        self.add(
            self.label(self.main, "Δθ :", anchor="e"),
            row=7,
            column=0,
            padx=(6, 4),
            pady=(6, 12),
            sticky="e",
        )

        self.jog_step_entry = self.add(
            self.entry(self.main, f"{INPUTS['JOG_STEP_SIZE']['default']:g}"),
            row=7,
            column=1,
            padx=4,
            pady=(6, 12),
            sticky="nsew",
        )
        self.jog_step_entry.bind("<Return>", self.set_jog_step_size)

        self.add(
            self.label(
                self.main,
                INPUTS["JOG_STEP_SIZE"]["unit"],
                font=self.unit_font,
                text_color="#b0b0b0",
                anchor="w",
            ),
            row=7,
            column=2,
            padx=(4, 6),
            pady=(6, 12),
            sticky="w",
        )

        self.set_jog_step_button = self.add(
            self.button(self.main, "SET\nSTEP", self.set_jog_step_size),
            row=7,
            column=3,
            padx=6,
            pady=(6, 12),
            sticky="nsew",
        )

        self.gain_frame = self.add(
            ctk.CTkFrame(self.main, fg_color="transparent"),
            row=8,
            column=0,
            columnspan=NCOLS,
            padx=0,
            pady=(0, 6),
            sticky="nsew",
        )

        for c, wt in enumerate([1, 0, 4, 0, 0, 4, 0, 1]):
            self.gain_frame.grid_columnconfigure(c, weight=wt)

        for r in range(2):
            self.gain_frame.grid_rowconfigure(r, weight=1)

        self.get_gains_button = self.add(
            self.button(self.gain_frame, "GET\nGAINS", lambda: self.emit({"GET_GAINS": None})),
            row=0,
            column=0,
            rowspan=2,
            padx=6,
            pady=4,
            sticky="nsew",
        )

        self.p_entry = self.make_gain(0, 1, "P", "Kₚ")
        self.d_entry = self.make_gain(0, 4, "D", "K_d")
        self.k_entry = self.make_gain(1, 1, "K", "Kᵥ")
        self.f_c_entry = self.make_gain(1, 4, "Fc", "f_c")

        self.set_gains_button = self.add(
            self.button(self.gain_frame, "SET\nGAINS", self.set_gains),
            row=0,
            column=7,
            rowspan=2,
            padx=6,
            pady=4,
            sticky="nsew",
        )

        self.input_widgets = {
            "JOG_STEP_SIZE": self.jog_step_entry,
            "P": self.p_entry,
            "D": self.d_entry,
            "K": self.k_entry,
            "Fc": self.f_c_entry,
        }

    def _selected_port(self) -> str | None:
        port = self.port_list.get()
        return None if port == "" else port

    def on_closing(self) -> None:
        self.emit({"EXIT": None})
        self.running = False

        if self.pipe is not None:
            self.pipe.close()

        self.destroy()

    def run(self):
        self.mainloop()


if __name__ == "__main__":
    app = App()
    app.run()
