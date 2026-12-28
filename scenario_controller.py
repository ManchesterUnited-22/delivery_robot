import os
import queue
import signal
import subprocess
import threading
import time

from pathlib import Path

import tkinter as tk
from tkinter import messagebox


WORKSPACE = Path.home() / "delivery_robot_ws"

WORLD_NAME = "delivery_world"


# MAU SAC GIAO DIEN

BG = "#edf2f7"
NAVY = "#15283f"
WHITE = "#ffffff"
BLUE = "#2563eb"
GREEN = "#12836d"
RED = "#d34c55"
AMBER = "#b7791f"
TEXT = "#1e3046"
MUTED = "#64778c"
BORDER = "#dbe4ee"


SCENARIOS = {

    1: (
        "Giao hàng bên phải",
        "Giao hàng cùng làn - x = 0"
    ),

    2: (
        "Rẽ trái giao hàng",
        "Đi vào điểm giao bên trái (7, 5.8)"
    ),

    3: (
        "Vượt vật cản tĩnh",
        "Tránh thùng hàng rồi trở lại làn phải"
    ),

    4: (
        "Đường bị chắn",
        "Giảm tốc và dừng trước rào chắn"
    ),

}


class ScenarioController:

    def __init__(self, root):

        self.root = root

        root.title(
            "Delivery Robot | Scenario Controller"
        )

        root.geometry("1080x700")
        root.minsize(940, 640)

        root.configure(bg=BG)

        self.selected = 1
        self.active = None
        self.pending = None

        self.proc = None
        self.pgid = None

        self.stopping = False
        self.stage = 0
        self.deadline = 0

        self.closing = False
        self.closed = False

        self.run_id = 0

        self.messages = queue.Queue(maxsize=4000)

        self.cards = {}

        self.build_ui()

        self.select(1)

        self.root.protocol(
            "WM_DELETE_WINDOW",
            self.on_close
        )

        self.root.after(100, self.poll)

    # =================================================
    # LABEL VA BUTTON
    # =================================================

    def label(
        self,
        parent,
        text,
        size=10,
        bold=False,
        fg=TEXT,
        bg=WHITE
    ):

        return tk.Label(
            parent,
            text=text,
            bg=bg,
            fg=fg,
            font=(
                "DejaVu Sans",
                size,
                "bold" if bold else "normal"
            )
        )

    def button(
        self,
        parent,
        text,
        command,
        bg=BLUE,
        fg=WHITE
    ):

        return tk.Button(
            parent,
            text=text,
            command=command,
            bg=bg,
            fg=fg,
            activebackground=bg,
            activeforeground=fg,
            relief="flat",
            font=("DejaVu Sans", 10, "bold"),
            cursor="hand2",
            bd=0,
            padx=12,
            pady=10
        )

    # =================================================
    # XAY DUNG GIAO DIEN
    # =================================================

    def build_ui(self):

        header = tk.Frame(
            self.root,
            bg=NAVY,
            padx=22,
            pady=15
        )

        header.pack(fill="x")

        brand = tk.Frame(header, bg=NAVY)

        brand.pack(side="left")

        self.label(
            brand,
            "DELIVERY ROBOT",
            20, True, WHITE, NAVY
        ).pack(anchor="w")

        self.label(
            brand,
            "Scenario Controller  •  ROS 2 / Gazebo",
            10, False, "#b5cbe2", NAVY
        ).pack(anchor="w")

        self.badge = self.label(
            header,
            "Sẵn sàng",
            11, True, WHITE, GREEN
        )

        self.badge.pack(
            side="right",
            ipadx=10,
            ipady=6
        )

        # MAIN BODY

        body = tk.Frame(
            self.root,
            bg=BG,
            padx=16,
            pady=14
        )

        body.pack(fill="both", expand=True)

        body.rowconfigure(0, weight=1)

        body.columnconfigure(0, weight=3)

        body.columnconfigure(
            1,
            weight=2,
            minsize=310
        )

        # BEN TRAI

        left = tk.Frame(body, bg=BG)

        left.grid(
            row=0,
            column=0,
            sticky="nsew",
            padx=(0, 14)
        )

        self.label(
            left,
            "Chọn kịch bản",
            15, True, TEXT, BG
        ).pack(anchor="w")

        grid = tk.Frame(left, bg=BG)

        grid.pack(
            fill="both",
            expand=True,
            pady=(8, 0)
        )

        for i in range(2):

            grid.rowconfigure(
                i,
                weight=1
            )

            grid.columnconfigure(
                i,
                weight=1,
                uniform="card"
            )

        # DANH SACH KICH BAN

        for n, (title, desc) in SCENARIOS.items():

            card = tk.Frame(
                grid,
                bg=WHITE,
                padx=12,
                pady=10,
                highlightthickness=2,
                highlightbackground=BORDER
            )

            card.grid(
                row=(n - 1) // 2,
                column=(n - 1) % 2,
                sticky="nsew",
                padx=5,
                pady=5
            )

            self.label(
                card,
                f"{n:02d}  {title}",
                11,
                True
            ).pack(anchor="w")

            canvas = tk.Canvas(
                card,
                width=170,
                height=90,
                bg="#c9ddbd",
                highlightthickness=0
            )

            canvas.pack(fill="x", pady=8)

            canvas.bind(
                "<Configure>",
                lambda e, c=canvas, n=n:
                    self.draw(c, n)
            )

            tk.Label(
                card,
                text=desc,
                bg=WHITE,
                fg=MUTED,
                font=("DejaVu Sans", 10),
                wraplength=200,
                justify="left",
                anchor="w"
            ).pack(fill="x")

            choose = self.button(
                card,
                "Chọn",
                lambda n=n: self.select(n),
                "#e8efff",
                BLUE
            )

            choose.pack(
                side="bottom",
                fill="x",
                pady=(8, 0)
            )

            self.cards[n] = (card, choose)

        # BEN PHAI

        right = tk.Frame(
            body,
            bg=WHITE,
            padx=14,
            pady=12,
            highlightthickness=1,
            highlightbackground=BORDER
        )

        right.grid(
            row=0,
            column=1,
            sticky="nsew"
        )

        self.label(
            right,
            "Điều khiển mô phỏng",
            13,
            True
        ).pack(anchor="w")

        self.selected_var = tk.StringVar()

        self.active_var = tk.StringVar(
            value="Chưa khởi chạy"
        )

        self.event_var = tk.StringVar(
            value="Sẵn sàng"
        )

        for title, var in (
            ("Đang chọn", self.selected_var),
            ("Đang chạy", self.active_var),
            ("Sự kiện gần nhất", self.event_var)
        ):

            self.label(
                right,
                title,
                9, False, MUTED
            ).pack(
                anchor="w",
                pady=(9, 0)
            )

            tk.Label(
                right,
                textvariable=var,
                bg=WHITE,
                fg=TEXT,
                font=("DejaVu Sans", 10),
                wraplength=280,
                justify="left"
            ).pack(anchor="w")

        # NUT BAT DAU

        self.start_btn = self.button(
            right,
            "Bắt đầu",
            self.start
        )

        self.start_btn.pack(
            fill="x",
            pady=(12, 5)
        )

        row = tk.Frame(right, bg=WHITE)

        row.pack(fill="x")

        # NUT DUNG

        self.stop_btn = self.button(
            row,
            "Dừng",
            self.stop,
            RED
        )

        self.stop_btn.pack(
            side="left",
            fill="x",
            expand=True,
            padx=(0, 4)
        )

        # NUT CHAY LAI

        self.restart_btn = self.button(
            row,
            "Chạy lại",
            self.restart,
            "#e8efff",
            BLUE
        )

        self.restart_btn.pack(
            side="left",
            fill="x",
            expand=True,
            padx=(4, 0)
        )

        # KHUNG LOG

        self.label(
            right,
            "Nhật ký ROS 2",
            11,
            True
        ).pack(
            anchor="w",
            pady=(14, 5)
        )

        frame = tk.Frame(
            right,
            bg=NAVY
        )

        frame.pack(
            fill="both",
            expand=True
        )

        self.log = tk.Text(
            frame,
            bg=NAVY,
            fg="#d8e8f7",
            width=28,
            height=10,
            state="disabled",
            wrap="word",
            font=("DejaVu Sans Mono", 9),
            padx=6,
            pady=6,
            relief="flat"
        )

        scroll = tk.Scrollbar(
            frame,
            command=self.log.yview
        )

        self.log.configure(
            yscrollcommand=scroll.set
        )

        scroll.pack(
            side="right",
            fill="y"
        )

        self.log.pack(
            side="left",
            fill="both",
            expand=True
        )

        self.label(
            self.root,
            f"Workspace: {WORKSPACE}",
            9, False, MUTED, BG
        ).pack(
            anchor="w",
            padx=18,
            pady=5
        )

    # =================================================
    # VE SO DO KICH BAN
    # =================================================

    def draw(self, c, n):

        c.delete("all")

        c.create_rectangle(
            0, 0, 240, 100,
            fill="#c9ddbd",
            outline=""
        )

        c.create_rectangle(
            0, 17, 240, 83,
            fill="#626c78",
            outline=""
        )

        for y in (20, 80):

            c.create_line(
                0, y, 240, y,
                fill=WHITE,
                width=2
            )

        c.create_line(
            0, 50, 240, 50,
            fill=WHITE,
            dash=(8, 5)
        )

        goal, goal_y = 220, 66

        # KICH BAN 2: RE TRAI

        if n == 2:

            c.create_rectangle(
                185, 0, 219, 20,
                fill="#626c78",
                outline=""
            )

            c.create_line(
                53, 66,
                165, 66,
                202, 50,
                202, 8,

                smooth=True,
                fill="#ffd56d",
                width=2,
                dash=(5, 3),
                arrow="last"
            )

            goal, goal_y = 202, 8

        # KICH BAN 3: VUOT VAT CAN

        elif n == 3:

            c.create_line(
                53, 66,
                75, 66,
                95, 34,
                150, 34,
                178, 66,
                goal, 66,

                smooth=True,
                fill="#ffd56d",
                width=2,
                dash=(5, 3)
            )

            c.create_rectangle(
                111, 57, 139, 76,
                fill="#f49b42",
                outline=""
            )

        # KICH BAN 4: DUONG BI CHAN

        elif n == 4:

            c.create_line(
                53, 66, 105, 66,
                fill="#ffd56d",
                width=2,
                dash=(5, 3)
            )

            c.create_rectangle(
                121, 18, 135, 82,
                fill=RED,
                outline=""
            )

            c.create_line(
                105, 56, 105, 76,
                fill=WHITE,
                width=3
            )

        # KICH BAN 1

        else:

            c.create_line(
                53, 66, goal, 66,
                fill="#ffd56d",
                width=2,
                dash=(5, 3),
                arrow="last"
            )

        # DIEM GIAO HANG

        c.create_oval(
            goal - 6,
            goal_y - 6,
            goal + 6,
            goal_y + 6,
            fill=GREEN,
            outline=WHITE,
            width=2
        )

        # ROBOT

        c.create_rectangle(
            18, 56, 53, 76,
            fill=BLUE,
            outline="#184fb9"
        )

        c.create_rectangle(
            43, 59, 50, 73,
            fill="#cae8ff",
            outline=""
        )

        c.scale(
            "all",
            0, 0,
            max(c.winfo_width(), 1) / 240,
            max(c.winfo_height(), 1) / 100
        )

    # =================================================
    # TRANG THAI VA CHON KICH BAN
    # =================================================

    def status(self, text, color):

        self.badge.configure(
            text=text,
            bg=color
        )

    def select(self, n):

        self.selected = n

        self.selected_var.set(
            f"{n}. {SCENARIOS[n][0]}"
        )

        for k, (card, button) in self.cards.items():

            selected = k == n

            color = BLUE if selected else "#e8efff"

            fg = WHITE if selected else BLUE

            card.configure(
                highlightbackground=(
                    BLUE if selected else BORDER
                )
            )

            button.configure(
                text="Đã chọn" if selected else "Chọn",
                bg=color,
                fg=fg,
                activebackground=color,
                activeforeground=fg
            )

        self.refresh()

    def refresh(self):

        disabled = self.closing or self.stopping

        self.start_btn.configure(
            state=(
                "disabled"
                if disabled or self.active == self.selected
                else "normal"
            ),
            text=(
                "Bắt đầu"
                if self.proc is None
                else "Chuyển kịch bản"
            )
        )

        self.stop_btn.configure(
            state=(
                "normal"
                if self.proc is not None and not disabled
                else "disabled"
            )
        )

        self.restart_btn.configure(
            state="disabled" if disabled else "normal"
        )

    # =================================================
    # LOG
    # =================================================

    def append(self, line):

        self.log.configure(state="normal")

        self.log.insert(
            "end",
            line.rstrip() + "\n"
        )

        count = int(
            self.log.index("end-1c").split(".")[0]
        )

        if count > 1300:

            self.log.delete(
                "1.0",
                f"{count - 1100}.0"
            )

        self.log.see("end")

        self.log.configure(state="disabled")

    # =================================================
    # KHOI DONG ROS 2
    # =================================================

    def launch(self, n):

        setup = WORKSPACE / "install" / "setup.bash"

        if not setup.is_file():

            messagebox.showerror(
                "Chưa build",
                f"Không tìm thấy {setup}"
            )

            return

        cmd = [
            "bash",

            "-c",

            'source "$1" && '
            'exec ros2 launch delivery_robot demo.launch.py '
            '"scenario:=$2" "world_name:=$3"',

            "scenario-launch",

            str(setup),

            str(n),

            WORLD_NAME
        ]

        try:

            self.proc = subprocess.Popen(
                cmd,

                cwd=str(WORKSPACE),

                stdout=subprocess.PIPE,

                stderr=subprocess.STDOUT,

                text=True,

                encoding="utf-8",

                errors="replace",

                start_new_session=True,

                bufsize=1
            )

        except OSError as e:

            messagebox.showerror(
                "Lỗi",
                str(e)
            )

            return

        self.pgid = self.proc.pid

        self.active = n
        self.pending = None

        self.run_id += 1

        self.active_var.set(
            f"{n}. {SCENARIOS[n][0]}"
        )

        self.status(
            "Đang khởi động",
            BLUE
        )

        self.event_var.set(
            "Đang mở Gazebo..."
        )

        self.append(
            f"\n[Controller] Chạy kịch bản {n}"
        )

        self.refresh()

        threading.Thread(
            target=self.read_log,
            args=(self.proc, self.run_id),
            daemon=True
        ).start()

    def read_log(self, proc, token):

        try:

            with proc.stdout:

                for line in proc.stdout:

                    try:

                        self.messages.put_nowait(
                            (token, line)
                        )

                    except queue.Full:

                        pass

        except (OSError, ValueError):

            pass

    # =================================================
    # DIEU KHIEN KICH BAN
    # =================================================

    def start(self):

        if self.proc is None:

            self.launch(self.selected)

        elif self.active != self.selected:

            self.pending = self.selected

            self.request_stop()

    def restart(self):

        if self.proc is None:

            self.launch(self.selected)

        else:

            self.pending = self.active

            self.request_stop()

    def stop(self):

        self.pending = None

        self.request_stop()

    def send_signal(self, sig):

        if self.pgid is not None:

            try:

                os.killpg(self.pgid, sig)

            except ProcessLookupError:

                pass

    def group_exists(self):

        if self.pgid is None:

            return False

        try:

            os.killpg(self.pgid, 0)

            return True

        except ProcessLookupError:

            return False

        except PermissionError:

            return True

    def request_stop(self):

        if self.proc is None or self.stopping:
            return

        self.stopping = True

        self.stage = 0

        self.deadline = time.monotonic() + 8

        self.status(
            "Đang dừng",
            AMBER
        )

        self.send_signal(signal.SIGINT)

        self.refresh()

    def finish(self):

        code = self.proc.poll()

        next_scenario = self.pending

        self.proc = None
        self.pgid = None
        self.active = None
        self.pending = None

        self.stopping = False

        self.active_var.set(
            "Chưa khởi chạy"
        )

        self.status(
            "Đã đóng phiên",
            MUTED
        )

        self.append(
            f"[Controller] Phiên kết thúc: {code}"
        )

        if self.closing:

            self.closed = True

            self.root.destroy()

            return

        self.refresh()

        if next_scenario is not None:

            self.launch(next_scenario)

    # =================================================
    # CAP NHAT LOG VA TIEN TRINH
    # =================================================

    def poll(self):

        for _ in range(200):

            try:

                token, line = self.messages.get_nowait()

            except queue.Empty:

                break

            if token != self.run_id:
                continue

            self.append(line)

            if self.proc is None or self.stopping:
                continue

            low = line.lower()

            if "da nhan global path" in low:

                self.status(
                    "Đang mô phỏng",
                    GREEN
                )

                self.event_var.set(
                    "DWA đã nhận đường đi"
                )

            elif "giao hang thanh cong" in low:

                self.status(
                    "Đã giao hàng",
                    GREEN
                )

                self.event_var.set(
                    "Robot đã tới đích"
                )

            elif "dang vuot vat can tinh" in low:

                self.event_var.set(
                    "Đang tránh vật cản tĩnh"
                )

            elif "da vuot vat can" in low:

                self.event_var.set(
                    "Đã trở lại làn phải"
                )

            elif "dwa dang dung" in low:

                self.event_var.set(
                    "Robot đang dừng an toàn"
                )

            elif "duong bi chan" in low:

                self.event_var.set(
                    "Đường bị chắn, đang giảm tốc"
                )

            elif "tiep tuc di chuyen" in low:

                self.event_var.set(
                    "Robot tiếp tục di chuyển"
                )

        if self.proc is not None:

            code = self.proc.poll()

            alive = self.group_exists()

            if code is not None and not alive:

                self.finish()

            elif code is not None and not self.stopping:

                self.request_stop()

            elif (
                self.stopping
                and time.monotonic() >= self.deadline
            ):

                if self.stage == 0:

                    self.send_signal(signal.SIGTERM)

                    self.stage = 1

                elif self.stage == 1:

                    self.send_signal(signal.SIGKILL)

                    self.stage = 2

                else:

                    self.status(
                        "Chưa đóng hết phiên",
                        RED
                    )

                self.deadline = time.monotonic() + 3

        if not self.closed:

            self.root.after(
                100,
                self.poll
            )

    def on_close(self):

        if self.closing:
            return

        if self.proc is None:

            self.closed = True

            self.root.destroy()

        elif messagebox.askyesno(
            "Thoát",
            "Dừng mô phỏng và đóng giao diện?"
        ):

            self.closing = True
            self.pending = None

            self.request_stop()

            self.refresh()


if __name__ == "__main__":

    root = tk.Tk()

    app = ScenarioController(root)

    root.mainloop()