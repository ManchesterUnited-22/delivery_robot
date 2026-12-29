"""Small Tkinter camera console for Gazebo / ROS 2.

Run as: python3 -m delivery_robot.camera_control
Does not publish /cmd_vel or modify the delivery mission.
"""
import json
import os
import signal
import time
import uuid
import tkinter as tk

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically
from std_msgs.msg import String


BG = "#101b2d"
CARD = "#1a2940"
BORDER = "#2e4059"
TEXT = "#eaf1fa"
MUTED = "#9fb1c9"
BLUE = "#3c83ee"
BLUE_DARK = "#265ab3"
GREEN = "#75d6ae"
AMBER = "#ffcb72"

PRESETS = {
    # azimuth (degrees), elevation (degrees), distance (metres)
    "top": (270.0, 89.9, 45.0),
    "robot": (140.0, 48.0, 9.0),
}
DISTANCE_LIMITS = {"top": (20.0, 95.0), "robot": (3.0, 30.0)}


def clamp(value, low, high):
    return max(low, min(high, value))


class CameraPanel:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.client = node.create_client(
            SetParametersAtomically, "/mission_node/set_parameters_atomically"
        )
        self.feedback_sub = node.create_subscription(
            String, "/mission/camera_feedback", self.feedback, 10
        )
        self.mode = (
            "robot" if os.environ.get("DELIVERY_VIEW", "").strip().lower()
            in ("robot", "follow", "close") else "top"
        )
        self.views = dict(PRESETS)
        self.auto_close = tk.BooleanVar(value=False)
        self.pin = tk.BooleanVar(value=True)
        self.status = tk.StringVar(value="Đang kết nối ROS 2…")
        self.pending = None
        self.future = None
        self.request_id = ""
        self.feedback_id = ""
        self.sent_at = 0.0
        self.debounce = None
        self.rendering = False
        self.alive = True

        self.setup_window()
        self.build_ui()
        self.render()
        self.queue_request()
        self.root.after(80, self.poll)

    # --------------------------------------------------
    # UI
    # --------------------------------------------------
    def setup_window(self):
        self.root.title("Delivery Robot | Camera")
        self.root.configure(bg=BG)
        self.root.geometry("370x610")
        self.root.minsize(340, 600)
        self.root.resizable(True, True)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.update_idletasks()
        x = max(0, self.root.winfo_screenwidth() - 390)
        self.root.geometry(f"370x610+{x}+90")
        self.set_pin()
        for keys, callback in (
            ("<Key-1>", lambda: self.choose("top")),
            ("<Key-2>", lambda: self.choose("robot")),
            ("<Left>", lambda: self.adjust(0, -15)),
            ("<Right>", lambda: self.adjust(0, 15)),
            ("<Up>", lambda: self.adjust(1, 8)),
            ("<Down>", lambda: self.adjust(1, -8)),
            ("<Key-plus>", lambda: self.zoom(True)),
            ("<Key-minus>", lambda: self.zoom(False)),
            ("<Key-r>", self.reset),
        ):
            self.root.bind(keys, lambda event, cb=callback: self.key_action(event, cb))

    def key_action(self, event, callback):
        # Prevent a focused scale from executing its own arrow action as well.
        callback()
        return "break"

    def set_pin(self):
        try:
            self.root.attributes("-topmost", self.pin.get())
        except tk.TclError:
            pass

    def label(self, parent, text="", size=10, color=TEXT, bold=False, **kwargs):
        return tk.Label(
            parent, text=text, bg=parent["bg"], fg=color,
            font=("DejaVu Sans", size, "bold" if bold else "normal"),
            anchor="w", **kwargs
        )

    def button(self, parent, text, command, primary=False):
        return tk.Button(
            parent, text=text, command=command, relief="flat", bd=0,
            bg=BLUE if primary else BORDER, fg="white",
            activebackground=BLUE_DARK, activeforeground="white",
            font=("DejaVu Sans", 10, "bold"), cursor="hand2",
            padx=8, pady=7, highlightthickness=0, takefocus=False,
        )

    def section(self, parent):
        frame = tk.Frame(parent, bg=CARD, padx=12, pady=10,
                         highlightthickness=1, highlightbackground=BORDER)
        frame.pack(fill="x", pady=(0, 8))
        return frame

    def build_ui(self):
        main = tk.Frame(self.root, bg=BG, padx=14, pady=12)
        main.pack(fill="both", expand=True)

        self.label(main, "CAMERA CONTROL", 18, bold=True).pack(anchor="w")
        self.label(main, "Delivery Robot  /  Gazebo", 9, MUTED).pack(anchor="w", pady=(0, 12))

        modes = tk.Frame(main, bg=BG)
        modes.pack(fill="x", pady=(0, 10))
        modes.columnconfigure((0, 1), weight=1)
        self.mode_buttons = {}
        for col, (mode, title) in enumerate((
            ("top", "1  Toàn cảnh"), ("robot", "2  Theo xe"),
        )):
            btn = self.button(modes, title, lambda m=mode: self.choose(m))
            btn.grid(row=0, column=col, sticky="ew", padx=(0, 4) if col == 0 else (4, 0))
            self.mode_buttons[mode] = btn

        quick = tk.Frame(main, bg=BG)
        quick.pack(fill="x", pady=(0, 10))
        self.button(quick, "Nhìn thẳng từ trên", self.top_view).pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.button(quick, "Cận giao hàng", self.closeup).pack(side="left", fill="x", expand=True, padx=(4, 0))

        controls = self.section(main)
        self.scales = []
        self.values = []
        self.add_scale(controls, "Góc xoay 360°", 0, 360, 1, 0, ("←", "→"))
        self.add_scale(controls, "Góc nghiêng", 15, 89.9, .1, 1, ("−", "+"))
        self.add_scale(controls, "Khoảng cách camera", 20, 95, .5, 2, ("Gần", "Xa"))

        options = self.section(main)
        self.auto_box = tk.Checkbutton(
            options, text="Tự cận cảnh khi giao nhận hàng",
            variable=self.auto_close, command=self.schedule,
            bg=CARD, fg=TEXT, activebackground=CARD, activeforeground=TEXT,
            selectcolor=BG, font=("DejaVu Sans", 9), anchor="w", takefocus=False,
            highlightthickness=0,
        )
        self.auto_box.pack(fill="x")
        tk.Checkbutton(
            options, text="Giữ bảng điều khiển trên cùng",
            variable=self.pin, command=self.set_pin,
            bg=CARD, fg=TEXT, activebackground=CARD, activeforeground=TEXT,
            selectcolor=BG, font=("DejaVu Sans", 9), anchor="w", takefocus=False,
            highlightthickness=0,
        ).pack(fill="x")

        actions = tk.Frame(main, bg=BG)
        actions.pack(fill="x", pady=(0, 8))
        self.button(actions, "Đặt lại góc", self.reset).pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.button(actions, "Áp dụng lại", self.queue_request, True).pack(side="left", fill="x", expand=True, padx=(4, 0))

        self.status_label = self.label(main, size=9, color=AMBER,
                                      textvariable=self.status, wraplength=320, justify="left")
        self.status_label.pack(fill="x", anchor="w")
        self.label(main, "Phím: 1 / 2  ·  ← →  ·  ↑ ↓  ·  + −  ·  R",
                   8, MUTED).pack(anchor="w", pady=(4, 0))

    def add_scale(self, parent, title, low, high, resolution, index, signs):
        header = tk.Frame(parent, bg=CARD)
        header.pack(fill="x", pady=(4, 0))
        self.label(header, title, 10, bold=True).pack(side="left")
        value = self.label(header, "", 10, GREEN, bold=True)
        value.pack(side="right")
        self.values.append(value)

        row = tk.Frame(parent, bg=CARD)
        row.pack(fill="x", pady=(1, 3))
        left = (lambda: self.zoom(True)) if index == 2 else (
            lambda i=index: self.adjust(i, -15 if i == 0 else -8))
        right = (lambda: self.zoom(False)) if index == 2 else (
            lambda i=index: self.adjust(i, 15 if i == 0 else 8))
        self.button(row, signs[0], left).pack(side="left")
        scale = tk.Scale(
            row, from_=low, to=high, resolution=resolution,
            orient="horizontal", showvalue=False, length=150,
            bg=CARD, fg=TEXT, troughcolor=BG,
            activebackground=BLUE, highlightthickness=0, sliderrelief="flat",
            bd=0, sliderlength=22, width=10, takefocus=0,
            command=lambda _v, i=index: self.scale_changed(i),
        )
        scale.pack(side="left", fill="x", expand=True, padx=5)
        self.scales.append(scale)
        self.button(row, signs[1], right).pack(side="right")

    def render(self):
        self.rendering = True
        try:
            for mode, btn in self.mode_buttons.items():
                btn.configure(bg=BLUE if self.mode == mode else BORDER)
            lo, hi = DISTANCE_LIMITS[self.mode]
            self.scales[2].configure(from_=lo, to=hi)
            for i, number in enumerate(self.views[self.mode]):
                self.scales[i].set(number)
            self.auto_box.configure(
                state="normal" if self.mode == "robot" else "disabled"
            )
            self.show_values()
        finally:
            self.rendering = False

    def show_values(self):
        az, el, dist = (float(s.get()) for s in self.scales)
        self.values[0].configure(text=f"{az:.0f}°")
        self.values[1].configure(text=f"{el:.1f}°")
        self.values[2].configure(text=f"{dist:.1f} m")

    def scale_changed(self, index):
        if self.rendering or len(self.scales) != 3:
            return
        self.views[self.mode] = tuple(float(s.get()) for s in self.scales)
        self.show_values()
        self.schedule()

    def choose(self, mode):
        self.mode = mode
        self.render()
        self.queue_request()

    def top_view(self):
        self.views["top"] = PRESETS["top"]
        self.choose("top")

    def closeup(self):
        # Three-quarter view, close enough to see the transfer tray.
        self.views["robot"] = (135.0, 50.0, 5.0)
        self.choose("robot")

    def reset(self):
        self.views[self.mode] = PRESETS[self.mode]
        self.render()
        self.queue_request()

    def adjust(self, index, delta):
        values = list(self.views[self.mode])
        if index == 0:
            values[index] = (values[index] + delta) % 360.0
        else:
            values[index] = clamp(values[index] + delta, 15.0, 89.9)
        self.views[self.mode] = tuple(values)
        self.render()
        self.schedule()

    def zoom(self, closer):
        values = list(self.views[self.mode])
        lo, hi = DISTANCE_LIMITS[self.mode]
        values[2] = clamp(values[2] * (.83 if closer else 1.20), lo, hi)
        self.views[self.mode] = tuple(values)
        self.render()
        self.schedule()

    def schedule(self):
        # Coalesce slider motion; send the latest setting after 200 ms.
        if self.debounce is not None:
            self.root.after_cancel(self.debounce)
        self.debounce = self.root.after(200, self.queue_request)

    # --------------------------------------------------
    # ROS 2 communication; no blocking commands in Tkinter.
    # --------------------------------------------------
    def show_status(self, message, color=MUTED):
        self.status.set(message)
        self.status_label.configure(fg=color)

    def queue_request(self):
        if self.debounce is not None:
            self.root.after_cancel(self.debounce)
            self.debounce = None
        az, el, dist = (float(s.get()) for s in self.scales)
        self.views[self.mode] = (az, el, dist)
        self.pending = (
            self.mode, az, el, dist, bool(self.auto_close.get()),
        )
        self.show_status("Đang gửi góc nhìn…", AMBER)

    def send(self):
        mode, az, el, dist, auto = self.pending
        self.pending = None
        request_id = uuid.uuid4().hex
        params = {
            "camera_view": mode,
            "camera_custom": True,
            "camera_azimuth": float(az),
            "camera_elevation": float(el),
            "camera_distance": float(dist),
            "camera_auto_close": auto,
            "camera_request_id": request_id,
        }
        request = SetParametersAtomically.Request()
        request.parameters = [
            Parameter(name, value=value).to_parameter_msg()
            for name, value in params.items()
        ]
        self.request_id = request_id
        self.feedback_id = ""
        self.future = self.client.call_async(request)
        self.sent_at = time.monotonic()

    def feedback(self, message):
        try:
            data = json.loads(message.data)
            if data.get("id") != self.request_id or self.pending is not None:
                return
            self.feedback_id = self.request_id
            if data.get("ok") is True:
                # Acknowledgement is from the mission node, not from Tk itself.
                self.show_status("Camera đã áp dụng góc nhìn.", GREEN)
            else:
                self.show_status("Gazebo chưa đổi được góc. Bấm Áp dụng lại.", AMBER)
                self.node.get_logger().warning(str(data.get("reason", "")))
        except (ValueError, TypeError, AttributeError):
            pass

    def poll(self):
        if not self.alive or not rclpy.ok():
            self.close()
            return
        try:
            rclpy.spin_once(self.node, timeout_sec=0.0)
            if self.future is not None and self.future.done():
                future, self.future = self.future, None
                try:
                    result = future.result().result
                    if not result.successful:
                        self.show_status("Không nhận lệnh camera: " + result.reason, AMBER)
                    elif self.feedback_id != self.request_id:
                        self.show_status("Đã gửi — đang đổi góc nhìn…", AMBER)
                except Exception as exc:
                    self.show_status(f"Lỗi kết nối: {exc}", AMBER)
            elif self.future is not None and time.monotonic() - self.sent_at > 7:
                self.future.cancel()
                self.future = None
                self.show_status("ROS 2 không phản hồi. Bấm Áp dụng lại.", AMBER)
            if self.future is None and self.pending is not None:
                if self.client.service_is_ready():
                    self.send()
                else:
                    self.show_status("Đang chờ Mission Node…", AMBER)
            elif (self.future is None and self.request_id
                  and self.feedback_id != self.request_id
                  and time.monotonic() - self.sent_at > 12):
                self.show_status("Chưa có xác nhận từ Gazebo. Bấm Áp dụng lại.", AMBER)
        except Exception as exc:
            self.show_status(f"Camera: {exc}", AMBER)
        if self.alive:
            self.root.after(80, self.poll)

    def close(self):
        if self.alive:
            self.alive = False
            self.root.destroy()


def main():
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        print(f"Không mở được Camera Panel: {exc}", flush=True)
        return
    rclpy.init()
    node = Node("camera_control")
    panel = CameraPanel(root, node)
    # Closing the panel never sends any command to the robot.
    signal.signal(signal.SIGINT, lambda *_: root.after(0, panel.close))
    signal.signal(signal.SIGTERM, lambda *_: root.after(0, panel.close))
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
