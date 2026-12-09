"""FOC-stewart Windows desktop control and simulation."""

import argparse
import math
from pathlib import Path
import sys
import time
import tkinter as tk
from tkinter import ttk

from fault_history import FaultHistory, show_fault_history
from fault_readback import USB_FAULT_TIMEOUT
from keyboard_panel import KeyboardPanel
from native_faults import CLEAR_COMMAND_TIMEOUT
from open_loop_panel import OpenLoopPanel
from provision_panel import ProvisionDialog
from single_rod_panel import SingleRodPanel
from usb_monitor import UsbMonitor
from vision import CameraWorker, read_imu


APP_DIR = Path(__file__).resolve().parent
VERSION = "FOC-stewart V2.0"
USB_VIEW, ETHERNET_VIEW, CLOSED_VIEW, SIM_VIEW = "实机 USB", "实机网口", "网口闭环", "仿真"
OPEN_VIEWS = (USB_VIEW, ETHERNET_VIEW)
BG, PANEL, INK, MUTED = "#e9eff3", "#ffffff", "#163142", "#526978"
NAVY, TEAL, RED = "#142b38", "#096d68", "#ac3041"
PATTERNS = {"定点稳球": "center", "小圆": "circle", "沿边绕行": "edge"}
PHASES = {
    "idle": "待机", "running": "运行中", "complete": "已完成", "stopping": "正在停止",
    "stopped": "已停止", "fault": "故障", "connecting": "正在连接", "ready": "准备就绪",
    "preparing": "准备中", "offline": "未连接", "readonly": "只读",
}


def number(text, label, allow_negative=False):
    try:
        value = float(text)
    except ValueError:
        raise ValueError(f"{label}须为有效数值") from None
    if not math.isfinite(value) or value == 0 or (value < 0 and not allow_negative):
        raise ValueError(f"{label}须为{'非零' if allow_negative else '正'}数")
    return value


def formatted(value, digits=2):
    return "—" if value is None or not math.isfinite(value) else f"{value:.{digits}f}"


class DesktopApp:
    def __init__(self, root, args):
        import stewart_motion as motion

        self.motion = motion
        self.root, self.args = root, args
        self.fault_history = FaultHistory(Path(args.boards).parent / "故障记录")
        self.usb_monitor = UsbMonitor(self.fault_history)
        self.platform_path = args.platform or motion.DEFAULT_CONFIG
        self.config = motion.load_config(self.platform_path)
        self.last_tick = time.monotonic()
        self.last_draw = 0.0
        self.simulation = None
        self.live = self.link = self.camera = None
        self.camera_sample = self.camera_frame = self.photo = None
        self.pose = self.platform = self.fk_previous = None
        self.pending = None
        self.min_clearance = None
        self.closing = False
        self.update_timer = None
        self.imu = None
        self.sample = {}
        self.retiring_thread = None
        self.provisioning = None
        self.notice = tk.StringVar(value="")
        self.summary = tk.StringVar()
        self.status = tk.StringVar()
        self.stat_vars = [tk.StringVar(value="—") for _ in range(4)]
        self.view = tk.StringVar(value=SIM_VIEW if args.smoke_test else USB_VIEW)
        self.active_view = self.view.get()
        self.lift_mm = tk.StringVar(value="10")
        self.lift_speed = tk.StringVar(value="10")
        self.pattern = tk.StringVar(value="沿边绕行")
        self.ball_speed = tk.StringVar(value="60")
        self.radius = tk.StringVar(value="45")
        self._window()
        self._layout()
        self.switch_view()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.update()

    def _window(self):
        self.root.title(f"六自由度平台版 · {VERSION}")
        self.root.geometry("1180x760")
        self.root.minsize(920, 665)
        self.root.configure(bg=BG)
        self.root.option_add("*Font", ("Microsoft YaHei UI", 10))
        style = ttk.Style(self.root)
        style.theme_use("clam")
        style.configure("Panel.TFrame", background=PANEL)
        style.configure("Workspace.TFrame", background=BG)
        style.configure("Header.TFrame", background=NAVY)
        style.configure("Title.TLabel", background=NAVY, foreground=PANEL, font=("Microsoft YaHei UI", 20, "bold"))
        style.configure("Summary.TLabel", background=NAVY, foreground="#a9c9cf")
        style.configure("Text.TLabel", background=PANEL, foreground=INK)
        style.configure("Heading.TLabel", background=PANEL, foreground=INK, font=("Microsoft YaHei UI", 12, "bold"))
        style.configure("Metric.TLabel", background=PANEL, foreground=TEAL, font=("Microsoft YaHei UI", 18, "bold"))
        style.configure("Caption.TLabel", background=PANEL, foreground=MUTED)
        style.configure("Footer.TLabel", background=BG, foreground=INK)
        style.configure("TButton", padding=(12, 6))
        style.configure("Start.TButton", background=TEAL, foreground=PANEL)
        style.map("Start.TButton", background=[("disabled", "#dbe7e8"), ("active", "#087d77")],
                  foreground=[("disabled", MUTED)])
        style.configure("Stop.TButton", background=RED, foreground=PANEL)
        style.map("Stop.TButton", background=[("active", "#c83b4b")])
        style.configure("Treeview", background=PANEL, fieldbackground=PANEL, foreground=INK, rowheight=26)
        style.configure("Treeview.Heading", background="#dfeaf0", foreground=INK, padding=(8, 5))

    @staticmethod
    def label(parent, title, *, style="Text.TLabel"):
        return ttk.Label(parent, text=title, style=style)

    def _layout(self):
        header = ttk.Frame(self.root, style="Header.TFrame", padding=(24, 13))
        header.pack(fill="x")
        header.columnconfigure(0, weight=1)
        self.label(header, "六自由度平台版", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(header, textvariable=self.summary, style="Summary.TLabel").grid(row=1, column=0, sticky="w")
        picker = self.view_picker = ttk.Combobox(header, textvariable=self.view, values=(USB_VIEW, ETHERNET_VIEW, CLOSED_VIEW, SIM_VIEW),
                              state="readonly", width=11)
        picker.grid(row=0, column=1, rowspan=2, padx=(0, 12))
        picker.bind("<<ComboboxSelected>>", self.switch_view)
        self.stop_button = ttk.Button(header, text="全组停止", style="Stop.TButton", command=self.stop)
        self.stop_button.grid(row=0, column=2, rowspan=2)
        self.network_setup_button = ttk.Button(header, text="通过 USB 配置板卡",
                                               command=lambda: self.open_provisioning(network=True))
        self.network_setup_button.grid(row=0, column=3, rowspan=2, padx=(10, 0))
        self.network_setup_button.grid_remove()
        self.fault_history_button = ttk.Button(header, text="故障记录",
                                               command=self.open_fault_history)
        self.fault_history_button.grid(row=0, column=4, rowspan=2, padx=(10, 0))

        main = self.motion_panel = ttk.Frame(self.root, style="Workspace.TFrame", padding=(18, 12, 18, 8))
        main.columnconfigure(0, weight=1)
        main.columnconfigure(1, weight=1)
        main.rowconfigure(0, weight=1)
        self._display(main)
        self._controls(main)
        self._board_table(main)
        ttk.Label(main, textvariable=self.notice, style="Footer.TLabel", wraplength=900).grid(
            row=2, column=0, columnspan=2, sticky="w", pady=(8, 0))
        self.open_tabs = ttk.Notebook(self.root)
        self.open_panel = OpenLoopPanel(self.open_tabs, self)
        self.single_panel = SingleRodPanel(self.open_tabs, self)
        self.open_tabs.add(self.open_panel, text="六路联动")
        self.open_tabs.add(self.single_panel, text="单杆调试")
        self.keyboard_panel = KeyboardPanel(self.open_tabs, self)
        self.open_tabs.add(self.keyboard_panel, text="键盘操控")

    def _select_layout(self):
        if self.view.get() == ETHERNET_VIEW:
            self.network_setup_button.grid()
        else:
            self.network_setup_button.grid_remove()
        if self.view.get() in OPEN_VIEWS:
            self.fault_history_button.grid()
            self.motion_panel.pack_forget()
            self.open_tabs.pack(fill="both", expand=True)
        else:
            self.fault_history_button.grid_remove()
            self.open_tabs.pack_forget()
            self.motion_panel.pack(fill="both", expand=True)

    @property
    def open_transport(self):
        return "TCP" if self.view.get() == ETHERNET_VIEW else "USB"

    def _display(self, parent):
        panel = ttk.Frame(parent, style="Panel.TFrame", padding=(12, 10))
        panel.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        panel.rowconfigure(1, weight=1)
        panel.columnconfigure(0, weight=1)
        self.label(panel, "盘面视图", style="Heading.TLabel").grid(row=0, column=0, sticky="w")
        self.view_tabs = ttk.Notebook(panel)
        self.view_tabs.grid(row=1, column=0, sticky="nsew", pady=(8, 0))
        self.canvas = tk.Canvas(self.view_tabs, bg="#183340", bd=0, highlightthickness=0, width=460, height=222)
        self.view_tabs.add(self.canvas, text="轨迹")
        self.preview = ttk.Label(self.view_tabs, text="相机未连接", anchor="center", style="Caption.TLabel")
        self.view_tabs.add(self.preview, text="相机画面")

    def _controls(self, parent):
        panel = ttk.Frame(parent, style="Panel.TFrame", padding=(13, 10))
        panel.grid(row=0, column=1, sticky="nsew")
        panel.columnconfigure(0, weight=1)
        self.label(panel, "平台运行", style="Heading.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(panel, textvariable=self.status, style="Caption.TLabel", wraplength=370).grid(
            row=1, column=0, sticky="w", pady=(5, 10))
        metrics = ttk.Frame(panel, style="Panel.TFrame")
        metrics.grid(row=2, column=0, sticky="ew", pady=(0, 12))
        for column, caption in enumerate(("高度 mm", "横滚 °", "俯仰 °", "最小余量 mm")):
            metrics.columnconfigure(column, weight=1)
            self.label(metrics, caption, style="Caption.TLabel").grid(row=0, column=column, sticky="w")
            ttk.Label(metrics, textvariable=self.stat_vars[column], style="Metric.TLabel").grid(
                row=1, column=column, sticky="w", pady=(1, 0))
        modes = ttk.Notebook(panel)
        modes.grid(row=3, column=0, sticky="ew")
        lift, ball = (ttk.Frame(modes, style="Panel.TFrame", padding=(9, 9)) for _ in range(2))
        modes.add(lift, text="水平升降")
        modes.add(ball, text="沿边滚球")
        self._field(lift, 0, "升降位移 mm", self.lift_mm)
        self._field(lift, 1, "升降速度 mm/s", self.lift_speed)
        self.lift_button = ttk.Button(lift, text="开始升降", style="Start.TButton", command=lambda: self.start("lift"))
        self.lift_button.grid(row=2, column=0, columnspan=2, sticky="w", pady=(7, 0))
        self.label(ball, "路线").grid(row=0, column=0, sticky="w")
        ttk.Combobox(ball, textvariable=self.pattern, values=tuple(PATTERNS),
                     state="readonly", width=12).grid(row=0, column=1, sticky="w", padx=(10, 0))
        self._field(ball, 1, "目标速度 mm/s", self.ball_speed)
        self._field(ball, 2, "小圆半径 mm", self.radius)
        self.ball_button = ttk.Button(ball, text="开始滚球", style="Start.TButton", command=lambda: self.start("ball"))
        self.ball_button.grid(row=3, column=0, sticky="w", pady=(7, 0))
        self.camera_button = ttk.Button(ball, text="连接相机", command=self.connect_camera)
        self.camera_button.grid(row=3, column=1, sticky="w", padx=(10, 0), pady=(7, 0))

    def _field(self, parent, row, label, variable):
        self.label(parent, label).grid(row=row, column=0, sticky="w", pady=2)
        ttk.Entry(parent, textvariable=variable, width=15).grid(row=row, column=1, sticky="w", padx=(10, 0), pady=2)

    def _board_table(self, parent):
        panel = ttk.Frame(parent, style="Panel.TFrame", padding=(12, 8))
        panel.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(10, 0))
        self.label(panel, "六路推杆", style="Heading.TLabel").pack(anchor="w", pady=(0, 5))
        columns = ("slot", "serial", "connection", "target", "actual", "speed", "fault")
        self.table = ttk.Treeview(panel, columns=columns, show="headings", height=6, takefocus=False)
        for column, title, width in zip(columns, ("通道", "板卡编号", "连接", "目标 mm", "实测 mm",
                                                        "杆速 mm/s", "反馈 / 故障"),
                                        (68, 183, 127, 120, 120, 120, 236)):
            self.table.heading(column, text=title, anchor="w")
            self.table.column(column, width=width, minwidth=55, anchor="w")
        self.table.tag_configure("alternate", background="#f2f7f8")
        for slot in range(1, 7):
            self.table.insert("", "end", iid=str(slot), values=(slot, "—", "—", "—", "—", "—", "—"),
                              tags=("alternate",) if slot % 2 == 0 else ())
        self.table.pack(fill="x")

    def _show_simulation(self):
        self.summary.set(f"{VERSION}  ·  仿真")
        self.simulation = self.motion.Simulation(self.platform_path)
        self.sample = self.simulation.snapshot()
        self.simulation = None
        self.status.set("选择水平升降或沿边滚球")

    def switch_view(self, _event=None):
        self.keyboard_panel.suspend()
        if self.provisioning is not None:
            self.view.set(self.active_view)
            self.provisioning.lift()
            return
        if self.active_view in OPEN_VIEWS and self.open_controls_locked():
            self.view.set(self.active_view)
            self.notice.set("请先停止开环试验并确认 PWM 已关闭")
            return
        self.open_panel.disable_usb_monitor()
        self.stop()
        if self.link is not None:
            self.retiring_thread = self.link.thread
            self.link.close()
            self.link = None
        self.keyboard_panel.control.attach(None)
        self.simulation = None
        self.live = self.pose = self.platform = self.fk_previous = None
        self.imu = None
        self.min_clearance = None
        self.sample = {}
        self.notice.set("")
        self._select_layout()
        self.active_view = self.view.get()
        if self.camera is not None:
            self.camera.close()
            self.camera = None
            self.preview.configure(text="相机未连接", image="")
            self.camera_button.configure(text="连接相机")
        self.camera_sample = None
        if self.view.get() == SIM_VIEW:
            self._show_simulation()
            return
        if self.view.get() in OPEN_VIEWS:
            self.open_panel.load()
        self._connect_hardware()

    def open_provisioning(self, *, network=False, serial=""):
        if self.closing or self.view.get() not in OPEN_VIEWS:
            return
        self.keyboard_panel.suspend()
        if self.provisioning is not None:
            self.provisioning.lift()
            return
        if self.open_controls_locked():
            self.notice.set("请先停止试验并确认 PWM 已关闭")
            return
        if self.link is not None:
            self.retiring_thread = self.link.thread
            self.link.close()
            self.link = None
            self.keyboard_panel.control.attach(None)
        released = self.open_panel.disable_usb_monitor(release=True)
        self.sample = {"reason": "USB 板卡配置中，运动连接已暂停"}
        dialog = self.provisioning = ProvisionDialog(self, network=network, preferred_serial=serial)
        self.view_picker.state(("disabled",))
        self.redraw()

        def start_after_usb_release():
            if self.provisioning is not dialog:
                return
            if released.is_set():
                dialog.start()
            else:
                self.root.after(25, start_after_usb_release)

        start_after_usb_release()

    def finish_provisioning(self):
        self.provisioning = None
        self.view_picker.state(("!disabled",))
        self.sample = {}
        self.open_panel.load()
        self._connect_hardware()

    def open_fault_history(self):
        self.keyboard_panel.suspend()
        if not self.closing and self.provisioning is None and not self.open_controls_locked():
            show_fault_history(self.root, self.fault_history)

    def legacy_motion_locked(self):
        panel = getattr(self, "keyboard_panel", None)
        return bool(panel and (panel.control.armed or panel.control.interlocked))

    def open_controls_locked(self):
        if self.legacy_motion_locked():
            return True
        if self.link is None:
            return False
        try:
            sample = self.link.snapshot()
        except Exception:
            return True
        return (not isinstance(sample, dict) or sample.get("busy") is not False
                or sample.get("stop_confirmed") is not True)

    def _connect_hardware(self):
        view = self.view.get()
        if self.closing or self.provisioning is not None or view == SIM_VIEW or self.link is not None:
            return
        if self.retiring_thread is not None and self.retiring_thread.is_alive():
            self.root.after(25, self._connect_hardware)
            return
        self.retiring_thread = None
        try:
            if view in OPEN_VIEWS:
                from open_loop_link import OpenLoopLink

                link = OpenLoopLink(self.args.boards, ethernet=view == ETHERNET_VIEW,
                                    fault_history=self.fault_history,
                                    firmware_repo=self.open_panel.settings.get("firmware_repo"),
                                    usb_monitor=self.usb_monitor if view == ETHERNET_VIEW else None)
                if self.single_panel.serial and not link.select_single(self.single_panel.serial):
                    self.single_panel.set_selected_serial("")
            else:
                from platform_link import GroupLink

                link = GroupLink(self.args.boards, self.args.calibration)
            link.start()
            self.link = link
            if view in OPEN_VIEWS:
                self.keyboard_panel.control.attach(link, self.single_panel.serial)
        except (OSError, ValueError, KeyError, TypeError, ImportError) as error:
            self.sample = {"reason": f"无法启动板卡连接 · {error}"}
            return
        if view != CLOSED_VIEW:
            return
        try:
            self.platform = self.motion.Platform(self.config, require_measured=True)
            limits = self.config["limits"]
            if not all(limits.get(key) is True for key in (
                "joint_angles_verified", "body_collisions_verified", "performance_measured"
            )):
                self.platform = None
        except ValueError:
            self.platform = None

    def connect_camera(self):
        if self.camera is not None:
            self.camera.close()
            self.camera = None
            self.camera_sample = None
            self.preview.configure(text="相机未连接", image="")
            self.camera_button.configure(text="连接相机")
            return
        self.camera = CameraWorker(self.args.camera)
        self.camera.start()
        self.camera_button.configure(text="断开相机")
        self.view_tabs.select(self.preview)

    def _settings(self, mode):
        if mode == "lift":
            return dict(lift_mm=number(self.lift_mm.get(), "升降位移", True),
                        lift_speed_mm_s=number(self.lift_speed.get(), "升降速度"))
        pattern = PATTERNS[self.pattern.get()]
        return dict(ball_pattern=pattern, ball_speed_m_s=number(self.ball_speed.get(), "目标速度") / 1000,
                    circle_radius_m=number(self.radius.get(), "小圆半径") / 1000 if pattern == "circle" else None)

    def start(self, mode):
        if self.closing or self.simulation is not None or self.live is not None or self.pending is not None:
            return
        try:
            settings = self._settings(mode)
            self.min_clearance = None
            if self.view.get() == SIM_VIEW:
                self.simulation = self.motion.Simulation(self.platform_path, mode=mode, **settings)
                self.sample = self.simulation.snapshot()
                self.notice.set("")
                return
            if not self._live_ready(mode):
                raise ValueError("联动需要六路就绪、实测几何和实时传感器反馈")
            if mode == "ball":
                if not math.isclose(self.camera_sample.ball_radius_m, self.config["ball"]["ball_radius_m"],
                                    rel_tol=0, abs_tol=0.0001):
                    raise ValueError("相机标定与盘面配置的小球半径不一致")
                self.motion.BallController.from_config(
                    self.config, settings["ball_pattern"], require_measured=True,
                    speed_m_s=settings["ball_speed_m_s"], circle_radius_m=settings["circle_radius_m"])
            if not self.link.enable():
                raise ValueError("六路状态刚刚改变，请检查连接与就绪状态")
            self.pending = mode, settings, time.monotonic()
            self.notice.set("")
        except (OSError, ValueError, RuntimeError, KeyError) as error:
            self.live = None
            self.notice.set(str(error))

    def stop(self):
        if self.simulation is not None:
            self.simulation.stop()
        keyboard = self.keyboard_panel
        if self.link is not None and keyboard.control.link is self.link:
            keyboard.control.stop(disarm=True)
        elif self.link is not None:
            self.link.stop()
        keyboard.suspend()
        self.live = self.pending = None

    def _live_ready(self, mode):
        if self.view.get() != CLOSED_VIEW or self.link is None:
            return False
        near_level = self.imu is not None and max(abs(self.imu.roll_rad), abs(self.imu.pitch_rad)) <= math.radians(0.5)
        return (not self.closing and self.live is None and self.pending is None
                and bool(self.sample.get("ready")) and self.platform is not None
                and near_level and (mode != "ball" or self.camera_sample is not None
                                    and self.camera_sample.fresh() and self.camera_sample.velocity_m_s is not None))

    def _camera_update(self, paint):
        if self.camera is None:
            return
        sample, error = self.camera.snapshot()
        self.camera_sample = sample
        if error:
            self.preview.configure(text=error, image="")
        elif sample is not None and time.monotonic() - sample.captured_s > 0.15:
            self.preview.configure(text="相机画面已过期", image="")
        elif paint and sample is not None and sample is not self.camera_frame:
            self.camera_frame = sample
            self.photo = tk.PhotoImage(data=sample.preview_ppm, format="PPM")
            self.preview.configure(image=self.photo, text="")

    def _real_pose(self):
        self.imu = read_imu(self.args.imu)
        self.pose = None
        if self.platform is None:
            return
        rows = self.sample.get("boards", ())
        if len(rows) != 6 or not all(row.get("connected") and row.get("feedback_valid")
                                    and row.get("length_mm") is not None for row in rows):
            return
        previous = self.fk_previous if self.fk_previous is not None else self.platform.home
        pose, residual, _ = self.platform.forward(
            [row["length_mm"] / 1000 for row in sorted(rows, key=lambda row: row["slot"])], previous)
        if pose is not None and residual <= 0.001:
            self.pose = self.fk_previous = pose

    def update(self):
        self.update_timer = None
        if self.closing:
            return
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.04)
        self.last_tick = now
        paint = now - self.last_draw >= 0.06
        self._camera_update(paint)
        if self.view.get() == SIM_VIEW:
            if self.simulation is not None:
                self.sample = self.simulation.step(dt)
                phase = self.sample["status"]
                if phase in {"complete", "stopped", "fault"}:
                    self.simulation = None
        elif self.view.get() in OPEN_VIEWS:
            if self.link is not None:
                try:
                    sample = self.link.snapshot()
                    if not isinstance(sample, dict) or not isinstance(sample.get("boards"), (list, tuple)):
                        raise ValueError("板卡回读缺失")
                    self.sample = sample
                except Exception as error:
                    self.sample = {"reason": f"读取开环状态失败 · {error}"}
            self.keyboard_panel.tick(self.link, self.sample)
        elif self.link is not None:
            self.sample = self.link.snapshot()
            self._real_pose()
            try:
                if self.pending is not None:
                    mode, settings, requested = self.pending
                    if self.sample["state"] == "running":
                        if self.pose is None or self.imu is None:
                            raise ValueError("已请求停止，启动反馈未就绪")
                        self.live = LiveMotion(self, mode, settings)
                        self.pending = None
                    elif self.sample["state"] == "fault" or now - requested > 3:
                        raise ValueError("六路启用未确认")
                if self.live is not None:
                    self.live.update(now)
            except (ValueError, RuntimeError) as error:
                self.stop()
                self.notice.set(str(error))
        if paint:
            self.last_draw = now
            self.redraw()
        self.update_timer = self.root.after(20, self.update)

    def redraw(self):
        view = self.view.get()
        if view == SIM_VIEW:
            self._sim_view()
        elif view in OPEN_VIEWS:
            self.open_panel.paint(self.sample)
            self.single_panel.paint(self.sample)
            self.keyboard_panel.paint()
        else:
            self._hardware_view()
        self.lift_button.state(["!disabled"] if self._button_ready("lift") else ["disabled"])
        self.ball_button.state(["!disabled"] if self._button_ready("ball") else ["disabled"])
        self.camera_button.state(["!disabled"] if view == CLOSED_VIEW and self.link is not None else ["disabled"])
        single_tab = view in OPEN_VIEWS and self.open_tabs.select() == str(self.single_panel)
        keyboard_tab = view in OPEN_VIEWS and self.open_tabs.select() == str(self.keyboard_panel)
        single_stop = bool(self.sample.get("run_serial")) if self.sample.get("busy") else single_tab
        self.stop_button.configure(text="停止单杆" if view in OPEN_VIEWS and single_stop and not keyboard_tab
                                   else "全组停止")
        configuring = (self.provisioning is not None or self.closing or self.sample.get("busy")
                       or self.keyboard_panel.control.interlocked)
        self.network_setup_button.state(("disabled",) if configuring else ("!disabled",))
        self.fault_history_button.configure(text="故障记录 · 保存失败" if self.fault_history.error else "故障记录")
        self.fault_history_button.state(("disabled",) if configuring else ("!disabled",))
        self.stop_button.state(["!disabled"] if self.link is not None or view == SIM_VIEW else ["disabled"])

    def _button_ready(self, mode):
        if self.view.get() == SIM_VIEW:
            return not self.closing and self.simulation is None
        return bool(self._live_ready(mode))

    def _sim_view(self):
        s = self.sample
        if not s:
            return
        self._metric(s["height_m"], s["roll_rad"], s["pitch_rad"], self._minimum(s["edge_clearance_m"]))
        self.status.set(f"{PHASES.get(s['status'], s['status'])}  {s.get('message', '')}")
        for slot, (target, actual) in enumerate(zip(s["target_lengths_m"], s["actual_lengths_m"]), 1):
            self.table.item(str(slot), values=(slot, "仿真", "模拟反馈", formatted(target * 1000),
                                              formatted(actual * 1000), "—", PHASES.get(s["status"], s["status"])))
        self._draw(s["contour_m"], s["ball_path_m"], s["ball_xy_m"], s["target_ball_xy_m"], s["laps"])

    def _hardware_view(self):
        s = self.sample
        boards = s.get("boards", ())
        usb = self.view.get() == USB_VIEW
        connection = "USB 自动连接" if usb else "实机网口"
        registered = sum(bool(row.get("serial")) for row in boards)
        connected = sum(bool(row.get("connected")) for row in boards)
        phase = s.get("state", "idle")
        self.summary.set(f"{VERSION}  ·  {connection}  ·  已登记 {registered}/6  ·  已连接 {connected}/6  ·  "
                         + ("可联动" if self._live_ready("lift") else
                            PHASES[phase] if phase in ("preparing", "running", "stopping") else "只读 / 待验收"))
        detail = s.get("reason", "")
        if not detail and phase == "idle":
            if connected < 6:
                detail = "等待六路板卡连接"
            elif self.platform is None:
                detail = "实测平台几何、关节和动态标定未齐备"
            elif self.imu is None:
                detail = "等待实时 IMU 姿态"
        if s.get("unregistered"):
            detail += "  待登记 USB 板卡 · " + "、".join(s["unregistered"])
        self.status.set(f"{PHASES.get(phase, phase)}  {detail}")
        by_slot = {row["slot"]: row for row in boards}
        for slot in range(1, 7):
            row = by_slot.get(slot, {})
            link = "—"
            if row:
                link = ("已连接 USB" if usb else "已连接") if row["connected"] else (
                    "未连接" if row["serial"] else "待登记")
            health = row.get("fault") or ("反馈有效" if row.get("feedback_valid") else "等待位置反馈")
            if row.get("transport_detail"):
                health = f"{health} · {row['transport_detail']}"
            self.table.item(str(slot), values=(slot, row.get("serial") or "—", link,
                                              formatted(row.get("target_mm")), formatted(row.get("length_mm")),
                                              formatted(row.get("velocity_mm_s")), health))
        command = self.live.ball_command if self.live is not None else None
        self._metric(self.pose.position[2] if self.pose is not None else None,
                     self.imu.roll_rad if self.imu else None, self.imu.pitch_rad if self.imu else None,
                     self._minimum(command.clearance_m if command is not None else None))
        if command is not None:
            controller = self.live.ball
            ball = self.camera_sample.xy_m if self.camera_sample and self.camera_sample.fresh() else None
            self._draw(controller.outline_m, controller.path_m, ball, command.target_m, command.laps)
        else:
            self._draw((), (), None, None, 0)

    def _metric(self, height, roll, pitch, clearance):
        values = (None if height is None else 1000 * height,
                  None if roll is None else math.degrees(roll),
                  None if pitch is None else math.degrees(pitch),
                  None if clearance is None else 1000 * clearance)
        for variable, value in zip(self.stat_vars, values):
            variable.set(formatted(value))

    def _minimum(self, clearance):
        if clearance is not None and math.isfinite(clearance):
            self.min_clearance = clearance if self.min_clearance is None else min(self.min_clearance, clearance)
        return self.min_clearance

    def _draw(self, contour, route, ball, target, laps):
        canvas = self.canvas
        canvas.delete("all")
        width, height = canvas.winfo_width(), canvas.winfo_height()
        if not len(contour):
            canvas.create_text(width / 2, height / 2, text="等待盘面轨迹", fill="#d3e5e7")
            return
        largest = max(abs(component) for point in contour for component in point)
        scale = max(1, min(width, height) - 36) / (2 * largest)

        def point(xy):
            return width / 2 + scale * xy[0], height / 2 - scale * xy[1]

        def vertices(points):
            return [value for xy in points for value in point(xy)]

        canvas.create_polygon(vertices(contour), outline="#89a5ad", fill="#254958", width=2)
        if len(route) > 1:
            canvas.create_line(vertices([*route, route[0]]), fill="#91dfd1", dash=(4, 4), width=2)
        for position, radius, fill in ((target, 4, "#9ef3dd"), (ball, 8, "#f9ca82")):
            if position is not None:
                x, y = point(position)
                canvas.create_oval(x - radius, y - radius, x + radius, y + radius, fill=fill, outline="")
        if len(route) > 1:
            canvas.create_text(13, 13, anchor="nw", text=f"完成 {laps} 圈", fill="#d3e5e7")

    def close(self):
        self.keyboard_panel.suspend()
        if self.provisioning is not None:
            self.provisioning.close()
            return
        if self.closing:
            return
        self.closing = True
        if self.update_timer is not None:
            self.root.after_cancel(self.update_timer)
            self.update_timer = None
        if self.camera is not None:
            self.camera.close()
        self.stop()
        active = self.link
        retiring = self.retiring_thread
        if active is not None:
            # An in-flight native clear has its own subprocess deadline. Keep
            # the host alive for it to finish or kill and reap the child.
            open_state = active.snapshot() if self.active_view in OPEN_VIEWS else {}
            active.close()
            retiring = active.thread
        else:
            open_state = {}

        def close_window():
            self.usb_monitor.close()
            self.fault_history.close()
            self.root.destroy()

        if retiring is not None and retiring.is_alive():
            wait_for_io = max(CLEAR_COMMAND_TIMEOUT if open_state.get("clearing") else 0,
                              USB_FAULT_TIMEOUT if open_state.get("diagnosing") else 0)
            deadline = time.monotonic() + 1.5 + wait_for_io
            def finish():
                if not retiring.is_alive() or time.monotonic() >= deadline:
                    close_window()
                else:
                    self.root.after(20, finish)

            finish()
        else:
            close_window()


class LiveMotion:
    """Create grouped rod targets from current measured platform state."""

    def __init__(self, app, mode, settings):
        import numpy as np

        self.app, self.mode = app, mode
        self.origin = self.last = None
        self.pose = app.pose
        self.last_pose = self.pose
        rows = sorted(app.sample["boards"], key=lambda row: row["slot"])
        self.last_lengths = np.asarray([row["length_mm"] / 1000 for row in rows], dtype=float)
        self.last_velocity = self.last_lengths * 0
        self.ball_command = None
        self.leveling = False
        if mode == "lift":
            self.trajectory = app.motion.level_trajectory(
                app.platform, **settings, initial_pose=self.pose)
            self.heights = [self.trajectory.pose(i).position[2] for i in range(len(self.trajectory.times))]
        else:
            self.ball = app.motion.BallController.from_config(
                app.config, settings["ball_pattern"], require_measured=True,
                speed_m_s=settings["ball_speed_m_s"], circle_radius_m=settings["circle_radius_m"])

    def update(self, now):
        from scipy.spatial.transform import Rotation
        import numpy as np

        app = self.app
        phase = app.sample.get("state")
        if self.origin is None:
            self.origin = self.last = now
            app.link.set_lengths(self.last_lengths * 1000)
            return
        if phase != "running" or app.pose is None or app.imu is None:
            raise ValueError("平台反馈或姿态丢失，已请求全组停止")
        dt = now - self.last
        if dt <= 0:
            return
        if dt >= 0.1:
            raise ValueError("执行周期延迟，已请求全组停止")
        self.last = now
        elapsed = now - self.origin
        _, _, yaw = Rotation.from_matrix(self.pose.rotation).as_euler("xyz")
        if self.mode == "lift":
            times = self.trajectory.times
            position = self.pose.position.copy()
            position[2] = np.interp(elapsed, times, self.heights)
            desired = np.zeros(2)
        else:
            position = self.pose.position
            s = app.camera_sample
            self.ball_command = self.ball.step(
                elapsed, s.xy_m if s is not None else None, s.velocity_m_s if s is not None else None,
                age_s=now - s.captured_s if s is not None else math.inf)
            if self.ball_command.status in {"vision_lost", "outside"}:
                self.leveling = True
                app.notice.set("视觉反馈丢失或小球越界，正在回水平")
            desired = np.zeros(2) if self.leveling else np.array((self.ball_command.roll_rad, self.ball_command.pitch_rad))
        present = np.array((app.imu.roll_rad, app.imu.pitch_rad))
        target_rpy = np.r_[desired + np.clip(0.4 * (desired - present), -0.01, 0.01), yaw]
        old_rpy = Rotation.from_matrix(self.last_pose.rotation).as_euler("xyz")
        rpy = old_rpy + np.clip(target_rpy - old_rpy, -0.25 * dt, 0.25 * dt)
        rotation = Rotation.from_euler("xyz", rpy).as_matrix()
        pose, target, speeds = self._bounded_pose(position, rotation, dt)
        self.last_pose, self.last_lengths, self.last_velocity = pose, target, speeds
        app.link.set_lengths(target * 1000, speeds * 1000)
        if self.leveling and np.max(np.abs(present)) <= math.radians(0.3):
            app.stop()
            app.notice.set("平台已回水平，滚球停止")
        if self.mode == "lift" and elapsed >= self.trajectory.times[-1]:
            rows = app.sample["boards"]
            if (abs(app.pose.position[2] - self.heights[-1]) <= 0.001 and
                    np.max(np.abs(present)) <= math.radians(0.5) and
                    all(row["velocity_mm_s"] is not None and abs(row["velocity_mm_s"]) <= 0.15 for row in rows)):
                app.stop()
                app.notice.set("平稳到位，已请求全组停止")
            elif elapsed >= self.trajectory.times[-1] + 2.0:
                raise ValueError("目标高度未确认，已请求全组停止")

    def _bounded_pose(self, position, rotation, dt):
        from scipy.spatial.transform import Rotation
        import numpy as np

        app = self.app
        pose = app.motion.Pose(position, rotation)
        problem = app.platform.pose_problem(pose)
        if problem:
            raise ValueError(f"已请求停止，位姿超出可用范围：{problem}")
        previous = self.last_pose
        angle = Rotation.from_matrix(rotation @ previous.rotation.T).as_rotvec()
        for weight in np.linspace(1, 0, 17):
            candidate = app.motion.Pose(
                previous.position + weight * (position - previous.position),
                Rotation.from_rotvec(weight * angle).as_matrix() @ previous.rotation)
            if app.platform.pose_problem(candidate):
                continue
            target = app.platform.inverse(candidate)
            speeds = (target - self.last_lengths) / dt
            if (np.all(np.abs(speeds) <= app.platform.vmax) and
                    np.all(np.abs(speeds - self.last_velocity) <= app.platform.amax * dt)):
                return candidate, target, speeds
        raise ValueError("无法在六杆速度和加速度范围内跟踪位姿，已请求全组停止")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--platform", type=Path, help="实测几何或离线仿真配置")
    parser.add_argument("--boards", default=APP_DIR / "boards.json", type=Path)
    parser.add_argument("--calibration", default=APP_DIR / "platform_calibration.json", type=Path)
    parser.add_argument("--camera", default=APP_DIR / "camera_calibration.json", type=Path)
    parser.add_argument("--imu", default=APP_DIR / "imu.json", type=Path)
    parser.add_argument("--smoke-test", action="store_true")
    args = parser.parse_args(argv)
    root = tk.Tk()
    try:
        app = DesktopApp(root, args)
        if args.smoke_test:
            root.update()
            assert VERSION in root.title()
            assert len(app.table.get_children()) == 6
            for mode in ("lift", "ball"):
                app.start(mode)
                assert app.simulation is not None
                for _ in range(5):
                    app.sample = app.simulation.step(0.02)
                app.redraw()
                app.stop()
                app.simulation = None
            app.view.set(CLOSED_VIEW)
            assert not app._button_ready("lift")
            assert not app._button_ready("ball")
            app.view.set(USB_VIEW)
            app._select_layout()
            app.redraw()
            assert "USB 自动连接" in app.summary.get()
            assert app.lift_button.instate(["disabled"])
            assert app.ball_button.instate(["disabled"])
            assert app.open_panel.start_button.instate(["disabled"])
            assert not app.open_panel.monitor_frame.winfo_manager()
            assert app.open_tabs.winfo_manager() == "pack" and not app.motion_panel.winfo_manager()
            assert app.open_tabs.select() == str(app.open_panel)
            assert str(app.keyboard_panel) in app.open_tabs.tabs()
            assert not app.keyboard_panel.control.armed
            assert app.keyboard_panel.enable_button.instate(["disabled"])
            app.open_tabs.select(app.single_panel)
            app.redraw()
            assert app.single_panel.start_button.instate(["disabled"])
            assert app.single_panel.clear_button.instate(["disabled"])
            assert app.single_panel.rl_button.instate(["!disabled"])
            assert app.network_setup_button.winfo_manager() == ""
            assert app.stop_button.cget("text") == "停止单杆"
            app.view.set(ETHERNET_VIEW)
            app._select_layout()
            app.redraw()
            assert "TCP 自动连接" in app.summary.get()
            assert app.network_setup_button.winfo_manager() == "grid"
            assert app.network_setup_button.instate(["!disabled"])
            assert app.open_tabs.winfo_manager() == "pack"
            assert app.open_panel.monitor_frame.winfo_manager() == "grid"
            assert not app.open_panel.monitor_enabled.get()
            assert app.single_panel.clear_button.instate(["disabled"])
            app.close()
            print("FOC-stewart Tk simulation smoke passed")
        else:
            root.mainloop()
    except (ImportError, OSError, ValueError) as error:
        root.destroy()
        print(error, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
