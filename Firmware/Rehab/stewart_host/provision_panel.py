"""USB commissioning dialog for board configuration."""

from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import tkinter as tk
from tkinter import messagebox, ttk

from open_loop_panel import save_settings
from provision_profiles import bind_slot, check_slot, historical_profile, registered_slot
from usb_provision import adopt_board_rl, discover_usb_boards, read_usb_board, save_usb_board, verify_tcp_board


REGEN_CURRENT_PRESET = "-0.1"


class ProvisionDialog(tk.Toplevel):
    def __init__(self, app, *, network, preferred_serial=""):
        super().__init__(app.root)
        self.app = app
        self.preferred_serial = preferred_serial
        self.settings_path = Path(app.args.boards)
        self.ready = False
        self.future = None
        self.waiting = None
        self.board = None
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="stewart-provision")
        self.title("通过 USB 配置板卡")
        self.transient(app.root)
        self.protocol("WM_DELETE_WINDOW", self.close)

        self.serial = tk.StringVar()
        self.resistance = tk.StringVar()
        self.inductance = tk.StringVar()
        self.slot = tk.StringVar()
        self.write_rl = tk.BooleanVar(value=not network)
        self.write_network = tk.BooleanVar(value=network)
        self.write_undervoltage = tk.BooleanVar(value=False)
        self.write_overvoltage = tk.BooleanVar(value=False)
        self.write_negative_current = tk.BooleanVar(value=False)
        self.write_brake = tk.BooleanVar(value=False)
        self.brake_enabled = tk.BooleanVar(value=False)
        self.brake_resistance = tk.StringVar()
        self.undervoltage = tk.StringVar()
        self.overvoltage = tk.StringVar()
        self.negative_current = tk.StringVar(value=REGEN_CURRENT_PRESET)
        self.bus_status = tk.StringVar(value="等待读取板卡")
        self.current = tk.StringVar(value="等待读取板卡")
        self.source = tk.StringVar()
        self.target_ip = tk.StringVar(value="—")
        self.storage = tk.StringVar(value="尚未确认 NVM")
        self.phy = tk.StringVar(value="等待 PHY 状态")
        self.tcp = tk.StringVar(value="等待 TCP 验证")
        self.note = tk.StringVar(value="逐块接 USB。可仅使用 USB 供电。")
        self._layout()
        for var in (self.write_rl, self.write_network, self.write_undervoltage, self.write_overvoltage,
                    self.write_negative_current, self.write_brake, self.slot):
            var.trace_add("write", self._change_fields)
        self._change_fields()
        self.grab_set()

    def _layout(self):
        container = ttk.Frame(self, padding=18)
        container.pack(fill="both", expand=True)
        container.columnconfigure(1, weight=1)

        ttk.Label(container, text="USB 板卡序列号").grid(row=0, column=0, sticky="w", padx=(0, 10))
        self.picker = ttk.Combobox(container, textvariable=self.serial, state="readonly", width=18)
        self.picker.grid(row=0, column=1, sticky="w")
        self.picker.bind("<<ComboboxSelected>>", lambda _: self._selected())
        self.scan_button = ttk.Button(container, text="重新扫描", command=self.scan)
        self.scan_button.grid(row=0, column=2, sticky="e")
        self.read_button = ttk.Button(container, text="读取板卡", command=self.read)
        self.read_button.grid(row=0, column=3, padx=(8, 0), sticky="e")
        ttk.Label(container, textvariable=self.current, wraplength=610).grid(
            row=1, column=0, columnspan=4, sticky="w", pady=(8, 12))

        self.rl_toggle = ttk.Checkbutton(container, text="写入 R/L", variable=self.write_rl)
        self.rl_toggle.grid(row=2, column=0, sticky="w")
        rl_fields = ttk.Frame(container)
        rl_fields.grid(row=2, column=1, columnspan=3, sticky="w")
        ttk.Label(rl_fields, text="R (Ω)").pack(side="left")
        self.rl_r = ttk.Entry(rl_fields, width=12, textvariable=self.resistance)
        self.rl_r.pack(side="left", padx=(5, 16))
        ttk.Label(rl_fields, text="L (mH)").pack(side="left")
        self.rl_l = ttk.Entry(rl_fields, width=12, textvariable=self.inductance)
        self.rl_l.pack(side="left", padx=(5, 0))
        ttk.Label(container, textvariable=self.source, wraplength=610).grid(
            row=3, column=0, columnspan=4, sticky="w", pady=(5, 12))

        self.net_toggle = ttk.Checkbutton(container, text="写入网口通道", variable=self.write_network)
        self.net_toggle.grid(row=4, column=0, sticky="w")
        self.slot_picker = ttk.Combobox(container, textvariable=self.slot, values=tuple(range(1, 7)),
                                        state="readonly", width=6)
        self.slot_picker.grid(row=4, column=1, sticky="w")
        ttk.Label(container, textvariable=self.target_ip).grid(row=4, column=2, columnspan=2, sticky="e")

        bus = ttk.LabelFrame(container, text="母线保护", padding=9)
        bus.grid(row=5, column=0, columnspan=4, sticky="ew", pady=(14, 0))
        ttk.Label(bus, textvariable=self.bus_status, justify="left").grid(
            row=0, column=0, columnspan=5, sticky="w", pady=(0, 6))
        self.uv_toggle = ttk.Checkbutton(bus, text="写入欠压 (V)", variable=self.write_undervoltage)
        self.uv_toggle.grid(row=1, column=0, sticky="w")
        self.uv_entry = ttk.Entry(bus, width=8, textvariable=self.undervoltage)
        self.uv_entry.grid(row=1, column=1, padx=(5, 12))
        self.ov_toggle = ttk.Checkbutton(bus, text="写入过压 (V)", variable=self.write_overvoltage)
        self.ov_toggle.grid(row=1, column=2, sticky="w")
        self.ov_entry = ttk.Entry(bus, width=8, textvariable=self.overvoltage)
        self.ov_entry.grid(row=1, column=3, padx=(5, 12))
        self.bus_preset = ttk.Button(bus, text="填入 24 V 台架值", command=self._fill_bus_preset)
        self.bus_preset.grid(row=1, column=4, sticky="w")
        regen = ttk.Frame(bus)
        regen.grid(row=2, column=0, columnspan=5, sticky="w", pady=(6, 0))
        self.regen_toggle = ttk.Checkbutton(regen, text="写入母线回生电流下限 (A)",
                                            variable=self.write_negative_current)
        self.regen_toggle.pack(side="left")
        self.regen_entry = ttk.Entry(regen, width=8, textvariable=self.negative_current)
        self.regen_entry.pack(side="left", padx=(5, 0))

        brake = ttk.Frame(bus)
        brake.grid(row=3, column=0, columnspan=5, sticky="w", pady=(6, 0))
        self.brake_toggle = ttk.Checkbutton(brake, text="写入制动电阻配置", variable=self.write_brake)
        self.brake_toggle.pack(side="left")
        ttk.Label(brake, text="阻值 (Ω)").pack(side="left", padx=(12, 0))
        self.brake_entry = ttk.Entry(brake, width=8, textvariable=self.brake_resistance)
        self.brake_entry.pack(side="left", padx=(5, 12))
        self.brake_enable = ttk.Checkbutton(brake, text="启用制动电阻", variable=self.brake_enabled)
        self.brake_enable.pack(side="left")

        states = ttk.LabelFrame(container, text="验证状态", padding=9)
        states.grid(row=6, column=0, columnspan=4, sticky="ew", pady=(14, 8))
        for label, var in (("NVM", self.storage), ("PHY", self.phy), ("TCP", self.tcp)):
            line = ttk.Frame(states)
            line.pack(fill="x", pady=2)
            ttk.Label(line, width=6, text=label).pack(side="left", anchor="n")
            ttk.Label(line, textvariable=var, wraplength=520, justify="left").pack(side="left", anchor="w")
        ttk.Label(container, textvariable=self.note, wraplength=610, justify="left").grid(
            row=7, column=0, columnspan=4, sticky="w", pady=(3, 10))
        self.close_button = ttk.Button(container, text="关闭", command=self.close)
        self.close_button.grid(row=8, column=0, sticky="w")
        self.adopt_button = ttk.Button(container, text="使用板内 R/L", command=self.adopt_rl)
        self.adopt_button.grid(row=8, column=1, sticky="w", padx=(8, 8))
        self.tcp_button = ttk.Button(container, text="验证网口", command=self.test_tcp)
        self.tcp_button.grid(row=8, column=2, sticky="e")
        self.save_button = ttk.Button(container, text="写入并保存", style="Start.TButton", command=self.save)
        self.save_button.grid(row=8, column=3, padx=(8, 0), sticky="e")

    def start(self):
        self.waiting = None
        retiring = self.app.retiring_thread
        if retiring is not None and retiring.is_alive():
            self.waiting = self.after(40, self.start)
            return
        self.ready = True
        self.scan()

    @property
    def settings(self):
        config = json.loads(self.settings_path.read_text(encoding="utf-8-sig"))
        if not isinstance(config, dict):
            raise ValueError("板卡登记文件的格式无效")
        return config

    def _change_fields(self, *_):
        idle = self.ready and self.future is None
        have_board = idle and self.board is not None and self.board["serial"] == self.serial.get()
        board_idle = have_board and self._board_idle()
        write_uv = self.write_undervoltage.get()
        write_ov = self.write_overvoltage.get()
        write_regen = self.write_negative_current.get()
        write_brake = self.write_brake.get()
        options = self.write_rl.get() or self.write_network.get() or write_uv or write_ov or write_regen or write_brake
        for widget, enabled in (
                (self.scan_button, idle), (self.picker, idle), (self.read_button, idle and bool(self.serial.get())),
                (self.rl_toggle, have_board), (self.net_toggle, have_board),
                (self.rl_r, have_board and self.write_rl.get()), (self.rl_l, have_board and self.write_rl.get()),
                (self.slot_picker, have_board and self.write_network.get()),
                (self.uv_toggle, have_board), (self.ov_toggle, have_board),
                (self.uv_entry, have_board and write_uv), (self.ov_entry, have_board and write_ov),
                (self.regen_toggle, have_board), (self.regen_entry, have_board and write_regen),
                (self.brake_toggle, have_board), (self.brake_entry, have_board and write_brake),
                (self.brake_enable, have_board and write_brake),
                (self.bus_preset, have_board),
                (self.save_button, board_idle and options),
                (self.adopt_button, board_idle),
                (self.tcp_button, have_board and self.board["slot"] in range(1, 7)),
                (self.close_button, self.future is None)):
            widget.state(("!disabled",) if enabled else ("disabled",))
        slot = self.slot.get()
        self.target_ip.set(f"192.168.11.{20 + int(slot)}:39400" if slot in tuple("123456") else "—")

    def _board_idle(self):
        board = self.board
        return (board is not None and board["serial"] == self.serial.get() and board["axis_state"] == 1
                and not board["pwm_enabled"] and not board["owner"] and not board["pending_state"])

    def _fill_bus_preset(self):
        self.undervoltage.set("8")
        self.overvoltage.set("28")
        self.write_undervoltage.set(True)
        self.write_overvoltage.set(True)
        self.note.set("已填入欠压 8 V、过压 28 V。核对勾选项后点「写入并保存」。")

    def _run(self, action, complete, waiting, failed=None):
        if not self.ready or self.future is not None:
            return
        self.note.set(waiting)
        self.future = self.executor.submit(action)
        self._change_fields()
        self.after(40, self._finish, complete, failed)

    def _finish(self, complete, failed):
        if not self.future.done():
            self.after(40, self._finish, complete, failed)
            return
        future, self.future = self.future, None
        try:
            complete(future.result())
        except (OSError, RuntimeError, ValueError, TypeError, KeyError, ImportError) as error:
            if failed is not None:
                failed()
            self.note.set(str(error))
        finally:
            self._change_fields()

    def _selected(self):
        self.board = None
        self.current.set("等待读取板卡")
        self.source.set("")
        self.resistance.set("")
        self.inductance.set("")
        self.write_undervoltage.set(False)
        self.write_overvoltage.set(False)
        self.write_negative_current.set(False)
        self.write_brake.set(False)
        self.brake_enabled.set(False)
        self.brake_resistance.set("")
        self.undervoltage.set("")
        self.overvoltage.set("")
        self.negative_current.set(REGEN_CURRENT_PRESET)
        self.bus_status.set("等待读取板卡")
        self.slot.set("")
        self.storage.set("尚未确认 NVM")
        self.phy.set("等待 PHY 状态")
        self.tcp.set("等待 TCP 验证")
        self._change_fields()

    def scan(self):
        self.serial.set("")
        self.picker.configure(values=())
        self._selected()

        def complete(serials):
            if len(serials) != 1:
                self.note.set("请只接一块板卡的 USB，再点「重新扫描」。" if serials else "未发现板卡，请检查 USB 数据线。")
                return
            serial, = serials
            if self.preferred_serial and serial != self.preferred_serial:
                self.note.set(f"单杆页选中 {self.preferred_serial}，USB 检测到 {serial}。请连接选中的板卡。")
                return
            self.picker.configure(values=serials)
            self.serial.set(serial)
            self.note.set("已发现板卡。点「读取板卡」核对序列号和参数。")

        self._run(discover_usb_boards, complete, "正在扫描 USB 板卡…")

    def read(self):
        serial = self.serial.get()
        if not serial:
            return
        settings = self._settings()
        if settings is None:
            return
        self._selected()

        def action():
            if discover_usb_boards() != (serial,):
                raise RuntimeError("USB 板卡已变化，请逐块接入并重新扫描")
            return read_usb_board(serial, settings.get("firmware_repo"))

        def complete(board):
            self._show_board(board, update_threshold_inputs=True)
            profile = historical_profile(settings, serial)
            if profile:
                self.resistance.set(format(profile["resistance_ohm"], ".9g"))
                self.inductance.set(format(profile["inductance_mh"], ".9g"))
                self.source.set(f"历史参考来源 {profile['source_serial']} · {profile['status']}")
            else:
                self.resistance.set(format(board["resistance_ohm"], ".9g"))
                self.inductance.set(format(board["inductance_mh"], ".9g"))
                self.source.set("板内当前值。可在此填入已确认的历史 R/L。")
            suggested = registered_slot(settings, serial) or board["slot"]
            self.slot.set(str(suggested) if suggested in range(1, 7) else "")
            self.note.set("可直接采用读回的板内 R/L，或勾选要另行写入的参数。")

        self._run(action, complete, "正在通过 USB 读取板卡…")

    def _show_board(self, board, *, update_threshold_inputs=False):
        self.board = board
        state = "IDLE" if board["axis_state"] == 1 else str(board["axis_state"])
        pwm = "开启" if board["pwm_enabled"] else "关闭"
        pre_calibrated = "启用" if board["pre_calibrated"] else "关闭"
        calibrated = "有效" if board["calibrated"] else "未就绪"
        self.current.set(f"板卡 {board['serial']} · 通道 {board['slot']} · {state} · PWM {pwm}\n"
                         f"板内 R {board['resistance_ohm']:.9g} Ω / L {board['inductance_mh']:.9g} mH · "
                         f"方向 {board['direction']} · 预校准 {pre_calibrated} · 校准状态 {calibrated}")
        uv, ov = board["undervoltage_v"], board["overvoltage_v"]
        brake_state = "启用" if board["brake_enabled"] else "关闭"
        brake_armed = "就绪" if board["brake_armed"] else "未就绪"
        brake_resistance = board["brake_resistance_ohm"]
        self.bus_status.set(f"板端母线读数 {board['voltage']:.2f} V · 板内欠压 {uv:.9g} V · 板内过压 {ov:.9g} V\n"
                            f"板内母线回生电流下限 {board['negative_current_a']:g} A\n"
                            f"板内制动电阻 {brake_resistance:.9g} Ω · {brake_state} · 制动回路 {brake_armed}")
        if update_threshold_inputs:
            self.undervoltage.set(format(uv, ".9g"))
            self.overvoltage.set(format(ov, ".9g"))
            self.brake_resistance.set(format(brake_resistance, ".9g"))
            self.brake_enabled.set(board["brake_enabled"])
        self.storage.set("已加载 NVM" if board["config_loaded"] else "NVM 未加载")
        if not board["slot"]:
            self.phy.set("通道未启用")
        else:
            self.phy.set("PHY 已连通" if board["phy_link"] else "PHY 未连通")

    def _settings(self):
        try:
            return self.settings
        except (OSError, ValueError) as error:
            self.note.set(f"无法读取板卡登记 · {error}")
            return None

    def adopt_rl(self):
        if not self.ready or self.future is not None or not self._board_idle():
            return
        settings = self._settings()
        if settings is None:
            return
        board = self.board
        serial = board["serial"]
        resistance = board["resistance_ohm"]
        inductance = board["inductance_mh"]
        if not all(math.isfinite(value) and value > 0 for value in (resistance, inductance)):
            self.note.set("板内 R/L 须为有限正数。请重新读取，或通过「写入 R/L」处理已有数值。")
            return
        direction = board["direction"]
        if direction not in (-1, 0, 1):
            self.note.set("板内方向应为 −1、0 或 1。请核对板卡配置。")
            return
        target_direction = direction or 1
        description = "\n".join((
            f"板卡 {serial}",
            f"采用板内 R {resistance:.9g} Ω / L {inductance:.9g} mH",
            f"方向 {direction} → {target_direction} · 电机预校准启用",
            "该操作直接采用板端回读值。确认后将保存并重启板卡。",
        ))
        if not messagebox.askyesno("使用板内 R/L", description, parent=self):
            return
        self.storage.set("正在保存并重启")
        self.tcp.set("等待 TCP 验证")

        def action():
            if discover_usb_boards() != (serial,):
                raise RuntimeError("USB 板卡已变化，请重新扫描")
            return adopt_board_rl(serial, settings.get("firmware_repo"),
                                  expected_resistance_ohm=resistance, expected_inductance_mh=inductance)

        def complete(after):
            self._show_board(after)
            self.storage.set("已保存 · 重启后读回一致")
            self.note.set("板内 R/L 已确认。电机供电正常后，在「实机网口 → 单杆调试」核对就绪，再手动启动。")

        def failed():
            self.board = None
            self.storage.set("保存结果未确认")
            self.current.set("请重新读取板卡，核对板内 R/L、方向和校准标志。")
            self.bus_status.set("待重新读取母线阈值")

        self._run(action, complete, "正在采用板内 R/L，等待同一板卡重启回读…", failed)

    def save(self):
        serial = self.serial.get()
        if self.board is None or self.board["serial"] != serial or self.future is not None:
            return
        settings = self._settings()
        if settings is None:
            return
        slot = None
        resistance = inductance = None
        undervoltage = overvoltage = None
        negative_current = None
        brake_resistance = brake_enabled = None
        summary = []
        try:
            if self.write_network.get():
                if not self.slot.get():
                    raise ValueError("请选择网口通道 1–6")
                slot = int(self.slot.get())
                check_slot(settings, serial, slot)
                summary.append(f"通道 {slot} · 192.168.11.{20 + slot}:39400")
                if registered_slot(settings, serial) is None:
                    summary.append("板端回读成功后，更新本机板卡登记。")
            if self.write_rl.get():
                resistance, inductance = float(self.resistance.get()), float(self.inductance.get())
                if not all(math.isfinite(value) and value > 0 for value in (resistance, inductance)):
                    raise ValueError("R、L 必须为有限正数")
                summary.append(f"R {resistance:g} Ω / L {inductance:g} mH")
            if self.write_undervoltage.get() or self.write_overvoltage.get():
                old_uv, old_ov = self.board["undervoltage_v"], self.board["overvoltage_v"]
                if self.write_undervoltage.get():
                    undervoltage = float(self.undervoltage.get())
                    summary.append(f"欠压阈值 {old_uv:.9g} V → {undervoltage:.9g} V")
                if self.write_overvoltage.get():
                    overvoltage = float(self.overvoltage.get())
                    summary.append(f"过压阈值 {old_ov:.9g} V → {overvoltage:.9g} V")
                uv = old_uv if undervoltage is None else undervoltage
                ov = old_ov if overvoltage is None else overvoltage
                if not (math.isfinite(ov) and 0 < uv < ov):
                    raise ValueError("阈值须满足 0 < 欠压 < 过压，单位 V")
            if self.write_negative_current.get():
                negative_current = float(self.negative_current.get())
                if not math.isfinite(negative_current) or negative_current > 0:
                    raise ValueError("母线回生电流下限须为有限的非正数，单位 A")
                summary.append(f"母线回生电流下限 {self.board['negative_current_a']:g} A → {negative_current:g} A")
            if self.write_brake.get():
                brake_resistance = float(self.brake_resistance.get())
                if not math.isfinite(brake_resistance) or brake_resistance <= 0:
                    raise ValueError("制动电阻阻值须为有限正数，单位 Ω")
                brake_enabled = self.brake_enabled.get()
                old_state = "启用" if self.board["brake_enabled"] else "关闭"
                new_state = "启用" if brake_enabled else "关闭"
                summary.append(f"制动电阻 {self.board['brake_resistance_ohm']:.9g} Ω、{old_state} → "
                               f"{brake_resistance:.9g} Ω、{new_state}")
        except (ValueError, KeyError, TypeError) as error:
            self.note.set(f"无法写入 · {error}")
            return
        if not summary:
            return
        if negative_current is not None:
            summary.append("请确认供电与母线可吸收回生能量。多板共用母线时按总回生量核对。")
        if brake_enabled:
            summary.append("请确认目标板的制动端子已接好电阻，且填写的阻值与实物一致。")
        description = "\n".join((f"板卡 {serial}", *summary, "",
                                  "将保存当前整份板载配置到 NVM 并重启。重启后核对同一序列号的读回值。"))
        if not messagebox.askyesno("确认写入并保存", description, parent=self):
            return
        self.storage.set("正在写入并重启")
        self.tcp.set("等待 TCP 验证")

        def action():
            if discover_usb_boards() != (serial,):
                raise RuntimeError("USB 板卡已变化，请重新扫描")
            return save_usb_board(serial, settings.get("firmware_repo"), slot=slot,
                                  resistance_ohm=resistance, inductance_mh=inductance,
                                  undervoltage_v=undervoltage, overvoltage_v=overvoltage,
                                  negative_current_a=negative_current, brake_resistance_ohm=brake_resistance,
                                  brake_enabled=brake_enabled)

        def complete(board):
            self._show_board(board, update_threshold_inputs=True)
            saved = board.get("save_performed", True)
            self.storage.set("已保存 · 重启后读回一致" if saved else "已保存 · 通道已经生效")
            self.note.set("配置已确认。保持 USB 供电，接网线后可验证 TCP。")
            if slot is not None:
                try:
                    current = self.settings
                    updated = bind_slot(current, serial, slot)
                    if updated != current:
                        save_settings(self.settings_path, updated)
                except (OSError, ValueError, KeyError, TypeError) as error:
                    self.note.set(f"板内保存已确认，本机登记未更新 · {error}")

        def failed():
            self.board = None
            self.storage.set("保存结果未确认")
            self.current.set("请重新读取板卡，核对实际通道、R/L 和母线保护参数。")
            self.bus_status.set("待重新读取母线保护参数")

        self._run(action, complete, "正在写入，等待 USB 重启和同序列号回读…", failed)

    def test_tcp(self):
        if self.board is None or self.board["slot"] not in range(1, 7):
            return
        settings = self._settings()
        if settings is None:
            return
        serial, slot = self.board["serial"], self.board["slot"]
        self.tcp.set("正在验证…")

        def action():
            if discover_usb_boards() != (serial,):
                raise RuntimeError("请保持同一板卡通过 USB 供电，再验证网口")
            board = read_usb_board(serial, settings.get("firmware_repo"))
            if not board["config_loaded"] or board["slot"] != slot:
                return board, None, "通道配置未生效，请重新核对 NVM"
            if not board["phy_link"]:
                return board, None, "PHY 未连通，请核对网线"
            try:
                return board, verify_tcp_board(serial, slot), ""
            except (OSError, RuntimeError, ValueError) as error:
                return board, None, str(error)

        def complete(outcome):
            board, result, error = outcome
            self._show_board(board)
            if result is None:
                self.tcp.set("TCP 未确认")
                self.note.set(error)
                return
            state = "IDLE" if result["axis_state"] == 1 else str(result["axis_state"])
            pwm = "开启" if result["pwm_enabled"] else "关闭"
            self.tcp.set(f"网口已连通 · {result['host']}:{result['port']} · "
                         f"{result['samples']} 次回读 · {state} · PWM {pwm}")
            if result["open_loop_supported"]:
                self.note.set(f"TCP 已核对通道 {slot} 和序列号 {serial}。")
            else:
                self.note.set("TCP 已连通。此固件支持状态查询，更新后可使用网口开环。")

        self._run(action, complete, "正在核对 PHY、网口身份和连续状态回读…",
                  lambda: self.tcp.set("TCP 未确认"))

    def close(self):
        if self.future is not None:
            self.note.set("正在处理板卡，请等待结果。")
            return
        if self.waiting is not None:
            self.after_cancel(self.waiting)
        self.executor.shutdown(wait=False)
        self.destroy()
        self.app.finish_provisioning()
