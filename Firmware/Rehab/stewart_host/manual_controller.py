"""Transport-neutral operator input for finite open-loop moves."""

from dataclasses import dataclass
from enum import Enum

from motion_profiles import GROUP_ACCELERATION, STEPS, group_timing, make_profile, make_single_profile
from open_loop_contract import (InputGuard, OpenPhase, SINGLE_BACKGROUND_MAX_AGE, SYNC_MAX_AGE,
                                connection_signature, home_signature, now_s, still_readback)


SPEEDS = (10, 20, 30)
MODES = {"P": "姿态偏斜", "M": "空间平移", "J": "单杆调试"}
ACTIVE_PHASES = {"preparing", "scheduled", "running", "stopping"}
IDLE_PHASES = {"idle", "complete", "stopped", "fault"}
BOARD_PHASES = tuple(OpenPhase)


class State(Enum):
    DISARMED = "未授权"
    READY = "可操作"
    ACTIVE = "点动中"
    STOPPING = "等待停机回读"
    BLOCKED = "不可操作"


@dataclass(frozen=True)
class Motion:
    preset: str
    direction: int
    label: str


UP, DOWN = Motion("Z 升降", 1, "上升"), Motion("Z 升降", -1, "下降")
KEYMAP = {
    "P": {"w": Motion("横滚", -1, "前侧降低"), "s": Motion("横滚", 1, "后侧降低"),
          "a": Motion("俯仰", -1, "左侧降低"), "d": Motion("俯仰", 1, "右侧降低"),
          "q": Motion("偏航", 1, "左旋"), "e": Motion("偏航", -1, "右旋"), "r": UP, "f": DOWN},
    "M": {"w": Motion("Y 平移", 1, "前移"), "s": Motion("Y 平移", -1, "后移"),
          "a": Motion("X 平移", -1, "左移"), "d": Motion("X 平移", 1, "右移"), "r": UP, "f": DOWN},
    "J": {"w": Motion("单杆", 1, "伸出"), "s": Motion("单杆", -1, "缩回")},
}
MOTION_KEYS = frozenset().union(*KEYMAP.values())


@dataclass(frozen=True)
class Job:
    number: int
    serial: str
    returning: bool
    slots: tuple


@dataclass(frozen=True)
class Confirmation:
    kind: str
    link: object
    generations: tuple
    job_id: int | None
    home: tuple = ()


class ManualController:
    def __init__(self, config, settings, notify=lambda _message: None, *, clock=now_s):
        self.config, self.settings, self.notify, self.clock = config, settings, notify, clock
        self.mode, self.speed, self.amplitude = "P", SPEEDS[0], STEPS[0]
        self.serial = ""
        self.link = None
        self.sample = {}
        self.context = self.armed = self.single_confirmed = False
        self.state = State.DISARMED
        self.pressed = {}
        self.job = self.confirmation = self.timing = None
        self.waiting_since = None
        self.waiting_slots = ()
        self.last_stop = None
        self.baseline_job = None
        self.generations = ()
        self.problem = ""

    @property
    def selected_slot(self):
        return next((row["slot"] for row in self.settings().get("boards", ())
                     if self.serial and self.serial == row["serial"].upper()), None)

    @property
    def holding(self):
        return bool(self.pressed)

    @property
    def interlocked(self):
        return self.job is not None or self.waiting_since is not None

    @property
    def settings_available(self):
        return (self.link is not None and self._idle(self.sample) and not self.interlocked
                and not self.holding and self.confirmation is None)

    def attach(self, link, serial=""):
        if link is self.link:
            if serial != self.serial:
                self.revoke("选中板卡已更改")
                self.serial = serial
            return
        self.revoke("连接已更改")
        self.link, self.serial = link, serial
        self.sample = {}
        self.job = self.last_stop = self.waiting_since = None
        self.single_confirmed = False
        self.timing = None
        self.pressed.clear()
        self.state = State.DISARMED

    def set_context(self, active):
        if self.context and not active:
            self.revoke("已离开键盘操控或窗口失去焦点")
        self.context = active
        if not active:
            self.pressed.clear()

    def _read(self):
        try:
            snapshot = self.link.snapshot() if self.link is not None else None
            return snapshot if isinstance(snapshot, dict) else {}
        except Exception:
            return {}

    @staticmethod
    def _rows(sample):
        rows = sample.get("boards")
        if not isinstance(rows, (list, tuple)) or not all(
                isinstance(row, dict) and type(row.get("slot")) is int for row in rows):
            return {}
        by_slot = {row["slot"]: row for row in rows}
        return by_slot if len(rows) == 6 and set(by_slot) == set(range(1, 7)) else {}

    def _configured(self):
        return {row["slot"]: row for row in self.settings().get("boards", ()) if row["serial"]}

    def _generations(self, sample):
        return connection_signature(self._rows(sample).values())

    def _fresh(self, row, max_age=SYNC_MAX_AGE):
        when = row.get("read_at_s")
        return type(when) in (float, int) and 0 <= self.clock() - when <= max_age

    @staticmethod
    def _idle(sample):
        return (sample.get("busy") is False and sample.get("stop_confirmed") is True
                and sample.get("diagnosing") is False and sample.get("clearing") is False
                and sample.get("state") in IDLE_PHASES and "job_id" in sample
                and (sample["job_id"] is None or type(sample["job_id"]) is int))

    def _board_problem(self, sample, participants=(), *, single=False):
        rows, configured = self._rows(sample), self._configured()
        if not rows or not configured:
            return "等待板卡登记和回读"
        for slot, row in rows.items():
            board = configured.get(slot)
            if board is None and row.get("serial") == "" and row.get("connected") is False:
                continue
            if board is None or row.get("serial") != board["serial"].upper():
                return f"杆 {slot} 的板卡身份未确认"
            moving = slot in participants
            max_age = SINGLE_BACKGROUND_MAX_AGE if single and not moving else SYNC_MAX_AGE
            if row.get("connected") is not True or not self._fresh(row, max_age):
                return f"杆 {slot} 未连接或回读已过期"
            if (type(row.get("connection_generation")) is not int or type(row.get("tick")) is not int
                    or type(row.get("axis_state")) is not int or type(row.get("armed")) is not bool
                    or type(row.get("quiescent")) is not bool or row.get("fault") != ""
                    or row.get("phase") not in BOARD_PHASES
                    or (row.get("phase") == OpenPhase.FAULT
                        and (row.get("eligible") is not True or not still_readback(row)))):
                return f"杆 {slot} 状态异常 · {row.get('fault') or '状态未确认'}"
            if not moving and not still_readback(row):
                return f"杆 {slot} 未确认待机且 PWM 关闭"
        return ""

    def idle_problem(self, sample):
        if not self._idle(sample):
            return sample.get("reason") or "请等待连接及停机确认"
        return self._board_problem(sample)

    def _ready_problem(self, sample, *, single=False):
        problem = self.idle_problem(sample)
        if problem:
            return problem
        if single:
            row = sample.get("single")
            if not self.selected_slot:
                return "请先选择已登记的物理杆号"
            if (sample.get("single_ready") is not True or not isinstance(row, dict)
                    or row.get("serial") != self.serial
                    or row.get("slot") != self.selected_slot or not self._fresh(row)
                    or not still_readback(row) or row.get("fault") != ""
                    or row.get("connection_generation")
                    != self._rows(sample)[self.selected_slot]["connection_generation"]):
                return "等待选中杆的就绪回读"
        elif sample.get("ready") is not True or len(self._configured()) != 6:
            return "等待六路板卡就绪"
        return ""

    def _observed_stop(self, sample, slots, since=None):
        rows = self._rows(sample)
        return (self._idle(sample) and bool(slots) and all(
            still_readback(rows.get(slot, {})) and self._fresh(rows[slot])
            and (since is None or rows[slot]["read_at_s"] >= since) for slot in slots))

    def _request_stop(self, slots=()):
        if self.link is None or self.waiting_since is not None:
            return
        now = self.clock()
        if not slots and self.last_stop is not None and now - self.last_stop < 0.12:
            return
        self.last_stop = now
        if slots:
            self.waiting_since, self.waiting_slots = now, slots
        try:
            self.link.stop()
        except Exception as error:
            self.armed = False
            self.notify(f"发送停止请求失败 · {error}")

    def stop(self, *, disarm=False, all_tasks=True):
        self.confirmation = None
        if self.job is not None:
            self._request_stop(self.job.slots)
            disarm = True
        elif all_tasks:
            self._request_stop()
        if disarm:
            self.armed = False
        if self.waiting_since is not None:
            self.state = State.STOPPING
        elif disarm:
            self.state = State.DISARMED

    def revoke(self, message=""):
        if message and (self.armed or self.confirmation is not None):
            self.notify(message)
        self.stop(disarm=True, all_tasks=False)

    def observe(self, link, sample=None):
        """Only observations for the currently attached connection can change input state."""
        if link is not self.link:
            return
        sample = self._read() if sample is None else sample
        sample = self.sample = sample if isinstance(sample, dict) else {}
        if self.waiting_since is not None:
            if self._observed_stop(sample, self.waiting_slots, self.waiting_since):
                self.waiting_since = self.job = None
            else:
                self.state = State.STOPPING
                return
        if self.job is not None:
            if not self._observe_job(sample):
                return
        if self.armed and (sample.get("job_id") != self.baseline_job
                           or self._generations(sample) != self.generations):
            self.revoke("有其他任务或板卡连接已更改，请重新启用键盘")
        self.problem = self.idle_problem(sample)
        if self.armed and not self.problem:
            if self.mode != "J" and (sample.get("ready") is not True or len(self._configured()) != 6):
                self.problem = "六路就绪已丢失，请重新启用键盘"
            elif self.mode == "J" and type(sample.get("single_ready")) is not bool:
                self.problem = "单杆就绪状态未知，请重新启用键盘"
        if self.problem:
            self.revoke(self.problem)
            self.state = State.BLOCKED
        elif self.armed and (self.mode != "J" or not self._ready_problem(sample, single=True)):
            self.state = State.READY
        elif self.armed:
            self.state = State.BLOCKED
        else:
            self.state = State.DISARMED

    def _observe_job(self, sample):
        job = self.job
        if type(sample.get("job_id")) is int and sample["job_id"] > job.number:
            # The active batch does not belong to this input source.
            self.job = None
            self.revoke("任务所有权已更改，请重新启用键盘")
            self.state = State.BLOCKED
            return False
        if (sample.get("job_id") == job.number and sample.get("run_serial") == job.serial
                and sample.get("returning") is job.returning
                and self._observed_stop(sample, job.slots)):
            self.job = None
            if sample.get("state") in ("fault", "stopped"):
                self.revoke(sample.get("reason") or "运动已中止，请重新启用键盘")
            return True
        if (sample.get("job_id") == job.number and sample.get("busy") is True and sample.get("state") == "stopping"
                and self._generations(sample) == self.generations):
            self.state = State.STOPPING
            return False
        reason = self._board_problem(sample, job.slots, single=bool(job.serial))
        if (reason or sample.get("job_id") != job.number
                or sample.get("busy") is not True or sample.get("state") not in ACTIVE_PHASES
                or sample.get("run_serial") != job.serial or sample.get("returning") is not job.returning
                or sample.get("diagnosing") is not False or sample.get("clearing") is not False
                or self._generations(sample) != self.generations):
            self.revoke(reason or "运行回读异常，已请求停止")
            self.state = State.STOPPING
            return False
        self.state = State.ACTIVE
        return False

    def _refresh(self):
        self.observe(self.link)
        return self.sample

    def _may_configure(self, sample):
        return (self.context and self.link is not None and self._idle(sample)
                and not self.interlocked and not self.holding and self.confirmation is None)

    def set_mode(self, mode):
        sample = self._refresh()
        if mode not in MODES or not self._may_configure(sample):
            return False
        if mode == "J" and not self.single_confirmed:
            if self.problem:
                self.notify(self.problem)
                return False
            self._ticket("joint", sample)
            return False
        self.mode = mode
        self.timing = None
        return True

    def change_speed(self, step):
        if step not in (-1, 1) or not self._may_configure(self._refresh()):
            return False
        self.speed = SPEEDS[max(0, min(len(SPEEDS) - 1, SPEEDS.index(self.speed) + step))]
        self.timing = None
        return True

    def set_amplitude(self, amplitude):
        if amplitude not in STEPS or not self._may_configure(self._refresh()):
            return False
        self.amplitude = amplitude
        self.timing = None
        return True

    def select_rod(self, slot):
        if self.mode != "J" or not self._may_configure(self._refresh()):
            return False
        board = self._configured().get(slot)
        if board is None:
            self.notify(f"杆 {slot} 尚未登记")
            return False
        serial = board["serial"].upper()
        try:
            if self.link.select_single(serial) is not True:
                self.notify("切换板卡被拒绝，请核对停机回读")
                return False
        except Exception as error:
            self.revoke()
            self.notify(f"无法选择板卡 · {error}")
            return False
        self.serial = serial
        self.timing = None
        self.notify(f"已选杆 {slot}，等待就绪回读")
        return True

    def _ticket(self, kind, sample):
        home = home_signature(sample) if kind in ("mark", "return") else ()
        self.confirmation = Confirmation(kind, self.link, self._generations(sample), sample["job_id"], home)

    def request_confirmation(self, kind):
        sample = self._refresh()
        if not self._may_configure(sample):
            return False
        if kind == "arm":
            if self.mode == "J" and not self.single_confirmed:
                self.notify("请先点击 J 并重新确认单杆台架条件")
                return False
            if self.armed:
                return False
            problem = self.idle_problem(sample) if self.mode == "J" else self._ready_problem(sample)
        elif kind in ("mark", "return") and self.armed and self.mode != "J":
            problem = self._ready_problem(sample)
            marked, steps, faulted = home_signature(sample)
            if type(marked) is not bool or type(steps) is not int or steps < 0 or type(faulted) is not bool:
                problem = problem or "会话起点状态未知"
            elif kind == "return" and (not marked or steps == 0):
                problem = problem or "当前没有可返回的会话起点"
        else:
            return False
        if problem:
            self.notify(problem)
            return False
        self._ticket(kind, sample)
        return True

    def cancel_confirmation(self):
        self.confirmation = None

    def confirm(self):
        ticket = self.confirmation
        if ticket is None or self.holding:
            return False
        sample = self._refresh()
        if ticket is not self.confirmation:
            return False
        self.confirmation = None
        if (not self._may_configure(sample) or ticket.link is not self.link
                or ticket.generations != self._generations(sample) or ticket.job_id != sample["job_id"]
                or (ticket.home and ticket.home != home_signature(sample))):
            self.notify("确认期间状态已变化，请重新操作")
            return False
        if ticket.kind == "joint":
            self.single_confirmed, self.mode = True, "J"
            self.timing = None
            return True
        if ticket.kind == "arm":
            problem = self.idle_problem(sample) if self.mode == "J" else self._ready_problem(sample)
            if problem:
                self.notify(problem)
                return False
            self.baseline_job, self.generations = sample["job_id"], ticket.generations
            self.armed, self.state = True, State.READY
            self.notify("已启用键盘 · 每次动作前确认剩余行程")
            return True
        if not self.armed or self.mode == "J" or self._ready_problem(sample):
            self.notify("起点操作被拒绝，请重新核对六路及停机状态")
            return False
        guard = InputGuard(ticket.job_id, ticket.generations, ticket.home)
        if ticket.kind == "return":
            return self._submit(lambda: self.link.return_home(guard=guard), sample, returning=True)
        try:
            accepted = self.link.mark_home(guard=guard) is True
            self.notify("已设本次会话起点" if accepted else "设为起点被拒绝，请核对停机回读")
            return accepted
        except Exception as error:
            self.revoke()
            self.notify(f"设为起点失败 · {error}")
            return False

    def press_action(self, action, *, source):
        """Adapters identify each held physical input with a stable source token."""
        if not self.context or source in self.pressed:
            return False
        self.pressed[source] = action
        if self.confirmation is not None:
            return False
        if len(self.pressed) > 1:
            if self.armed or self.job is not None:
                self.stop(disarm=True)
                self.notify("多个运动键同时按下 · 请全部松开后重新启用")
            return False
        if action is None or action not in KEYMAP[self.mode].values() or not self.armed:
            return False
        sample = self._refresh()
        if not self.armed or self.interlocked:
            return False
        single = action.preset == "单杆"
        problem = self._ready_problem(sample, single=single)
        if problem:
            self.notify(problem)
            return False
        return self._start_motion(action, sample, single)

    def release_action(self, *, source):
        if source not in self.pressed:
            return
        self.pressed.pop(source)
        self._refresh()
        if self.job is not None and not self.job.returning:
            self.stop(disarm=True, all_tasks=False)
            self.notify("已松键并请求停止 · 确认停机后重新启用")

    def _start_motion(self, action, sample, single):
        guard = InputGuard(sample["job_id"], self.generations)
        try:
            if single:
                board = self._configured()[self.selected_slot]
                sign = board.get("extend_sign")
                if type(sign) is not int or sign not in (-1, 1):
                    raise ValueError("请先确认该杆伸出符号")
                if not all(key in board for key in ("current_a", "ramp_s")):
                    raise ValueError("请先登记该杆已验证的电流和建流时间")
                row, duration = make_single_profile(sign * action.direction, self.amplitude, self.speed,
                                                    GROUP_ACCELERATION, board["current_a"], board["ramp_s"])
                submit = lambda: self.link.run_single(
                    self.serial, row, duration, check_surroundings=True, guard=guard)
                rows = (row,)
            else:
                settings = self.settings()
                rows, duration = make_profile(self.config, settings, action.preset, action.direction,
                                              self.amplitude, self.speed)
                submit = lambda: self.link.run(
                    rows, duration, action=action.preset, direction=action.label, guard=guard)
            self.timing = action.label, *group_timing(rows)
        except (KeyError, ValueError, TypeError, ArithmeticError, RuntimeError) as error:
            self.notify(f"点动参数无效 · {error}")
            return False
        return self._submit(submit, sample, single=single)

    def _submit(self, submit, before, *, single=False, returning=False):
        number = (before["job_id"] or 0) + 1
        slots = (self.selected_slot,) if single else tuple(range(1, 7))
        expected = Job(number, self.serial if single else "", returning, slots)
        try:
            accepted = submit()
        except Exception as error:
            self._request_stop(slots)
            self.revoke()
            self.notify(f"启动请求异常，已请求停止 · {error}")
            return False
        if (accepted is None if single else accepted is False):
            current = self._refresh()
            reason = current.get("reason")
            self.notify("启动请求被拒绝" + (f" · {reason}" if reason else " · 请核对板卡就绪与停机状态"))
            return False
        current = self._read()
        if ((type(accepted) is not int or accepted != number) if single else accepted is not True):
            self._request_stop(slots)
            self.revoke("启动回执无效，已请求停止")
            return False
        self.job = expected
        self.baseline_job = number
        self.notify("已提交返回起点" if returning else "已提交单次点动")
        self.observe(self.link, current)
        return self.armed and self.baseline_job == number
