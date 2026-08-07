#!/usr/bin/env python3
"""
Unitree Motor Force Control UI
- ↑↓ 按钮 或 键盘上下键 调节力矩/位置
- 步进 0.05，勾选切换电机
- 实时显示电机状态反馈
"""

import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from motor_driver.msg import JointCmd, MotorState


# ── 电机配置 ────────────────────────────────────────────────────────────
MOTOR_NAMES = ["J_arm_r_01", "J_arm_r_02", "J_arm_r_03"]
DEFAULT_RATE = 200
STEP = 0.05          # 步进
TORQUE_MIN, TORQUE_MAX = -5.0, 5.0
POS_MIN, POS_MAX = -3.14, 3.14


class MotorControlRow(ttk.Frame):
    """单个电机的控制行：名称 + 力矩 ↑↓ + 位置 ↑↓"""

    def __init__(self, parent, name, on_change=None):
        super().__init__(parent, padding=2)
        self.name = name
        self.on_change = on_change

        # 电机名
        ttk.Label(self, text=name, width=14, anchor=tk.W,
                  font=("Courier", 11, "bold")).pack(side=tk.LEFT, padx=(0, 8))

        # ── 力矩 ──
        ttk.Label(self, text="τ:", width=2).pack(side=tk.LEFT)
        self.tau_var = tk.StringVar(value="0.00")
        self.tau_entry = ttk.Entry(self, textvariable=self.tau_var,
                                   width=7, justify=tk.CENTER, font=("Courier", 11))
        self.tau_entry.pack(side=tk.LEFT)

        tau_btn_frame = ttk.Frame(self)
        tau_btn_frame.pack(side=tk.LEFT, padx=(0, 16))
        ttk.Button(tau_btn_frame, text="▼", width=2,
                   command=lambda: self._step("tau", -1)).pack(side=tk.LEFT)
        ttk.Button(tau_btn_frame, text="▲", width=2,
                   command=lambda: self._step("tau", +1)).pack(side=tk.LEFT)

        # ── 位置 ──
        ttk.Label(self, text="q:", width=2).pack(side=tk.LEFT)
        self.pos_var = tk.StringVar(value="0.00")
        self.pos_entry = ttk.Entry(self, textvariable=self.pos_var,
                                   width=7, justify=tk.CENTER, font=("Courier", 11))
        self.pos_entry.pack(side=tk.LEFT)

        pos_btn_frame = ttk.Frame(self)
        pos_btn_frame.pack(side=tk.LEFT)
        ttk.Button(pos_btn_frame, text="▼", width=2,
                   command=lambda: self._step("pos", -1)).pack(side=tk.LEFT)
        ttk.Button(pos_btn_frame, text="▲", width=2,
                   command=lambda: self._step("pos", +1)).pack(side=tk.LEFT)

        # 绑定键盘事件
        self.tau_entry.bind("<Up>", lambda e: self._step("tau", +1))
        self.tau_entry.bind("<Down>", lambda e: self._step("tau", -1))
        self.tau_entry.bind("<FocusIn>", lambda e: self._highlight("tau"))
        self.pos_entry.bind("<Up>", lambda e: self._step("pos", +1))
        self.pos_entry.bind("<Down>", lambda e: self._step("pos", -1))
        self.pos_entry.bind("<FocusIn>", lambda e: self._highlight("pos"))

        self._highlighted = None

    def _highlight(self, kind):
        self._highlighted = kind
        if kind == "tau":
            self.tau_entry.configure(foreground="red")
            self.pos_entry.configure(foreground="black")
        else:
            self.pos_entry.configure(foreground="red")
            self.tau_entry.configure(foreground="black")

    def _step(self, kind, direction):
        if kind == "tau":
            var, vmin, vmax = self.tau_var, TORQUE_MIN, TORQUE_MAX
        else:
            var, vmin, vmax = self.pos_var, POS_MIN, POS_MAX

        try:
            val = float(var.get())
        except ValueError:
            val = 0.0
        new_val = round(val + direction * STEP, 3)
        new_val = max(vmin, min(vmax, new_val))
        var.set(f"{new_val:.2f}")

        if self.on_change:
            self.on_change(self.name)

    def get_torque(self):
        try:
            return float(self.tau_var.get())
        except ValueError:
            return 0.0

    def get_position(self):
        try:
            return float(self.pos_var.get())
        except ValueError:
            return 0.0

    def set_torque(self, val):
        self.tau_var.set(f"{val:.2f}")

    def set_position(self, val):
        self.pos_var.set(f"{val:.2f}")

    def set_state(self, enabled):
        """启用/禁用控制"""
        state = tk.NORMAL if enabled else tk.DISABLED
        self.tau_entry.configure(state=state)
        self.pos_entry.configure(state=state)


class ForceControlUI:
    """主 UI"""

    def __init__(self):
        self.ros_node = None
        self.executor = None
        self.ros_thread = None

        self.state_lock = threading.Lock()
        self.motor_states = {name: {"mode": 0, "q": 0.0, "dq": 0.0,
                                     "tau": 0.0, "temp": 0, "merror": 0}
                             for name in MOTOR_NAMES}

        self.pub_running = False
        self.pub_rate = DEFAULT_RATE
        self.pub_timer_id = None

        self.root = tk.Tk()
        self.root.title("Unitree Motor Force Control")
        self.root.geometry("560x620")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        # 全局键盘快捷键
        self.root.bind("<Up>", lambda e: self._global_step(+1))
        self.root.bind("<Down>", lambda e: self._global_step(-1))
        self.root.bind("<space>", lambda e: self._toggle_pub())

        self._build_ui()

    # ── UI 构建 ──────────────────────────────────────────────────────────
    def _build_ui(self):
        main = ttk.Frame(self.root, padding=10)
        main.pack(fill=tk.BOTH, expand=True)

        # 标题 + 步进提示
        header = ttk.Frame(main)
        header.pack(fill=tk.X)
        ttk.Label(header, text="Motor Force Control",
                  font=("Arial", 14, "bold")).pack(side=tk.LEFT)
        ttk.Label(header, text=f"Step: ±{STEP:.2f}  |  ↑↓ keys",
                  foreground="gray").pack(side=tk.RIGHT)

        # ── 电机选择 ──
        sel_frame = ttk.LabelFrame(main, text="Motor Selection", padding=6)
        sel_frame.pack(fill=tk.X, pady=(8, 0))

        self.motor_vars = {}
        for name in MOTOR_NAMES:
            v = tk.BooleanVar(value=(name == MOTOR_NAMES[0]))
            ttk.Checkbutton(sel_frame, text=name, variable=v,
                            command=lambda n=name: self._on_motor_toggle(n)
                            ).pack(side=tk.LEFT, padx=6)
            self.motor_vars[name] = v

        # ── 电机控制行 ──
        ctrl_frame = ttk.LabelFrame(main, text="Controls  (click entry then ↑↓ keys)", padding=8)
        ctrl_frame.pack(fill=tk.BOTH, expand=True, pady=(8, 0))

        self.motor_rows = {}
        for name in MOTOR_NAMES:
            row = MotorControlRow(ctrl_frame, name, on_change=self._on_value_change)
            row.pack(fill=tk.X, pady=3)
            self.motor_rows[name] = row

        # ── 快捷按钮 ──
        quick_frame = ttk.Frame(main)
        quick_frame.pack(fill=tk.X, pady=4)
        ttk.Label(quick_frame, text="Quick Torque:").pack(side=tk.LEFT, padx=(0, 4))
        for val in [-2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0]:
            ttk.Button(quick_frame, text=f"{val:+.1f}", width=5,
                       command=lambda v=val: self._set_all_torque(v)).pack(
                side=tk.LEFT, padx=1)
        ttk.Button(quick_frame, text="Zero", width=5,
                   command=lambda: self._set_all_torque(0.0)).pack(side=tk.LEFT, padx=4)

        # ── 状态显示 ──
        state_frame = ttk.LabelFrame(main, text="Motor State", padding=6)
        state_frame.pack(fill=tk.X, pady=(8, 0))

        self.state_text = tk.Text(state_frame, height=5, width=58,
                                  font=("Courier", 10), state=tk.DISABLED, bg="#1a1a1a",
                                  fg="#00ff00", insertbackground="white")
        self.state_text.pack(fill=tk.X)

        # ── 底部控制栏 ──
        bottom = ttk.Frame(main)
        bottom.pack(fill=tk.X, pady=(8, 0))

        ttk.Label(bottom, text="Rate [Hz]:").pack(side=tk.LEFT)
        self.rate_var = tk.IntVar(value=DEFAULT_RATE)
        ttk.Spinbox(bottom, from_=10, to=500, increment=10,
                    textvariable=self.rate_var, width=6).pack(side=tk.LEFT, padx=4)

        self.start_btn = ttk.Button(bottom, text="▶ Start  (Space)",
                                    command=self._start_pub)
        self.start_btn.pack(side=tk.LEFT, padx=4)

        self.stop_btn = ttk.Button(bottom, text="⏹ Stop  (Space)",
                                   command=self._stop_pub, state=tk.DISABLED)
        self.stop_btn.pack(side=tk.LEFT, padx=4)

        self.status_label = ttk.Label(bottom, text="  ● Stopped", foreground="gray",
                                      font=("Arial", 10, "bold"))
        self.status_label.pack(side=tk.LEFT, padx=10)

        ttk.Label(bottom, text="Focus entry → ↑↓ to adjust",
                  foreground="gray").pack(side=tk.RIGHT)

    # ── 回调 ──
    def _on_value_change(self, name):
        """值变化时（可选实时发布）"""
        pass

    def _on_motor_toggle(self, name):
        enabled = self.motor_vars[name].get()
        self.motor_rows[name].set_state(enabled)

    def _global_step(self, direction):
        """全局 ↑↓ 键：对最后聚焦的 entry 生效"""
        focused = self.root.focus_get()
        for name, row in self.motor_rows.items():
            if focused in (row.tau_entry, row.pos_entry):
                if focused == row.tau_entry:
                    row._step("tau", direction)
                else:
                    row._step("pos", direction)
                return

    def _toggle_pub(self):
        """空格键切换发布"""
        if self.pub_running:
            self._stop_pub()
        else:
            self._start_pub()

    def _set_all_torque(self, val):
        for name in MOTOR_NAMES:
            if self.motor_vars[name].get():
                self.motor_rows[name].set_torque(val)

    # ── 发布控制 ──
    def _start_pub(self):
        if self.pub_running:
            return
        if self.ros_node is None:
            self.status_label.configure(text="  ● ROS offline", foreground="red")
            return

        self.pub_running = True
        self.start_btn.configure(state=tk.DISABLED)
        self.stop_btn.configure(state=tk.NORMAL)
        self.status_label.configure(text="  ● Running", foreground="green")
        self._publish_once()
        self._schedule_next()

    def _schedule_next(self):
        if not self.pub_running:
            return
        interval_ms = int(1000.0 / max(self.rate_var.get(), 1))
        self.pub_timer_id = self.root.after(interval_ms, self._pub_cycle)

    def _pub_cycle(self):
        if not self.pub_running:
            return
        self._publish_once()
        self._schedule_next()

    def _publish_once(self):
        if self.ros_node is None:
            return
        names, torques, positions = [], [], []
        for name in MOTOR_NAMES:
            if self.motor_vars[name].get():
                names.append(name)
                torques.append(self.motor_rows[name].get_torque())
                positions.append(self.motor_rows[name].get_position())
        if not names:
            return
        msg = JointCmd()
        msg.header.stamp = self.ros_node.get_clock().now().to_msg()
        msg.header.frame_id = ""
        msg.joint_names = names
        msg.torques = torques
        msg.positions = positions
        self.ros_node.publisher.publish(msg)

    def _stop_pub(self):
        self.pub_running = False
        if self.pub_timer_id:
            self.root.after_cancel(self.pub_timer_id)
            self.pub_timer_id = None
        self._send_zero()
        self.start_btn.configure(state=tk.NORMAL)
        self.stop_btn.configure(state=tk.DISABLED)
        self.status_label.configure(text="  ● Stopped", foreground="gray")

    def _send_zero(self):
        if self.ros_node is None:
            return
        names = [n for n in MOTOR_NAMES if self.motor_vars[n].get()]
        if not names:
            return
        msg = JointCmd()
        msg.header.stamp = self.ros_node.get_clock().now().to_msg()
        msg.header.frame_id = ""
        msg.joint_names = names
        msg.torques = [0.0] * len(names)
        msg.positions = [0.0] * len(names)
        self.ros_node.publisher.publish(msg)

    # ── 状态刷新 ──
    def _refresh_state(self):
        with self.state_lock:
            lines = []
            for name in MOTOR_NAMES:
                s = self.motor_states[name]
                err = "ERR" if s["merror"] else "OK "
                lines.append(
                    f" {name:14s} [{err}] mode={s['mode']:2d}  "
                    f"q={s['q']:+7.3f}  dq={s['dq']:+7.3f}  "
                    f"τ={s['tau']:+7.3f}  {s['temp']:3d}°C"
                )
        self.state_text.configure(state=tk.NORMAL)
        self.state_text.delete("1.0", tk.END)
        self.state_text.insert("1.0", "\n".join(lines))
        self.state_text.configure(state=tk.DISABLED)
        self.root.after(100, self._refresh_state)

    # ── 生命周期 ──
    def _on_close(self):
        self._stop_pub()
        if self.ros_thread and self.ros_thread.is_alive():
            if self.ros_node:
                self.ros_node.destroy_node()
            if self.executor:
                self.executor.shutdown()
            rclpy.shutdown()
        self.root.destroy()

    def run(self):
        self.ros_thread = threading.Thread(target=self._ros_spin, daemon=True)
        self.ros_thread.start()
        for _ in range(50):
            if self.ros_node is not None:
                break
            time.sleep(0.05)
        self._refresh_state()
        self.root.mainloop()

    def _ros_spin(self):
        rclpy.init()
        self.ros_node = RosBridge(self.motor_states, self.state_lock)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.ros_node)
        try:
            self.executor.spin()
        except (rclpy._rclpy_pybind11.RCLError, KeyboardInterrupt):
            pass


class RosBridge(Node):
    def __init__(self, states_cache, state_lock):
        super().__init__("force_control_ui")
        self.states = states_cache
        self.lock = state_lock
        self.publisher = self.create_publisher(JointCmd, "/motor_cmd", 10)
        self.subscription = self.create_subscription(
            MotorState, "/motor_state", self._state_cb, 10)

    def _state_cb(self, msg: MotorState):
        with self.lock:
            for obj in msg.motor_state:
                if obj.name in self.states:
                    self.states[obj.name] = {
                        "mode": obj.mode, "q": obj.q, "dq": obj.dq,
                        "tau": obj.tau, "temp": obj.temp, "merror": obj.merror,
                    }


if __name__ == "__main__":
    ForceControlUI().run()
