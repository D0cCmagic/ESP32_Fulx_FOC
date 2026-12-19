#!/usr/bin/env python3
"""
Dengfoc-V4 Dual-Motor Sensorless FOC Host UI Backend Server.

Features:
- Connects to real ESP32 hardware over serial (e.g., COM8 @ 115200) using pyserial.
- Parses live [STATUS], [TELEM], [FAULT], Vbus, and zero-offset calibration logs.
- Built-in physics-based Simulation Mode (no hardware required) to explore controls,
  load rejection (Iq rise), Scheme A pre-alignment, and dual-motor stall fault.
- Serves a modern offline HTML5/JS dashboard on http://127.0.0.1:8765.
"""

from __future__ import annotations

import collections
import json
import math
import os
import re
import threading
import time
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, List, Optional
from urllib.parse import urlparse

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None  # Allows Simulation Mode even without pyserial


HOST_ADDR = "127.0.0.1"
HOST_PORT = 8765
UI_DIR = os.path.dirname(os.path.abspath(__file__))
INDEX_HTML_PATH = os.path.join(UI_DIR, "index.html")

# Compiled regex patterns matching app_system_fsm.c exact log formats
ANSI_ESCAPE_RE = re.compile(r"\x1b\[[0-9;]*m")
STATUS_RE = re.compile(
    r"\[STATUS\]\s+State=([A-Z_]+)\s*\|\s*Vbus=([0-9.]+)\s*V\s*\|\s*M_EN=(\d)\s*"
    r"\|\s*Overrun=(\d+)\s*\|\s*ISR_Max=([0-9.]+)\s*us\s*\|\s*Loop=([0-9.]+)/([0-9.]+)\s*us"
)
TELEM_RE = re.compile(
    r"\[TELEM\]\s+"
    r"M0\(([A-Z_]+)\):\s*RPM=\s*([+-]?[0-9.]+)/\s*([+-]?[0-9.]+)\s*"
    r"Iq=([+-]?[0-9.]+)\s*Id=([+-]?[0-9.]+)\s*Psi=([0-9.]+)\s*\|\s*"
    r"M1\(([A-Z_]+)\):\s*RPM=\s*([+-]?[0-9.]+)/\s*([+-]?[0-9.]+)\s*"
    r"Iq=([+-]?[0-9.]+)\s*Id=([+-]?[0-9.]+)\s*Psi=([0-9.]+)\s*\|\s*"
    r"Ov=(\d+)\s*Loop=([0-9.]+)/([0-9.]+)\s*us"
)
VBUS_RE = re.compile(r"母线电压:.*?Vbus=([0-9.]+)\s*V")
CAL_RE = re.compile(
    r"M([01])\s+零漂校准.*?CS1=([0-9.]+)\s*\(([0-9.]+)\s*mV,\s*p-p=(\d+)\).*?"
    r"CS2=([0-9.]+)\s*\(([0-9.]+)\s*mV,\s*p-p=(\d+)\)"
)
FAULT_MSG_RE = re.compile(r"\[FAULT\]\s+双电机故障封波停机:\s*(.+?)\s*\(Fault_Motor=M(-?\d+)\)")
FAULT_CUR_RE = re.compile(
    r"\[FAULT\]\s+故障瞬间电流:\s*Ia=([+-]?[0-9.]+)\s*A,\s*Ib=([+-]?[0-9.]+)\s*A,\s*Ic=([+-]?[0-9.]+)\s*A"
)
PRINT_MODE_RE = re.compile(r"周期遥测打印:\s*(ON|OFF)")
BODE_START_RE = re.compile(
    r"\[BODE_START\]\s+type=(CUR|SPD)\s+motor=M([01])\s+points=(\d+)\s+fs=(\d+)"
)
BODE_POINT_RE = re.compile(
    r"\[BODE\]\s+type=(CUR|SPD)\s+motor=M([01])\s+idx=(\d+)/(\d+)\s+"
    r"f=([0-9.]+)\s+mag_db=([+-]?[0-9.]+)\s+phase_deg=([+-]?[0-9.]+)\s+"
    r"in_amp=([0-9.]+)\s+out_amp=([0-9.]+)"
)
BODE_DONE_RE = re.compile(
    r"\[BODE_DONE\]\s+type=(CUR|SPD)\s+motor=M([01])\s+bw_hz=([+-]?[0-9.]+)\s+"
    r"peak_db=([+-]?[0-9.]+)\s+reason=([A-Z_]+)"
)


def make_empty_motor_state() -> Dict[str, Any]:
    return {
        "mode": "OFF",
        "rpm": 0.0,
        "target_rpm": 0.0,
        "iq": 0.0,
        "id": 0.0,
        "psi_mwb": 6.78,
        "zero_cs1_mv": 0.0,
        "zero_cs2_mv": 0.0,
        "zero_pp1": 0,
        "zero_pp2": 0,
        "sim_load_amp": 0.0,
    }


def sanitize_speed_rpm(raw_rpm: float) -> float:
    if abs(raw_rpm) < 1.0:
        return 0.0
    sign = 1.0 if raw_rpm >= 0.0 else -1.0
    mag = abs(raw_rpm)
    if mag < 30.0:
        mag = 30.0
    elif mag > 1000.0:
        mag = 1000.0
    return sign * mag


class FocHostController:
    """Thread-safe controller managing either a real serial link or physics simulator."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.mode = "disconnected"  # "disconnected" | "serial" | "sim"
        self.port_name = ""
        self.baudrate = 115200
        self.ser: Optional[Any] = None
        self.rx_thread: Optional[threading.Thread] = None
        self.stop_event = threading.Event()

        self.system_state = "STANDBY_IDLE"
        self.vbus_volt = 12.41
        self.driver_enabled = False
        self.telemetry_print_on = False
        self.overrun_count = 0
        self.isr_max_us = 0.0
        self.loop_avg_us = 0.0
        self.loop_max_us = 0.0
        self.fault_active = False
        self.fault_reason = ""
        self.fault_motor = ""
        self.fault_currents = ""
        self.last_update_ts = 0.0

        self.motors: List[Dict[str, Any]] = [make_empty_motor_state(), make_empty_motor_state()]
        self.logs: collections.deque = collections.deque(maxlen=220)
        self.log_seq = 0
        self.history: collections.deque = collections.deque(maxlen=160)
        self.start_time = time.monotonic()

        # Bode sine-sweep analyzer state
        self.bode_running = False
        self.bode_type = "CUR"
        self.bode_motor = 0
        self.bode_total_points = 0
        self.bode_fs_hz = 8000
        self.bode_points: List[Dict[str, Any]] = []
        self.bode_saved_runs: List[Dict[str, Any]] = []
        self.bode_bw_hz = -1.0
        self.bode_peak_db = 0.0
        self.bode_status = "IDLE"
        self.bode_sim_stop = threading.Event()

        # Internal simulator state (runs cleanly even with no hardware)
        self.sim_enabled = [False, False]
        self.sim_saved_rpm = [300.0, 300.0]
        self.sim_target_rpm = [0.0, 0.0]
        self.sim_ramp_rpm = [0.0, 0.0]
        self.sim_actual_rpm = [0.0, 0.0]
        self.sim_align_sec = [0.0, 0.0]
        self.sim_stall_sec = [0.0, 0.0]
        self.sim_grace_sec = [0.0, 0.0]
        self.sim_integrator = [0.0, 0.0]
        self.sim_load_amp = [0.0, 0.0]
        self.sim_phase = [0.0, 0.0]
        self.sim_thread = threading.Thread(target=self._sim_loop, daemon=True)
        self.sim_thread.start()

        self._append_log("info", "上位机就绪。可选择 COM8 连接真实开发板，或点击【模拟演示模式】体验全部控制与波形。")

    def _append_log(self, kind: str, text: str) -> None:
        ts = time.strftime("%H:%M:%S")
        self.log_seq += 1
        self.logs.append({"seq": self.log_seq, "ts": ts, "kind": kind, "text": text})

    def _record_history_point(self) -> None:
        t_sec = round(time.monotonic() - self.start_time, 2)
        self.history.append({
            "t": t_sec,
            "m0_rpm": round(self.motors[0]["rpm"], 1),
            "m0_tgt": round(self.motors[0]["target_rpm"], 1),
            "m0_iq": round(self.motors[0]["iq"], 3),
            "m0_id": round(self.motors[0]["id"], 3),
            "m0_psi": round(self.motors[0]["psi_mwb"], 2),
            "m1_rpm": round(self.motors[1]["rpm"], 1),
            "m1_tgt": round(self.motors[1]["target_rpm"], 1),
            "m1_iq": round(self.motors[1]["iq"], 3),
            "m1_id": round(self.motors[1]["id"], 3),
            "m1_psi": round(self.motors[1]["psi_mwb"], 2),
        })

    def list_ports(self) -> List[Dict[str, str]]:
        if serial is None:
            return []
        ports = []
        for p in serial.tools.list_ports.comports():
            ports.append({"device": p.device, "description": p.description or ""})
        return sorted(ports, key=lambda x: x["device"])

    def connect_serial(self, port_name: str, baudrate: int = 115200) -> Dict[str, Any]:
        if serial is None:
            return {"ok": False, "error": "当前 Python 环境未安装 pyserial"}
        self.disconnect()
        try:
            ser = serial.Serial()
            ser.port = port_name
            ser.baudrate = int(baudrate)
            ser.timeout = 0.1
            ser.dtr = False
            ser.rts = False
            ser.open()
        except Exception as exc:
            with self.lock:
                self._append_log("error", f"打开串口 {port_name} 失败: {exc}")
            return {"ok": False, "error": str(exc)}

        with self.lock:
            self.ser = ser
            self.mode = "serial"
            self.port_name = port_name
            self.baudrate = int(baudrate)
            self.stop_event.clear()
            self.fault_active = False
            self.fault_reason = ""
            self.fault_motor = ""
            self.fault_currents = ""
            self.history.clear()
            self.start_time = time.monotonic()
            self._append_log("info", f"已连接真实串口 {port_name} @ {baudrate} 8N1")

        self.rx_thread = threading.Thread(target=self._serial_rx_loop, daemon=True)
        self.rx_thread.start()

        # Sync initial status and turn on 2 Hz live telemetry automatically
        time.sleep(0.15)
        self.send_command("status")
        time.sleep(0.08)
        self.send_command("p on")
        return {"ok": True}

    def start_simulation(self) -> Dict[str, Any]:
        self.disconnect()
        with self.lock:
            self.mode = "sim"
            self.port_name = "SIM-2208"
            self.system_state = "STANDBY_IDLE"
            self.vbus_volt = 12.41
            self.driver_enabled = False
            self.telemetry_print_on = True
            self.overrun_count = 0
            self.isr_max_us = 17.2
            self.loop_avg_us = 33.6
            self.loop_max_us = 41.1
            self.fault_active = False
            self.fault_reason = ""
            self.fault_motor = ""
            self.fault_currents = ""
            self.motors = [make_empty_motor_state(), make_empty_motor_state()]
            self.motors[0]["zero_cs1_mv"] = 1661.3
            self.motors[0]["zero_cs2_mv"] = 1661.8
            self.motors[0]["zero_pp1"] = 15
            self.motors[0]["zero_pp2"] = 15
            self.motors[1]["zero_cs1_mv"] = 1656.5
            self.motors[1]["zero_cs2_mv"] = 1656.4
            self.motors[1]["zero_pp1"] = 14
            self.motors[1]["zero_pp2"] = 14
            self.sim_enabled = [False, False]
            self.sim_saved_rpm = [300.0, 300.0]
            self.sim_target_rpm = [0.0, 0.0]
            self.sim_ramp_rpm = [0.0, 0.0]
            self.sim_actual_rpm = [0.0, 0.0]
            self.sim_align_sec = [0.0, 0.0]
            self.sim_stall_sec = [0.0, 0.0]
            self.sim_grace_sec = [0.0, 0.0]
            self.sim_integrator = [0.0, 0.0]
            self.sim_load_amp = [0.0, 0.0]
            self.history.clear()
            self.start_time = time.monotonic()
            self.last_update_ts = time.time()
            self._append_log("info", "已进入【模拟演示模式】— 内置 2208 双电机物理仿真与堵转保护逻辑。")
            self._append_log("rx", "I FOC_SYS: [STATUS] State=STANDBY_IDLE | Vbus=12.41 V | M_EN=0 | Overrun=0 | ISR_Max=17.2 us | Loop=33.6/41.1 us")
        return {"ok": True}

    def disconnect(self) -> Dict[str, Any]:
        self.stop_event.set()
        ser_to_close = None
        with self.lock:
            ser_to_close = self.ser
            self.ser = None
            prev_mode = self.mode
            self.mode = "disconnected"
            self.port_name = ""
            self.driver_enabled = False
            self.telemetry_print_on = False
            self.motors[0]["mode"] = "OFF"
            self.motors[1]["mode"] = "OFF"
            self.motors[0]["rpm"] = 0.0
            self.motors[1]["rpm"] = 0.0
            self.motors[0]["target_rpm"] = 0.0
            self.motors[1]["target_rpm"] = 0.0
            if prev_mode == "serial":
                self._append_log("info", "已断开串口连接。")
            elif prev_mode == "sim":
                self._append_log("info", "已退出模拟演示模式。")
        if ser_to_close is not None:
            try:
                ser_to_close.close()
            except Exception:
                pass
        return {"ok": True}

    def clear_history(self) -> None:
        with self.lock:
            self.history.clear()
            self.start_time = time.monotonic()

    def set_sim_load(self, motor_id: int, load_amp: float) -> Dict[str, Any]:
        if motor_id not in (0, 1):
            return {"ok": False, "error": "motor_id must be 0 or 1"}
        clamped = max(0.0, min(0.95, float(load_amp)))
        with self.lock:
            self.sim_load_amp[motor_id] = clamped
            self.motors[motor_id]["sim_load_amp"] = clamped
            self._append_log("info", f"[SIM] M{motor_id} 模拟负载转矩电流设为 {clamped:.2f} A")
        return {"ok": True}

    def send_command(self, cmd_text: str) -> Dict[str, Any]:
        cmd = cmd_text.strip()
        if not cmd:
            return {"ok": False, "error": "空指令"}

        with self.lock:
            cur_mode = self.mode
            ser = self.ser

        if cur_mode == "serial" and ser is not None:
            try:
                ser.write((cmd + "\n").encode("utf-8"))
                ser.flush()
                with self.lock:
                    self._append_log("tx", f">>> {cmd}")
                return {"ok": True, "sent": cmd}
            except Exception as exc:
                with self.lock:
                    self._append_log("error", f"发送指令失败: {exc}")
                return {"ok": False, "error": str(exc)}
        elif cur_mode == "sim":
            with self.lock:
                self._append_log("tx", f">>> {cmd}")
                self._handle_sim_command(cmd)
            return {"ok": True, "sent": cmd}
        else:
            return {"ok": False, "error": "请先连接串口或进入模拟演示模式"}

    def _serial_rx_loop(self) -> None:
        buf = bytearray()
        while not self.stop_event.is_set():
            with self.lock:
                ser = self.ser
            if ser is None:
                break
            try:
                chunk = ser.read(ser.in_waiting or 1)
                if not chunk:
                    continue
                buf.extend(chunk)
                while b"\n" in buf:
                    raw_line, _, rest = buf.partition(b"\n")
                    buf = bytearray(rest)
                    line = raw_line.decode("utf-8", errors="ignore").replace("\r", "")
                    clean = ANSI_ESCAPE_RE.sub("", line).strip()
                    if clean:
                        self._parse_serial_line(clean)
            except Exception as exc:
                if not self.stop_event.is_set():
                    with self.lock:
                        self._append_log("error", f"串口读取异常: {exc}")
                break

    def _zero_motor_runtime(self, motor_id: int) -> None:
        self.motors[motor_id]["mode"] = "OFF"
        self.motors[motor_id]["rpm"] = 0.0
        self.motors[motor_id]["target_rpm"] = 0.0
        self.motors[motor_id]["iq"] = 0.0
        self.motors[motor_id]["id"] = 0.0
        self.motors[motor_id]["psi_mwb"] = 6.78

    def _zero_all_motors_runtime(self) -> None:
        self._zero_motor_runtime(0)
        self._zero_motor_runtime(1)
        self._record_history_point()

    def _parse_serial_line(self, line: str) -> None:
        with self.lock:
            is_fault = "[FAULT]" in line or line.startswith("E (")
            self._append_log("fault" if is_fault else "rx", line)

            m_status = STATUS_RE.search(line)
            if m_status:
                self.system_state = m_status.group(1)
                self.vbus_volt = float(m_status.group(2))
                self.driver_enabled = (m_status.group(3) == "1")
                self.overrun_count = int(m_status.group(4))
                self.isr_max_us = float(m_status.group(5))
                self.loop_avg_us = float(m_status.group(6))
                self.loop_max_us = float(m_status.group(7))
                if self.system_state != "FAULT_LATCHED":
                    self.fault_active = False
                else:
                    self.fault_active = True
                self.last_update_ts = time.time()
                return

            m_telem = TELEM_RE.search(line)
            if m_telem:
                self.motors[0]["mode"] = m_telem.group(1)
                self.motors[0]["rpm"] = float(m_telem.group(2))
                self.motors[0]["target_rpm"] = float(m_telem.group(3))
                self.motors[0]["iq"] = float(m_telem.group(4))
                self.motors[0]["id"] = float(m_telem.group(5))
                self.motors[0]["psi_mwb"] = float(m_telem.group(6))

                self.motors[1]["mode"] = m_telem.group(7)
                self.motors[1]["rpm"] = float(m_telem.group(8))
                self.motors[1]["target_rpm"] = float(m_telem.group(9))
                self.motors[1]["iq"] = float(m_telem.group(10))
                self.motors[1]["id"] = float(m_telem.group(11))
                self.motors[1]["psi_mwb"] = float(m_telem.group(12))

                self.overrun_count = int(m_telem.group(13))
                self.loop_avg_us = float(m_telem.group(14))
                self.loop_max_us = float(m_telem.group(15))
                if self.motors[0]["mode"] != "OFF" or self.motors[1]["mode"] != "OFF":
                    self.driver_enabled = True
                    if not self.fault_active:
                        self.system_state = "RUNNING_ACTIVE"
                elif not self.fault_active:
                    self.driver_enabled = False
                    self.system_state = "STANDBY_IDLE"
                self.last_update_ts = time.time()
                self._record_history_point()
                return

            m_vbus = VBUS_RE.search(line)
            if m_vbus:
                self.vbus_volt = float(m_vbus.group(1))
                return

            m_cal = CAL_RE.search(line)
            if m_cal:
                idx = int(m_cal.group(1))
                self.motors[idx]["zero_cs1_mv"] = float(m_cal.group(3))
                self.motors[idx]["zero_pp1"] = int(m_cal.group(4))
                self.motors[idx]["zero_cs2_mv"] = float(m_cal.group(6))
                self.motors[idx]["zero_pp2"] = int(m_cal.group(7))
                return

            m_pmode = PRINT_MODE_RE.search(line)
            if m_pmode:
                self.telemetry_print_on = (m_pmode.group(1) == "ON")
                return

            m_fmsg = FAULT_MSG_RE.search(line)
            if m_fmsg:
                self.fault_active = True
                self.system_state = "FAULT_LATCHED"
                self.driver_enabled = False
                self.fault_reason = m_fmsg.group(1)
                self.fault_motor = f"M{m_fmsg.group(2)}"
                self._zero_all_motors_runtime()
                return

            m_fcur = FAULT_CUR_RE.search(line)
            if m_fcur:
                self.fault_currents = f"Ia={m_fcur.group(1)} A, Ib={m_fcur.group(2)} A, Ic={m_fcur.group(3)} A"
                return

            if "故障锁存已清除" in line:
                self.fault_active = False
                self.fault_reason = ""
                self.fault_motor = ""
                self.fault_currents = ""
                self.system_state = "STANDBY_IDLE"
                self.driver_enabled = False
                self._zero_all_motors_runtime()
            elif "已安全封波 M0/M1" in line or "双电机已处于停机待机状态" in line:
                self.driver_enabled = False
                self.system_state = "STANDBY_IDLE"
                self._zero_all_motors_runtime()
            elif "已停止目标电机" in line:
                if "M0=0" in line:
                    self._zero_motor_runtime(0)
                if "M1=0" in line:
                    self._zero_motor_runtime(1)
                self._record_history_point()
                return

            m_bs = BODE_START_RE.search(line)
            if m_bs:
                self.bode_running = True
                self.bode_type = m_bs.group(1)
                self.bode_motor = int(m_bs.group(2))
                self.bode_total_points = int(m_bs.group(3))
                self.bode_fs_hz = int(m_bs.group(4))
                self.bode_points = []
                self.bode_bw_hz = -1.0
                self.bode_peak_db = 0.0
                self.bode_status = "SWEEPING"
                self.driver_enabled = True
                self.system_state = "RUNNING_ACTIVE"
                return

            m_bp = BODE_POINT_RE.search(line)
            if m_bp:
                self.bode_points.append({
                    "idx": int(m_bp.group(3)),
                    "total": int(m_bp.group(4)),
                    "f": float(m_bp.group(5)),
                    "mag_db": float(m_bp.group(6)),
                    "phase_deg": float(m_bp.group(7)),
                    "in_amp": float(m_bp.group(8)),
                    "out_amp": float(m_bp.group(9)),
                })
                self.bode_status = f"{m_bp.group(3)}/{m_bp.group(4)}"
                return

            m_bd = BODE_DONE_RE.search(line)
            if m_bd:
                self.bode_running = False
                self.bode_bw_hz = float(m_bd.group(3))
                self.bode_peak_db = float(m_bd.group(4))
                self.bode_status = m_bd.group(5)
                if m_bd.group(5) == "OK" and self.bode_points:
                    label = f"{self.bode_type} M{self.bode_motor} ({time.strftime('%H:%M:%S')})"
                    self.bode_saved_runs.append({
                        "label": label,
                        "type": self.bode_type,
                        "motor": self.bode_motor,
                        "bw_hz": self.bode_bw_hz,
                        "peak_db": self.bode_peak_db,
                        "points": list(self.bode_points),
                    })
                    if len(self.bode_saved_runs) > 4:
                        self.bode_saved_runs.pop(0)
                return

    def start_bode(self, sweep_type: str, motor_id: int) -> Dict[str, Any]:
        st = "cur" if sweep_type.lower().startswith("c") else "spd"
        mid = 1 if int(motor_id) == 1 else 0
        with self.lock:
            cur_mode = self.mode
        if cur_mode == "serial":
            return self.send_command(f"bode {st} {mid}")
        if cur_mode == "sim":
            self.bode_sim_stop.set()
            time.sleep(0.05)
            self.bode_sim_stop.clear()
            threading.Thread(target=self._run_sim_bode, args=(st, mid), daemon=True).start()
            return {"ok": True}
        return {"ok": False, "error": "请先连接串口或进入模拟演示模式"}

    def stop_bode(self) -> Dict[str, Any]:
        self.bode_sim_stop.set()
        with self.lock:
            cur_mode = self.mode
        if cur_mode == "serial":
            return self.send_command("bode stop")
        with self.lock:
            if self.bode_running:
                self.bode_running = False
                self.bode_status = "ABORT"
                self._append_log("info", "[SIM] 已中止模拟伯德图扫频")
        return {"ok": True}

    def clear_bode(self) -> Dict[str, Any]:
        with self.lock:
            self.bode_points = []
            self.bode_saved_runs = []
            self.bode_bw_hz = -1.0
            self.bode_peak_db = 0.0
            self.bode_status = "IDLE"
        return {"ok": True}

    def _run_sim_bode(self, st: str, mid: int) -> None:
        is_cur = (st == "cur")
        freqs = (
            [10, 15, 22, 32, 46, 65, 90, 120, 160, 200, 250, 310, 380, 460, 560, 680, 820, 1000]
            if is_cur else
            [0.5, 0.8, 1.2, 1.8, 2.5, 3.5, 5.0, 7.0, 9.5, 12.5, 16.0, 20.0, 26.0, 34.0]
        )
        tag = "CUR" if is_cur else "SPD"
        bw_nom = 250.0 if is_cur else 6.8
        delay_s = 0.00019 if is_cur else 0.004
        with self.lock:
            self.bode_running = True
            self.bode_type = tag
            self.bode_motor = mid
            self.bode_total_points = len(freqs)
            self.bode_fs_hz = 8000 if is_cur else 1000
            self.bode_points = []
            self.bode_bw_hz = -1.0
            self.bode_peak_db = 0.0
            self.bode_status = "SWEEPING"
            self._append_log("info", f"[SIM] [BODE_START] type={tag} motor=M{mid} points={len(freqs)}")

        prev_f, prev_db = 0.0, 0.0
        bw_est, peak_db, crossed = -1.0, -100.0, False
        for i, f in enumerate(freqs, 1):
            if self.bode_sim_stop.is_set():
                return
            w_ratio = f / bw_nom
            mag = 1.0 / math.sqrt(1.0 + w_ratio * w_ratio) if is_cur else 1.0 / math.sqrt((1.0 - 0.55 * w_ratio * w_ratio) ** 2 + (1.35 * w_ratio) ** 2)
            mag_db = 20.0 * math.log10(max(1e-4, mag))
            ph = -math.degrees(math.atan2(w_ratio, 1.0) if is_cur else math.atan2(1.35 * w_ratio, 1.0 - 0.55 * w_ratio * w_ratio)) - math.degrees(2.0 * math.pi * f * delay_s)
            if mag_db > peak_db:
                peak_db = mag_db
            if not crossed and i > 1 and prev_db > -3.0 >= mag_db:
                bw_est = prev_f + (prev_db + 3.0) / (prev_db - mag_db) * (f - prev_f)
                crossed = True
            prev_f, prev_db = f, mag_db
            with self.lock:
                self.bode_points.append({
                    "idx": i, "total": len(freqs), "f": float(f),
                    "mag_db": round(mag_db, 2), "phase_deg": round(ph, 2),
                    "in_amp": 0.1 if is_cur else 80.0, "out_amp": round((0.1 if is_cur else 80.0) * mag, 4),
                })
                self.bode_status = f"{i}/{len(freqs)}"
            time.sleep(0.14)
        with self.lock:
            self.bode_running = False
            self.bode_bw_hz = round(bw_est, 2)
            self.bode_peak_db = round(peak_db, 2)
            self.bode_status = "OK"
            self._append_log("info", f"[SIM] [BODE_DONE] type={tag} motor=M{mid} bw_hz={self.bode_bw_hz:.1f} peak_db={self.bode_peak_db:.2f} reason=OK")

    # ---------------- Built-in Physics Simulator ----------------
    def _handle_sim_command(self, cmd: str) -> None:
        parts = cmd.lower().split()
        verb = parts[0]

        def match_targets(tok: str) -> List[int]:
            if tok == "0":
                return [0]
            if tok == "1":
                return [1]
            return [0, 1]

        if verb == "help":
            self._append_log("rx", "支持命令: start [0|1|all], stop [0|1|all], s <0|1|all> <rpm>, s <rpm>, p [on|off], status, reset, help")
            return
        if verb == "status":
            self._append_log(
                "rx",
                f"I FOC_SYS: [STATUS] State={self.system_state} | Vbus={self.vbus_volt:.2f} V | "
                f"M_EN={1 if self.driver_enabled else 0} | Overrun={self.overrun_count} | "
                f"ISR_Max={self.isr_max_us:.1f} us | Loop={self.loop_avg_us:.1f}/{self.loop_max_us:.1f} us",
            )
            return
        if verb == "p":
            if len(parts) >= 2 and parts[1] in ("on", "off"):
                self.telemetry_print_on = (parts[1] == "on")
            else:
                self.telemetry_print_on = not self.telemetry_print_on
            self._append_log("rx", f"I FOC_SYS: 周期遥测打印: {'ON (2 Hz)' if self.telemetry_print_on else 'OFF'}")
            return
        if verb == "reset":
            if self.fault_active:
                self.fault_active = False
                self.fault_reason = ""
                self.fault_motor = ""
                self.fault_currents = ""
                self.system_state = "STANDBY_IDLE"
                self.driver_enabled = False
                for i in (0, 1):
                    self.sim_enabled[i] = False
                    self.sim_target_rpm[i] = 0.0
                    self.sim_ramp_rpm[i] = 0.0
                    self.sim_actual_rpm[i] = 0.0
                    self.sim_stall_sec[i] = 0.0
                    self.sim_load_amp[i] = 0.0
                    self.motors[i]["sim_load_amp"] = 0.0
                self._append_log("rx", "I FOC_SYS: 故障锁存已清除，已回到安全待机 (M_EN=0)。")
            else:
                self._append_log("rx", "I FOC_SYS: 当前无故障锁存。")
            return
        if verb == "stop":
            targets = match_targets(parts[1]) if len(parts) >= 2 else [0, 1]
            for i in targets:
                self.sim_enabled[i] = False
                self.sim_target_rpm[i] = 0.0
                self.sim_align_sec[i] = 0.0
                self.sim_integrator[i] = 0.0
                self.sim_stall_sec[i] = 0.0
            if not any(self.sim_enabled):
                self.driver_enabled = False
                if not self.fault_active:
                    self.system_state = "STANDBY_IDLE"
                self._append_log("rx", "I FOC_SYS: 已安全封波 M0/M1、停止定时并拉低 M_EN=0，进入安全待机。")
            else:
                self._append_log("rx", f"I FOC_SYS: 已停止目标电机 (当前使能: M0={int(self.sim_enabled[0])}, M1={int(self.sim_enabled[1])})")
            return
        if verb == "start":
            if self.fault_active:
                self._append_log("fault", "W FOC_SYS: 处于故障锁存状态，请先输入 reset 清除故障!")
                return
            targets = match_targets(parts[1]) if len(parts) >= 2 else [0, 1]
            self.driver_enabled = True
            self.system_state = "RUNNING_ACTIVE"
            for i in targets:
                was_off = not self.sim_enabled[i]
                self.sim_enabled[i] = True
                rpm = sanitize_speed_rpm(self.sim_saved_rpm[i])
                if abs(rpm) < 1.0:
                    rpm = 300.0
                self.sim_saved_rpm[i] = rpm
                self.sim_target_rpm[i] = rpm
                if was_off:
                    self.sim_align_sec[i] = 0.25
                    self.sim_grace_sec[i] = 0.70
                    self.sim_ramp_rpm[i] = 0.0
                    self.sim_integrator[i] = 0.0
            self._append_log(
                "rx",
                f"I FOC_SYS: 已启动方案 A 直接无感双闭环 "
                f"(M0={'ON' if self.sim_enabled[0] else 'OFF'} {self.sim_target_rpm[0]:.0f} RPM, "
                f"M1={'ON' if self.sim_enabled[1] else 'OFF'} {self.sim_target_rpm[1]:.0f} RPM)",
            )
            return
        if verb == "s" and len(parts) >= 2:
            if self.fault_active:
                self._append_log("fault", "W FOC_SYS: 处于故障锁存状态，请先输入 reset 清除故障!")
                return
            if len(parts) == 2:
                targets = [0, 1]
                rpm_raw = parts[1]
            else:
                targets = match_targets(parts[1])
                rpm_raw = parts[2]
            try:
                rpm_val = sanitize_speed_rpm(float(rpm_raw))
            except ValueError:
                self._append_log("fault", f"W FOC_CMD: 无法解析转速值 '{rpm_raw}'")
                return
            if abs(rpm_val) < 1.0:
                self._handle_sim_command("stop " + (parts[1] if len(parts) >= 3 else "all"))
                return
            self.driver_enabled = True
            self.system_state = "RUNNING_ACTIVE"
            for i in targets:
                was_off = not self.sim_enabled[i]
                self.sim_enabled[i] = True
                self.sim_saved_rpm[i] = rpm_val
                self.sim_target_rpm[i] = rpm_val
                if was_off:
                    self.sim_align_sec[i] = 0.25
                    self.sim_grace_sec[i] = 0.70
                    self.sim_ramp_rpm[i] = 0.0
                    self.sim_integrator[i] = 0.0
            self._append_log(
                "rx",
                f"I FOC_SYS: 已设置转速 (M0={'ON' if self.sim_enabled[0] else 'OFF'} {self.sim_target_rpm[0]:+.0f} RPM, "
                f"M1={'ON' if self.sim_enabled[1] else 'OFF'} {self.sim_target_rpm[1]:+.0f} RPM)",
            )
            return

        self._append_log("fault", f"W FOC_CMD: 未知命令 '{cmd}'，输入 help 查看速查表。")

    def _sim_loop(self) -> None:
        dt = 0.05
        last_telem_log = 0.0
        while True:
            time.sleep(dt)
            now = time.monotonic()
            with self.lock:
                if self.mode != "sim":
                    continue
                for i in (0, 1):
                    self.sim_phase[i] += dt * (2.3 + i * 0.9)
                    if not self.sim_enabled[i] or self.fault_active:
                        self.sim_actual_rpm[i] *= 0.80
                        if abs(self.sim_actual_rpm[i]) < 2.0:
                            self.sim_actual_rpm[i] = 0.0
                        self.motors[i]["mode"] = "OFF"
                        self.motors[i]["rpm"] = round(self.sim_actual_rpm[i], 1)
                        self.motors[i]["target_rpm"] = 0.0
                        self.motors[i]["iq"] = round(0.008 * math.sin(self.sim_phase[i]), 3)
                        self.motors[i]["id"] = round(0.006 * math.cos(self.sim_phase[i]), 3)
                        self.motors[i]["psi_mwb"] = 6.78
                        continue

                    if self.sim_align_sec[i] > 0.0:
                        self.sim_align_sec[i] = max(0.0, self.sim_align_sec[i] - dt)
                        self.sim_actual_rpm[i] = 0.0
                        self.motors[i]["mode"] = "ALIGN"
                        self.motors[i]["rpm"] = 0.0
                        self.motors[i]["target_rpm"] = self.sim_target_rpm[i]
                        self.motors[i]["id"] = round(0.400 + 0.008 * math.sin(self.sim_phase[i] * 3.0), 3)
                        self.motors[i]["iq"] = round(0.005 * math.cos(self.sim_phase[i] * 2.0), 3)
                        self.motors[i]["psi_mwb"] = 6.78
                        if self.sim_align_sec[i] == 0.0:
                            sign = 1.0 if self.sim_target_rpm[i] >= 0.0 else -1.0
                            self.sim_ramp_rpm[i] = sign * 120.0
                            self.sim_integrator[i] = sign * 0.06
                            self.sim_grace_sec[i] = 0.70
                        continue

                    # Smooth ramp at 600 RPM/s + zero-crossing Scheme A reversal
                    target = self.sim_target_rpm[i]
                    step = 600.0 * dt
                    diff = target - self.sim_ramp_rpm[i]
                    if diff > step:
                        self.sim_ramp_rpm[i] += step
                    elif diff < -step:
                        self.sim_ramp_rpm[i] -= step
                    else:
                        self.sim_ramp_rpm[i] = target

                    if (target * self.sim_ramp_rpm[i] < 0.0) and abs(self.sim_ramp_rpm[i]) <= 120.0:
                        self.sim_align_sec[i] = 0.25
                        self.sim_stall_sec[i] = 0.0
                        self.sim_actual_rpm[i] = 0.0
                        continue

                    # Simplified load + friction + speed PI response
                    dir_sign = 1.0 if self.sim_ramp_rpm[i] >= 0.0 else -1.0
                    load_i = self.sim_load_amp[i]
                    err_rpm = self.sim_ramp_rpm[i] - self.sim_actual_rpm[i]
                    self.sim_integrator[i] = max(-0.75, min(0.75, self.sim_integrator[i] + 0.008 * err_rpm * dt))
                    iq_cmd = max(-0.75, min(0.75, 0.0018 * err_rpm + self.sim_integrator[i]))

                    # If load exceeds torque cap (0.75 A), motor stalls rapidly
                    friction_i = 0.015
                    avail_i = iq_cmd - dir_sign * (friction_i + load_i)
                    if load_i >= 0.74:
                        self.sim_actual_rpm[i] *= 0.65
                        if abs(self.sim_actual_rpm[i]) < 8.0:
                            self.sim_actual_rpm[i] = 0.0
                        iq_cmd = dir_sign * 0.75
                    else:
                        noise = (11.0 if abs(self.sim_ramp_rpm[i]) < 220 else 5.5) * math.sin(self.sim_phase[i] * 2.1)
                        self.sim_actual_rpm[i] += (self.sim_ramp_rpm[i] - self.sim_actual_rpm[i]) * 0.35 + avail_i * 45.0
                        self.sim_actual_rpm[i] += noise * 0.18

                    psi_wave = 6.78 + (0.65 if abs(self.sim_actual_rpm[i]) < 220 else 0.32) * math.sin(self.sim_phase[i] * 3.2)
                    self.motors[i]["mode"] = "SL_SPD"
                    self.motors[i]["rpm"] = round(self.sim_actual_rpm[i], 1)
                    self.motors[i]["target_rpm"] = round(self.sim_target_rpm[i], 1)
                    self.motors[i]["iq"] = round(iq_cmd, 3)
                    self.motors[i]["id"] = round(0.010 * math.sin(self.sim_phase[i] * 4.0), 3)
                    self.motors[i]["psi_mwb"] = round(psi_wave, 2)

                    # Stall detection mirroring firmware (|Iq|>=0.62 & |RPM|<45 for 800 ms)
                    if self.sim_grace_sec[i] > 0.0:
                        self.sim_grace_sec[i] = max(0.0, self.sim_grace_sec[i] - dt)
                        self.sim_stall_sec[i] = 0.0
                    elif abs(iq_cmd) >= 0.62 and abs(self.sim_actual_rpm[i]) < 45.0:
                        self.sim_stall_sec[i] += dt
                        if self.sim_stall_sec[i] >= 0.80:
                            self.fault_active = True
                            self.system_state = "FAULT_LATCHED"
                            self.driver_enabled = False
                            self.fault_reason = "检测到电机堵转/失步，已双路封波停机"
                            self.fault_motor = f"M{i}"
                            ia = 0.68 * dir_sign
                            ib = -0.34 * dir_sign
                            ic = -(ia + ib)
                            self.fault_currents = f"Ia={ia:+.3f} A, Ib={ib:+.3f} A, Ic={ic:+.3f} A"
                            self.sim_enabled = [False, False]
                            self.sim_target_rpm = [0.0, 0.0]
                            self.sim_actual_rpm = [0.0, 0.0]
                            self._append_log("fault", f"E FOC_SYS: [FAULT] 双电机故障封波停机: {self.fault_reason} (Fault_Motor=M{i})")
                            self._append_log("fault", f"E FOC_SYS: [FAULT] 故障瞬间电流: {self.fault_currents} | M_EN=0")
                            self._append_log("fault", "E FOC_SYS: [FAULT] 排查异常后请输入 reset 清除故障锁存。")
                            break
                    else:
                        self.sim_stall_sec[i] = max(0.0, self.sim_stall_sec[i] - dt)

                self.last_update_ts = time.time()
                self._record_history_point()
                if self.telemetry_print_on and (now - last_telem_log >= 0.5):
                    last_telem_log = now
                    m0, m1 = self.motors[0], self.motors[1]
                    self._append_log(
                        "rx",
                        f"I FOC_SYS: [TELEM] M0({m0['mode']}): RPM={m0['rpm']:+6.1f}/{m0['target_rpm']:+6.1f} "
                        f"Iq={m0['iq']:+.3f} Id={m0['id']:+.3f} Psi={m0['psi_mwb']:.2f} | "
                        f"M1({m1['mode']}): RPM={m1['rpm']:+6.1f}/{m1['target_rpm']:+6.1f} "
                        f"Iq={m1['iq']:+.3f} Id={m1['id']:+.3f} Psi={m1['psi_mwb']:.2f} | "
                        f"Ov={self.overrun_count} Loop={self.loop_avg_us:.1f}/{self.loop_max_us:.1f} us",
                    )

    def get_snapshot(self, since_log_seq: int = 0) -> Dict[str, Any]:
        with self.lock:
            new_logs = [entry for entry in self.logs if entry["seq"] > since_log_seq]
            return {
                "mode": self.mode,
                "port": self.port_name,
                "baudrate": self.baudrate,
                "system_state": self.system_state,
                "vbus_volt": round(self.vbus_volt, 2),
                "driver_enabled": self.driver_enabled,
                "telemetry_print_on": self.telemetry_print_on,
                "overrun_count": self.overrun_count,
                "isr_max_us": round(self.isr_max_us, 1),
                "loop_avg_us": round(self.loop_avg_us, 1),
                "loop_max_us": round(self.loop_max_us, 1),
                "fault_active": self.fault_active,
                "fault_reason": self.fault_reason,
                "fault_motor": self.fault_motor,
                "fault_currents": self.fault_currents,
                "motors": [dict(self.motors[0]), dict(self.motors[1])],
                "history": list(self.history),
                "logs": new_logs,
                "log_seq": self.log_seq,
                "ports": self.list_ports(),
                "params": {
                    "rs_ohm": 8.300,
                    "ls_mh": 1.310,
                    "psi_mwb": 6.780,
                    "vdt_v": 0.040,
                    "pole_pairs": 7,
                    "pwm_khz": 16,
                    "foc_khz": 8,
                    "speed_hz": 1000,
                    "cur_bw_hz": 250,
                    "cur_kp": 2.058,
                    "cur_ki": 13037.6,
                    "spd_kp": 0.00038,
                    "spd_ki": 0.00220,
                    "spd_beta": 0.65,
                    "obs_gamma": "3.5e6",
                    "pll_bw_hz": 25,
                    "iq_max_a": 0.95,
                    "ocp_a": 1.50,
                    "vbus_window": "9.0–15.0 V",
                },
                "bode": {
                    "running": self.bode_running,
                    "type": self.bode_type,
                    "motor": self.bode_motor,
                    "total": self.bode_total_points,
                    "fs_hz": self.bode_fs_hz,
                    "bw_hz": self.bode_bw_hz,
                    "peak_db": self.bode_peak_db,
                    "status": self.bode_status,
                    "points": list(self.bode_points),
                    "saved_runs": list(self.bode_saved_runs),
                },
            }


CONTROLLER = FocHostController()


class FocHttpHandler(BaseHTTPRequestHandler):
    def log_message(self, format: str, *args: Any) -> None:
        return  # Keep console clean

    def _send_json(self, payload: Dict[str, Any], status: int = HTTPStatus.OK) -> None:
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _read_json(self) -> Dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        return json.loads(raw.decode("utf-8"))

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        if parsed.path in ("/", "/index.html"):
            with open(INDEX_HTML_PATH, "rb") as f:
                html = f.read()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)
            return
        if parsed.path == "/api/state":
            since = 0
            if "since=" in parsed.query:
                try:
                    since = int(parsed.query.split("since=")[1].split("&")[0])
                except ValueError:
                    since = 0
            self._send_json(CONTROLLER.get_snapshot(since))
            return
        if parsed.path == "/api/ports":
            self._send_json({"ports": CONTROLLER.list_ports()})
            return
        self._send_json({"error": "not found"}, HTTPStatus.NOT_FOUND)

    def do_POST(self) -> None:
        parsed = urlparse(self.path)
        try:
            body = self._read_json()
        except Exception as exc:
            self._send_json({"ok": False, "error": f"JSON 无效: {exc}"}, HTTPStatus.BAD_REQUEST)
            return

        if parsed.path == "/api/connect":
            port = str(body.get("port", "")).strip()
            baud = int(body.get("baudrate", 115200))
            if not port:
                self._send_json({"ok": False, "error": "请选择串口"}, HTTPStatus.BAD_REQUEST)
                return
            self._send_json(CONTROLLER.connect_serial(port, baud))
            return
        if parsed.path == "/api/simulate":
            self._send_json(CONTROLLER.start_simulation())
            return
        if parsed.path == "/api/disconnect":
            self._send_json(CONTROLLER.disconnect())
            return
        if parsed.path == "/api/command":
            self._send_json(CONTROLLER.send_command(str(body.get("command", ""))))
            return
        if parsed.path == "/api/sim_load":
            motor_id = int(body.get("motor_id", 0))
            load_amp = float(body.get("load_amp", 0.0))
            self._send_json(CONTROLLER.set_sim_load(motor_id, load_amp))
            return
        if parsed.path == "/api/clear_history":
            CONTROLLER.clear_history()
            self._send_json({"ok": True})
            return
        if parsed.path == "/api/bode/start":
            sw_type = str(body.get("type", "cur"))
            motor_id = int(body.get("motor", 0))
            self._send_json(CONTROLLER.start_bode(sw_type, motor_id))
            return
        if parsed.path == "/api/bode/stop":
            self._send_json(CONTROLLER.stop_bode())
            return
        if parsed.path == "/api/bode/clear":
            self._send_json(CONTROLLER.clear_bode())
            return

        self._send_json({"ok": False, "error": "unknown endpoint"}, HTTPStatus.NOT_FOUND)


def main() -> None:
    server = ThreadingHTTPServer((HOST_ADDR, HOST_PORT), FocHttpHandler)
    url = f"http://{HOST_ADDR}:{HOST_PORT}/"
    print("=" * 64)
    print(f" Dengfoc-V4 双电机无感 FOC 上位机已启动: {url}")
    print(" 支持真实串口 (COM8 @ 115200) 与内置 2208 模拟演示模式")
    print(" 按 Ctrl+C 关闭上位机")
    print("=" * 64)
    if os.environ.get("FOC_UI_NO_BROWSER") != "1":
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n正在关闭串口与上位机服务...")
    finally:
        CONTROLLER.disconnect()
        server.server_close()


if __name__ == "__main__":
    main()
