#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
puente_switch.py - Puente entre la app QAV250 del Switch y la Pixhawk (PX4).

  Switch --USB--> esta laptop --USB serial/radio--> Pixhawk 6C

Uso:
  python3 puente_switch.py                      # USB del Switch + UDP (vista previa PC), Pixhawk por USB
  python3 puente_switch.py --max-acelerador 35  # tope duro (%), el Switch nunca puede pasarlo
  python3 puente_switch.py --pixhawk /dev/ttyUSB0 --baud 57600   # por radio de telemetria

Seguridad (siempre activa, no depende del Switch):
  - Si no llegan ordenes del Switch por 0.3 s: acelerador a 0 y DESARMA.
  - Kill (B en el Switch): desarmado forzado inmediato, repetido.
  - Solo arma si el acelerador esta en 0, y solo con la Pixhawk conectada.
  - Tope duro de acelerador (--max-acelerador) y de prueba de motores (15 %).
  - Ctrl+C: desarma antes de salir.
Bitacora: logs/puente-<fecha>.log
"""
import argparse
import collections
import contextlib
import datetime
import io
import queue
import re
import glob
import math
import os
import socket
import struct
import sys
import threading
import time

from pymavlink import mavutil
from rich.console import Console
from rich.live import Live
from rich.table import Table
from rich.text import Text

BASE = os.path.dirname(os.path.abspath(__file__))
ML = mavutil.mavlink

# ------------------------------------------------------------------ protocolo (espejo de protocol.h)
QL_MAGIC, QL_VERSION, QL_CTRL, QL_TELEM, QL_REPLY, QL_UDP_PORT = 0x5141, 1, 1, 2, 3, 47250
CTRL_FMT = "<HBBII hhhH BBBBBBBB I HBB28s"
REPLY_FMT = "<HBBHBBHHBB114s"
assert struct.calcsize(REPLY_FMT) == 128
TELEM_FMT = "<HBBIII BBBB HhbB hhh hhh 4H H 3H i 3B B B H B 50s hB 9x"
assert struct.calcsize(CTRL_FMT) == 64 and struct.calcsize(TELEM_FMT) == 128
SWITCH_VID, SWITCH_PID = 0x057E, 0x3000
LINK_TIMEOUT = 0.3


class Log:
    def __init__(self):
        os.makedirs(os.path.join(BASE, "logs"), exist_ok=True)
        self.path = os.path.join(BASE, "logs", f"puente-{datetime.datetime.now():%Y%m%d-%H%M%S}.log")
        self.f = open(self.path, "a", encoding="utf-8")
        self.lock = threading.Lock()
        self.recent = []

    def __call__(self, *a, show=True):
        line = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3] + " " + " ".join(str(x) for x in a)
        with self.lock:
            self.f.write(line + "\n")
            self.f.flush()
            os.fsync(self.f.fileno())
            if show:
                self.recent.append(line[:110])
                self.recent = self.recent[-8:]


# ------------------------------------------------------------------ Pixhawk
class Pixhawk:
    def __init__(self, port, baud, log):
        self.port_arg, self.baud, self.log = port, baud, log
        self.m = None
        self.lock = threading.Lock()
        self.st = dict(connected=False, armed=False, nav_state=0, batt_mv=0, batt_ca=-1, batt_pct=-1, cells=4,
                       roll=0.0, pitch=0.0, yaw=0.0, rs=0.0, ps=0.0, ys=0.0, vib=(0, 0, 0), alt=0.0,
                       ver=(0, 0, 0), status="", status_sev=6, status_seq=0, motors=[0.0] * 4, last_hb=0)
        self.status_q = collections.deque(maxlen=60)   # mensajes de PX4 por entregar al Switch
        self.serial_q = queue.Queue()                   # salida de la consola nsh
        self.log_q = queue.Queue()                      # LOG_ENTRY / LOG_DATA
        self.params = {}                                # nombre -> (valor, tipo, t)
        self.pcv = threading.Condition()
        self.out_dis = {}  # (port, ch) -> valor desarmado (0 = DShot)
        self.servo = {}
        self.cells = 4
        threading.Thread(target=self._run, daemon=True).start()

    def _find_port(self):
        if self.port_arg:
            return self.port_arg if os.path.exists(self.port_arg) else None
        c = sorted(glob.glob("/dev/serial/by-id/*PX4*") + glob.glob("/dev/serial/by-id/*Pixhawk*"))
        return c[0] if c else None

    def send(self, fn, *a):
        with self.lock:
            if self.m:
                try:
                    getattr(self.m.mav, fn)(*a)
                except Exception as e:
                    self.log("ERROR envio", fn, e)

    def command(self, cmd, *p):
        p = list(p) + [0] * (7 - len(p))
        self.send("command_long_send", 1, 1, cmd, 0, *p)

    def _run(self):
        while True:
            port = self._find_port()
            if not port:
                self.st["connected"] = False
                time.sleep(1)
                continue
            try:
                m = mavutil.mavlink_connection(port, baud=self.baud, source_system=255, source_component=190)
                hb = None
                t0 = time.time()
                while time.time() - t0 < 6 and hb is None:
                    m.mav.heartbeat_send(ML.MAV_TYPE_GCS, ML.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                    r = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
                    if r and r.autopilot != ML.MAV_AUTOPILOT_INVALID and r.get_srcComponent() == 1:
                        hb = r
                if hb is None:
                    m.close()
                    time.sleep(1)
                    continue
                with self.lock:
                    self.m = m
                self.log("Pixhawk conectada en", port)
                for mid, hz in ((30, 30), (1, 2), (147, 2), (241, 4), (36, 20), (375, 20), (74, 20), (245, 10), (253, 0)):
                    if hz:
                        self.command(ML.MAV_CMD_SET_MESSAGE_INTERVAL, mid, 1e6 / hz)
                self.command(ML.MAV_CMD_REQUEST_MESSAGE, 148)
                self.st["connected"] = True
                self.st["last_hb"] = time.time()
                threading.Thread(target=self._check_safety_params, daemon=True).start()
                last_gcs_hb = 0
                while True:
                    now = time.time()
                    if now - last_gcs_hb > 0.2:  # 5 Hz: PX4 nunca debe creer que se perdio el enlace
                        self.send("heartbeat_send", ML.MAV_TYPE_GCS, ML.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                        last_gcs_hb = now
                    if now - self.st["last_hb"] > 3:
                        raise IOError("sin heartbeat de la Pixhawk")
                    msg = m.recv_match(blocking=True, timeout=0.05)
                    if msg is None:
                        continue
                    self._handle(msg)
            except Exception as e:
                self.log("Pixhawk desconectada:", e)
                with self.lock:
                    try:
                        if self.m:
                            self.m.close()
                    except Exception:
                        pass
                    self.m = None
                self.st["connected"] = False
                self.st["armed"] = False
                time.sleep(1)

    def _handle(self, msg):
        t = msg.get_type()
        s = self.st
        if msg.get_srcSystem() != 1:
            return
        if t == "HEARTBEAT" and msg.get_srcComponent() == 1:
            s["armed"] = bool(msg.base_mode & ML.MAV_MODE_FLAG_SAFETY_ARMED)
            s["nav_state"] = (msg.custom_mode >> 16) & 0xFF
            s["last_hb"] = time.time()
        elif t == "ATTITUDE":
            s.update(roll=math.degrees(msg.roll), pitch=math.degrees(msg.pitch), yaw=math.degrees(msg.yaw),
                     rs=math.degrees(msg.rollspeed), ps=math.degrees(msg.pitchspeed), ys=math.degrees(msg.yawspeed))
        elif t == "SYS_STATUS":
            if msg.voltage_battery not in (0, 65535):
                s["batt_mv"] = msg.voltage_battery
            s["batt_ca"] = msg.current_battery
            s["batt_pct"] = msg.battery_remaining
        elif t == "VIBRATION":
            s["vib"] = (msg.vibration_x, msg.vibration_y, msg.vibration_z)
        elif t == "VFR_HUD":
            s["alt"] = msg.alt
            s["climb"] = msg.climb
        elif t == "EXTENDED_SYS_STATE":
            s["landed"] = msg.landed_state
        elif t == "AUTOPILOT_VERSION":
            v = msg.flight_sw_version
            s["ver"] = ((v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF)
        elif t == "STATUSTEXT":
            self.status_q.append((msg.severity, msg.text))
            self.log("PX4:", msg.text)
        elif t == "SERIAL_CONTROL":
            self.serial_q.put(bytes(msg.data[:msg.count]))
        elif t == "PARAM_VALUE":
            v = msg.param_value
            if msg.param_type in (1, 2, 3, 4, 5, 6):  # enteros codificados en el float
                v = struct.unpack("<i", struct.pack("<f", v))[0]
            with self.pcv:
                self.params[msg.param_id] = (v, msg.param_type, time.time())
                self.pcv.notify_all()
        elif t in ("LOG_ENTRY", "LOG_DATA"):
            self.log_q.put(msg)
        elif t == "SERVO_OUTPUT_RAW":
            vals = [msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw]
            self.servo[msg.port] = vals
            self._motors()
        elif t == "ACTUATOR_OUTPUT_STATUS":
            self.servo["act"] = [msg.actuator[i] for i in range(4)]
            self._motors()

    def _check_safety_params(self):
        """COM_DL_LOSS_T muy corto + NAV_DLL_ACT=desarmar apago el dron en el aire (29-nov). Nunca menos de 5 s."""
        time.sleep(1.5)
        try:
            p = self.param_get("COM_DL_LOSS_T")
            if p and p[0] < 5:
                self.param_set("COM_DL_LOSS_T", 5)
                self.log(f"COM_DL_LOSS_T estaba en {p[0]} s; lo subi a 5 s para que no desarme en el aire")
        except Exception as e:
            self.log("No pude revisar COM_DL_LOSS_T:", e)

    # ---------------------------------------------------------------- consola nsh por MAVLink
    def shell(self, cmd, timeout=4.0):
        if not self.m:
            raise IOError("sin Pixhawk")
        while not self.serial_q.empty():
            self.serial_q.get_nowait()
        data = (cmd + "\n").encode()
        flags = 2 | 4  # RESPOND | EXCLUSIVE
        for i in range(0, len(data), 70):
            ch = data[i:i + 70]
            self.send("serial_control_send", 10, flags, 0, 0, len(ch), list(ch) + [0] * (70 - len(ch)))
        out, t0, last = b"", time.time(), time.time()
        while time.time() - t0 < timeout:
            try:
                out += self.serial_q.get(timeout=0.08)
                last = time.time()
            except queue.Empty:
                self.send("serial_control_send", 10, flags, 0, 0, 0, [0] * 70)
            txt = out.decode("utf-8", "replace")
            if txt.rstrip().endswith("nsh>") and time.time() - last > 0.15 and len(txt) > len(cmd):
                break
        txt = re.sub(r"\x1b\[[0-9;?]*[A-Za-z]", "", out.decode("utf-8", "replace")).replace("\r", "")
        lines = [l for l in txt.split("\n")]
        # quita el eco del comando y el prompt final
        while lines and (not lines[0].strip() or lines[0].strip().endswith(cmd.strip()) or lines[0].strip() == "nsh>"):
            lines.pop(0)
        while lines and (not lines[-1].strip() or lines[-1].strip().startswith("nsh>")):
            lines.pop()
        return "\n".join(lines)

    # ---------------------------------------------------------------- parametros
    def param_get(self, name, tries=3):
        for _ in range(tries):
            t0 = time.time()
            self.send("param_request_read_send", 1, 1, name.encode(), -1)
            with self.pcv:
                while time.time() - t0 < 1.0:
                    p = self.params.get(name)
                    if p and p[2] >= t0:
                        return p
                    self.pcv.wait(0.1)
        return None

    def param_set(self, name, value):
        cur = self.params.get(name) or self.param_get(name)
        if not cur:
            raise KeyError(f"{name} no existe")
        typ = cur[1]
        is_int = typ in (1, 2, 3, 4, 5, 6)
        enc = struct.unpack("<f", struct.pack("<i", int(round(value))))[0] if is_int else float(value)
        for _ in range(3):
            t0 = time.time()
            self.send("param_set_send", 1, 1, name.encode(), enc, typ)
            with self.pcv:
                while time.time() - t0 < 1.5:
                    p = self.params.get(name)
                    if p and p[2] >= t0:
                        return p
                    self.pcv.wait(0.1)
        raise IOError(f"{name}: sin respuesta")

    # ---------------------------------------------------------------- registros de vuelo
    def logs_list(self):
        while not self.log_q.empty():
            self.log_q.get_nowait()
        self.send("log_request_list_send", 1, 1, 0, 0xFFFF)
        ents, total, t = {}, None, time.time()
        while time.time() - t < 3:
            try:
                x = self.log_q.get(timeout=0.3)
            except queue.Empty:
                if total is not None:
                    break
                continue
            if x.get_type() != "LOG_ENTRY":
                continue
            total = x.num_logs
            ents[x.id] = x
            t = time.time()
            if total and len(ents) >= total:
                break
        return [ents[k] for k in sorted(ents)]

    def log_download(self, e, path):
        tam = e.size
        datos = bytearray(tam)
        hecho = [False] * ((tam + 89) // 90)
        while not self.log_q.empty():
            self.log_q.get_nowait()
        self.send("log_request_data_send", 1, 1, e.id, 0, 0xFFFFFFFF)
        ultimo, t0 = time.time(), time.time()
        while not all(hecho):
            if time.time() - t0 > 120:
                raise IOError("descarga demasiado lenta")
            try:
                x = self.log_q.get(timeout=0.3)
                if x.get_type() == "LOG_DATA" and x.id == e.id:
                    datos[x.ofs:x.ofs + x.count] = bytes(x.data[:x.count])
                    if x.ofs // 90 < len(hecho):
                        hecho[x.ofs // 90] = True
                    ultimo = time.time()
            except queue.Empty:
                pass
            if time.time() - ultimo > 0.5:
                faltan = [i for i, h in enumerate(hecho) if not h]
                if faltan:
                    a = faltan[0]
                    b = a
                    while b + 1 < len(hecho) and not hecho[b + 1] and b - a < 2000:
                        b += 1
                    self.send("log_request_data_send", 1, 1, e.id, a * 90, (b - a + 1) * 90)
                ultimo = time.time()
        self.send("log_request_end_send", 1, 1)
        with open(path, "wb") as f:
            f.write(datos)
            f.flush()
            os.fsync(f.fileno())

    def _motors(self):
        out = [0.0] * 4
        armed = self.st["armed"]
        for key, vals in self.servo.items():
            for i, v in enumerate(vals):
                if not armed and v is not None:
                    self.out_dis[(key, i)] = v
                dis = self.out_dis.get((key, i), 0)
                if v is None or v <= 0:
                    lvl = 0.0
                elif dis == 0:   # DShot: 0 desarmado, 109..1999
                    lvl = (v - 109) / 1890.0 if v > 109 else 0.0
                else:            # PWM
                    lvl = (v - 1000) / 1000.0
                out[i] = max(out[i], min(1.0, max(0.0, lvl)))
        self.st["motors"] = out


# ------------------------------------------------------------------ transportes del Switch
class Transports:
    def __init__(self, log, use_usb=True, use_udp=True):
        self.log = log
        self.ctrl = None
        self.ctrl_t = 0.0
        self.src = "-"
        self.telem = b""
        self.usb_state = "buscando" if use_usb else "apagado"
        self.udp_addr = None
        self.rx = 0
        self.replies = collections.deque()
        if use_usb:
            threading.Thread(target=self._usb, daemon=True).start()
        if use_udp:
            threading.Thread(target=self._udp, daemon=True).start()

    def _got(self, data, src):
        if len(data) < 64:
            return
        f = struct.unpack(CTRL_FMT, data[:64])
        if f[0] != QL_MAGIC or f[2] != QL_CTRL:
            return
        keys = ("magic", "version", "type", "seq", "t_ms", "roll", "pitch", "yaw", "throttle", "want_armed", "kill",
                "motor_test", "motor_pct", "mode", "throttle_cap", "screen", "flags", "ack_telem_seq",
                "rpc_seq", "rpc_op", "rpc_len", "rpc_data")
        self.ctrl = dict(zip(keys, f))
        self.ctrl_t = time.time()
        self.src = src
        self.rx += 1

    def _usb(self):
        try:
            import usb.core
            import usb.util
        except ImportError:
            self.usb_state = "falta pyusb"
            return
        while True:
            dev = usb.core.find(idVendor=SWITCH_VID, idProduct=SWITCH_PID)
            if dev is None:
                self.usb_state = "esperando el Switch (abre la app)"
                time.sleep(0.5)
                continue
            try:
                try:
                    dev.set_configuration()
                except usb.core.USBError:
                    pass
                cfg = dev.get_active_configuration()
                intf = cfg[(0, 0)]
                ep_out = usb.util.find_descriptor(intf, custom_match=lambda e: usb.util.endpoint_direction(e.bEndpointAddress) == usb.util.ENDPOINT_OUT)
                ep_in = usb.util.find_descriptor(intf, custom_match=lambda e: usb.util.endpoint_direction(e.bEndpointAddress) == usb.util.ENDPOINT_IN)
                self.usb_state = "conectado"
                self.log("Switch conectado por USB")
                last_tx = 0
                while True:
                    try:
                        data = bytes(ep_in.read(64, timeout=30))
                        self._got(data, "USB")
                    except usb.core.USBTimeoutError:
                        pass
                    now = time.time()
                    if self.telem and now - last_tx >= 0.04:
                        try:
                            ep_out.write(self.telem, timeout=60)
                        except usb.core.USBTimeoutError:
                            pass
                        last_tx = now
                    for _ in range(12):  # respuestas pendientes
                        if not self.replies:
                            break
                        pkt = self.replies[0]
                        try:
                            ep_out.write(pkt, timeout=100)
                            self.replies.popleft()
                        except usb.core.USBTimeoutError:
                            break
            except usb.core.USBError as e:
                if e.errno == 13:
                    self.usb_state = "sin permiso: instala la regla udev (ver README)"
                    time.sleep(2)
                else:
                    self.usb_state = "reconectando"
                    self.log("USB del Switch:", e)
                    time.sleep(0.5)
            finally:
                try:
                    usb.util.dispose_resources(dev)
                except Exception:
                    pass

    def _udp(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("0.0.0.0", QL_UDP_PORT))
        s.settimeout(0.04)
        last_tx = 0
        while True:
            try:
                data, addr = s.recvfrom(512)
                self.udp_addr = addr
                self._got(data, "UDP")
            except socket.timeout:
                pass
            now = time.time()
            if self.udp_addr and self.telem and now - last_tx >= 0.04 and now - self.ctrl_t < 2:
                try:
                    s.sendto(self.telem, self.udp_addr)
                except OSError:
                    pass
                last_tx = now
            while self.udp_addr and self.replies and self.src == "UDP":
                try:
                    s.sendto(self.replies.popleft(), self.udp_addr)
                except OSError:
                    break


# ------------------------------------------------------------------ logica de control
class Bridge:
    def __init__(self, args):
        self.args = args
        self.log = Log()
        self.px = Pixhawk(args.pixhawk, args.baud, self.log)
        self.tr = Transports(self.log, not args.sin_usb, not args.sin_udp)
        self.max_thr = max(0.05, min(args.max_acelerador, 80) / 100.0)
        self.prev_want = False
        self.prev_fresh = False
        self.arm_tries = 0
        self.last_arm_cmd = 0
        self.last_kill = 0
        self.last_mt = 0
        self.mt_active = 0
        self.applied = 0.0
        self.tseq = 0
        self.disarm_t = 0
        self.reason = ""
        self.last_rpc = None
        self.rpc_q = queue.Queue()
        self.rpc_last_txt = ""
        self.locator = threading.Event()
        self.cur_status = ("", 6)
        self.status_seq = 0
        self.t_start = time.time()
        threading.Thread(target=self._rpc_worker, daemon=True).start()

    def arm(self):
        self.px.command(ML.MAV_CMD_DO_SET_MODE, ML.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 1)  # PX4 MANUAL (estabilizado)
        self.px.command(ML.MAV_CMD_COMPONENT_ARM_DISARM, 1, 0)
        self.last_arm_cmd = time.time()

    def disarm(self, force=False):
        self.px.command(ML.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196 if force else 0)

    def step(self):
        now = time.time()
        c = self.tr.ctrl
        fresh = c is not None and now - self.tr.ctrl_t < LINK_TIMEOUT
        st = self.px.st
        armed = st["armed"]
        px_ok = st["connected"]

        if self.prev_fresh and not fresh:
            self.log("Se perdió el Switch: acelerador a 0 y desarmado")
        self.prev_fresh = fresh

        thr = 0.0
        roll = pitch = yaw = 0.0
        want = False
        if fresh:
            want = bool(c["want_armed"]) and not c["kill"]
            cap = min(self.max_thr, max(0.0, c["throttle_cap"] / 100.0))
            thr = min(cap, max(0.0, c["throttle"] / 1000.0))
            roll, pitch, yaw = c["roll"] / 1000.0, c["pitch"] / 1000.0, c["yaw"] / 1000.0
            if c["kill"]:
                if now - self.last_kill > 0.1:
                    self.disarm(force=True)
                    if now - self.last_kill > 1:
                        self.log("KILL desde el Switch")
                    self.last_kill = now
                thr = 0.0
        # sin enlace: desarmar
        if not fresh and armed and now - self.disarm_t > 0.2:
            self.disarm(force=True)
            self.disarm_t = now
        # flancos de armado
        if want and not self.prev_want:
            if not px_ok:
                self.log("No armo: no hay Pixhawk")
            elif thr > 0.001:
                self.log("No armo: el acelerador no está en 0")
            else:
                self.log("Armando a pedido del Switch")
                self.arm()
                self.arm_tries = 1
        if want and not armed and self.arm_tries and self.arm_tries < 3 and now - self.last_arm_cmd > 0.5 and thr < 0.001:
            self.arm()
            self.arm_tries += 1
        if armed:
            self.arm_tries = 0
        if not want and self.prev_want and armed:
            self.log("Desarmando a pedido del Switch")
            self.disarm()
            self.disarm_t = now
        if not want and armed and now - self.disarm_t > 0.6 and fresh:
            self.disarm(force=True)
            self.disarm_t = now
        self.prev_want = want

        # control manual (siempre, para que PX4 no pierda la entrada manual)
        z = thr if armed else 0.0
        self.applied = z
        self.px.send("manual_control_send", 1, int(pitch * 1000), int(roll * 1000), int(z * 1000), int(yaw * 1000), 0)

        # prueba de motores (solo desarmado)
        mt = c["motor_test"] if fresh and not armed and not c["kill"] else 0
        pct = min(15, max(3, c["motor_pct"])) / 100.0 if fresh else 0
        if mt and now - self.last_mt > 0.4:
            self.px.command(ML.MAV_CMD_ACTUATOR_TEST, pct, 1.0, 0, 0, 1100 + mt)
            self.last_mt = now
            if self.mt_active != mt:
                self.log(f"Prueba de motor {mt} al {pct * 100:.0f} %")
        if self.mt_active and self.mt_active != mt:
            self.px.command(ML.MAV_CMD_ACTUATOR_TEST, float("nan"), 0, 0, 0, 1100 + self.mt_active)
        self.mt_active = mt

        # peticiones del Switch (se ejecutan en otro hilo, una por una)
        if fresh and c["rpc_seq"] and c["rpc_seq"] != self.last_rpc:
            self.last_rpc = c["rpc_seq"]
            self.rpc_q.put((c["rpc_seq"], c["rpc_op"], bytes(c["rpc_data"][:c["rpc_len"]])))

        # mensajes de PX4: uno por paquete para que el Switch no pierda ninguno
        if self.px.status_q:
            sev, txt = self.px.status_q.popleft()
            self.cur_status = (txt, sev)
            self.status_seq = (self.status_seq + 1) & 0xFFFF

        # telemetria
        self.tseq += 1
        s = st
        status = self.cur_status[0].encode("utf-8", "replace")[:49]
        mot = [int(min(1, max(0, v)) * 1000) for v in s["motors"]]
        ack = c["seq"] if c else 0
        vib = [int(min(655, v) * 100) for v in s["vib"]]
        flags = (1 if self.tr.src == "USB" else 2) if fresh else 0
        self.tr.telem = struct.pack(
            TELEM_FMT, QL_MAGIC, QL_VERSION, QL_TELEM, self.tseq, ack, int(now * 1000) & 0xFFFFFFFF,
            int(px_ok), int(armed), s["nav_state"], 1,
            int(s["batt_mv"]), int(s["batt_ca"]), int(s["batt_pct"]), self.px.cells,
            int(s["roll"] * 100), int(s["pitch"] * 100), int(max(-32767, min(32767, s["yaw"] * 100))),
            int(max(-32767, min(32767, s["rs"] * 10))), int(max(-32767, min(32767, s["ps"] * 10))),
            int(max(-32767, min(32767, s["ys"] * 10))),
            *mot, int(self.applied * 1000), *vib, int(s["alt"] * 100),
            *s["ver"], flags, int(self.max_thr * 100), self.status_seq, self.cur_status[1], status,
            int(max(-32767, min(32767, s.get("climb", 0) * 100))), int(s.get("landed", 0)) if px_ok else 0)
        return fresh

    # ---------------------------------------------------------------- peticiones
    def _reply(self, seq, op, text, status=0):
        fixed, cur = [], b""
        for ch in text:  # partes de 114 bytes sin cortar un caracter UTF-8
            bb = ch.encode("utf-8", "replace")
            if len(cur) + len(bb) > 114:
                fixed.append(cur)
                cur = b""
            cur += bb
        if cur or not fixed:
            fixed.append(cur)
        n = len(fixed)
        for i, ch in enumerate(fixed):
            self.tr.replies.append(struct.pack(REPLY_FMT, QL_MAGIC, QL_VERSION, QL_REPLY, seq, op, status, i, n, len(ch), 0, ch))

    def _rpc_worker(self):
        while True:
            seq, op, data = self.rpc_q.get()
            try:
                status, txt = self._rpc(op, data)
            except Exception as e:
                status, txt = 1, f"Error: {e}"
            self.rpc_last_txt = f"op {op}: {'ok' if status == 0 else txt[:60]}"
            self._reply(seq, op, txt, status)

    LED_MODES = ["reset", "on", "off", "blink", "breathe", "flash"]
    LED_COLORS = ["red", "green", "blue", "yellow", "purple", "amber", "cyan", "white"]
    LED_SPEEDS = ["slow", "normal", "fast"]
    MELODIES = [
        "MFT160L8O5cegO6c",            # listo
        "MFT200L16O4cegO5cegO6c",      # subida
        "MFT200L16O6cO5geO5cO4ge",     # bajada
        "MFT140L8O5eP8eP8eL4c",        # aviso
        "MFT120L4O5cL8dL8eL4fL4gL2O6c",# escala
    ]

    def _locator(self):
        while self.locator.is_set():
            try:
                self.px.shell("tune_control play -m MFT255L16O6cPcPcPc", timeout=1.5)
            except Exception:
                pass
            for _ in range(15):
                if not self.locator.is_set():
                    return
                time.sleep(0.1)

    def _rpc(self, op, d):
        px, st = self.px, self.px.st
        if op == 10:  # INFO
            v = st["ver"]
            lines = [f"Puente|activo hace {int(time.time() - self.t_start)} s",
                     f"Tope duro|{self.max_thr * 100:.0f} %",
                     f"Switch por|{self.tr.src}",
                     f"Pixhawk|{'conectada' if st['connected'] else 'no conectada'}",
                     f"Puerto|{os.path.basename(px._find_port() or '-')}",
                     f"PX4|{v[0]}.{v[1]}.{v[2]}" if v[0] or v[1] else "PX4|-",
                     f"Bitácora|{os.path.basename(self.log.path)}"]
            return 0, "\n".join(lines)
        if not st["connected"]:
            return 1, "La Pixhawk no está conectada al puente."
        armed = st["armed"]
        if op == 2:  # LED
            mode = self.LED_MODES[min(d[0], 5)] if d else "reset"
            cmd = f"led_control {mode}"
            if mode not in ("reset", "off"):
                cmd += f" -c {self.LED_COLORS[min(d[1], 7)]}"
            if mode == "blink":
                cmd += f" -s {self.LED_SPEEDS[min(d[2], 2)]} -n {max(1, min(20, d[3]))}"
            out = px.shell(cmd, timeout=2)
            self.log("LED:", cmd)
            return 0, out or "ok"
        if op == 3:  # TUNE
            tid = d[0] if d else 0
            if tid == 0:
                self.locator.clear()
                return 0, px.shell("tune_control stop", timeout=2) or "ok"
            if tid == 253:
                if not self.locator.is_set():
                    self.locator.set()
                    threading.Thread(target=self._locator, daemon=True).start()
                return 0, "Buscando: el dron pita cada 1.5 s"
            if tid == 255:
                mel = self.MELODIES[min(d[1], len(self.MELODIES) - 1)]
                return 0, px.shell(f"tune_control play -m {mel}", timeout=2) or "ok"
            return 0, px.shell(f"tune_control play -t {max(1, min(19, tid))}", timeout=2) or "ok"
        if op == 4:  # PARAM_GET
            name = d.decode(errors="replace").strip("\0")
            p = px.param_get(name)
            if not p:
                return 1, f"{name} no existe"
            return 0, f"{name}={p[0]:.6g};{p[1]}" if isinstance(p[0], float) else f"{name}={p[0]};{p[1]}"
        if op == 5:  # PARAM_SET
            if armed:
                return 2, "No se cambian parámetros con los motores armados."
            val = struct.unpack("<f", d[:4])[0]
            name = d[5:].decode(errors="replace").strip("\0")
            p = px.param_set(name, val)
            self.log("PARAM", name, "=", p[0])
            return 0, f"{name}={p[0]:.6g};{p[1]}" if isinstance(p[0], float) else f"{name}={p[0]};{p[1]}"
        if op in (1, 6, 7, 9) and armed:
            return 2, "Desarma los motores primero."
        if op == 1:  # SHELL
            cmd = d.decode(errors="replace").strip("\0").strip()
            self.log("Consola:", cmd)
            return 0, px.shell(cmd, timeout=6) or "(sin salida)"
        if op == 6:  # CAL
            kind = d[0] if d else 0
            p = {1: (1, 0, 0, 0, 0), 2: (0, 0, 0, 0, 1), 3: (0, 0, 0, 0, 2), 4: (0, 1, 0, 0, 0)}.get(kind, (0, 0, 0, 0, 0))
            px.command(ML.MAV_CMD_PREFLIGHT_CALIBRATION, *p, 0, 0)
            self.log("Calibración", kind)
            return 0, "ok"
        if op == 7:  # REBOOT
            px.command(ML.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1)
            self.log("Reinicio de la Pixhawk pedido desde el Switch")
            return 0, "Reiniciando la Pixhawk"
        if op == 8:  # LOGS
            ents = px.logs_list()
            lines = []
            for e in ents:
                fecha = time.strftime("%Y-%m-%d %H:%M", time.localtime(e.time_utc)) if e.time_utc else "-"
                lines.append(f"{e.id}|{fecha}|{e.size // 1024}")
            return 0, "\n".join(lines) if lines else ""
        if op == 9:  # LOG_SUMMARY
            lid = struct.unpack("<H", d[:2])[0]
            ents = {e.id: e for e in px.logs_list()}
            if lid not in ents:
                return 1, "Ese registro ya no está."
            e = ents[lid]
            dest = os.path.join(BASE, "logs", "ulog")
            os.makedirs(dest, exist_ok=True)
            nombre = time.strftime("%Y%m%d-%H%M%S", time.localtime(e.time_utc)) if e.time_utc else f"log{lid}"
            path = os.path.join(dest, f"{nombre}-id{lid}.ulg")
            if not (os.path.exists(path) and os.path.getsize(path) == e.size):
                px.log_download(e, path)
            sys.path.insert(0, BASE)
            import analizar_vuelo
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                analizar_vuelo.resumen(path)
            lines = [l.strip() for l in buf.getvalue().splitlines() if l.strip() and not l.startswith("===")]
            return 0, f"Guardado en la laptop: logs/ulog/{os.path.basename(path)}\n" + "\n".join(lines)
        return 1, f"Petición desconocida {op}"

    def view(self):
        st = self.px.st
        c = self.tr.ctrl or {}
        fresh = c and time.time() - self.tr.ctrl_t < LINK_TIMEOUT
        t = Table(show_header=False, box=None, padding=(0, 2))
        t.add_column(style="bold")
        t.add_column()
        sw = Text("● conectado por " + self.tr.src, style="green") if fresh else Text("● sin órdenes del Switch", style="yellow")
        t.add_row("Switch", sw)
        t.add_row("  USB", self.tr.usb_state)
        pxs = Text("● conectada", style="green") if st["connected"] else Text("● buscando la Pixhawk", style="yellow")
        t.add_row("Pixhawk", pxs)
        t.add_row("Estado", Text("ARMADO", style="bold white on red") if st["armed"] else Text("desarmado"))
        t.add_row("Batería", f"{st['batt_mv'] / 1000:.2f} V" if st["batt_mv"] else "—")
        if fresh:
            t.add_row("Acelerador", f"pide {c['throttle'] / 10:.0f} %   aplica {self.applied * 100:.0f} %   tope {self.max_thr * 100:.0f} %")
            t.add_row("Sticks", f"alabeo {c['roll'] / 10:+.0f}  cabeceo {c['pitch'] / 10:+.0f}  giro {c['yaw'] / 10:+.0f}")
            t.add_row("Pide", ("ARMAR " if c["want_armed"] else "") + ("KILL " if c["kill"] else "") +
                      (f"motor {c['motor_test']} " if c["motor_test"] else "") or "nada")
        t.add_row("Motores", "  ".join(f"{i + 1}:{v * 100:3.0f}%" for i, v in enumerate(st["motors"])))
        t.add_row("Actitud", f"alabeo {st['roll']:+.1f}°  cabeceo {st['pitch']:+.1f}°")
        if self.rpc_last_txt:
            t.add_row("Petición", Text(self.rpc_last_txt, style="dim"))
        for line in self.log.recent[-6:]:
            t.add_row("", Text(line, style="dim"))
        t.add_row("", Text(f"Bitácora: {self.log.path}   Ctrl+C para salir (desarma)", style="dim"))
        return t


def main():
    ap = argparse.ArgumentParser(description="Puente Switch ↔ Pixhawk para QAV250")
    ap.add_argument("--pixhawk", help="puerto serial (por defecto el USB de la Pixhawk)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--max-acelerador", type=float, default=45, help="tope duro en %% (por defecto 45)")
    ap.add_argument("--sin-usb", action="store_true")
    ap.add_argument("--sin-udp", action="store_true")
    ap.add_argument("--segundos", type=float, default=0, help="salir solo despues de N s (pruebas)")
    args = ap.parse_args()
    if args.pixhawk and "USB" in args.pixhawk and args.baud == 115200:
        args.baud = 57600
    b = Bridge(args)
    b.log("Puente iniciado; tope duro", args.max_acelerador, "%")
    con = Console()
    def loop(live=None):
        nxt, n = time.time(), 0
        end = time.time() + args.segundos if args.segundos else None
        while end is None or time.time() < end:
            b.step()
            n += 1
            if live and n % 6 == 0:
                live.update(b.view())
            nxt += 0.02
            time.sleep(max(0, nxt - time.time()))

    try:
        if sys.stdout.isatty():
            with Live(b.view(), console=con, refresh_per_second=8) as live:
                loop(live)
        else:
            loop()
    except KeyboardInterrupt:
        pass
    finally:
        b.log("Saliendo: desarmo")
        for _ in range(5):
            b.px.send("manual_control_send", 1, 0, 0, 0, 0, 0)
            b.disarm(force=True)
            time.sleep(0.05)
        con.print(f"Puente cerrado. Bitácora: {b.log.path}")


if __name__ == "__main__":
    main()
