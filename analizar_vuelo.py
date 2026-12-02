#!/usr/bin/env python3
"""Resumen de un .ulg: bateria bajo carga, acelerador, motores, actitud, modo y despegue.

  python3 analizar_vuelo.py logs/ulog/*.ulg
"""
import math, sys
import numpy as np
from pyulog import ULog

NAV = {0: "MANUAL", 1: "ALTCTL", 2: "POSCTL", 3: "MISSION", 4: "LOITER", 5: "RTL", 14: "OFFBOARD",
       15: "STAB", 17: "TAKEOFF", 18: "LAND", 20: "PRECLAND", 10: "ACRO", 12: "DESCEND", 13: "TERMINATION"}
WARN = {0: "ok", 1: "baja", 2: "critica", 3: "emergencia", 4: "fallo"}


def get(u, name, multi=0):
    for d in u.data_list:
        if d.name == name and d.multi_id == multi:
            return d.data
    return None


def at(t_ref, t, v):
    """valor de v en los instantes t_ref (retencion de orden cero)"""
    i = np.searchsorted(t, t_ref, side="right") - 1
    return v[np.clip(i, 0, len(v) - 1)]


def resumen(path):
    u = ULog(path)
    t0 = u.start_timestamp
    s = lambda t: (t - t0) / 1e6
    print(f"\n=== {path.split('/')[-1]}  ({(u.last_timestamp - t0)/1e6:.1f} s)")

    bat = get(u, "battery_status")
    mot = get(u, "actuator_motors")
    man = get(u, "manual_control_setpoint")
    att = get(u, "vehicle_attitude")
    land = get(u, "vehicle_land_detected")
    st = get(u, "vehicle_status")

    if st is not None:
        prev = None
        for t, a, n in zip(st["timestamp"], st["arming_state"], st["nav_state"]):
            k = (a, n)
            if k != prev:
                print(f"  {s(t):6.2f} s  {'ARMADO' if a == 2 else 'desarm'}  modo {NAV.get(int(n), n)}")
                prev = k
    if land is not None:
        prev = None
        for t, l in zip(land["timestamp"], land["landed"]):
            if l != prev:
                print(f"  {s(t):6.2f} s  {'en el suelo' if l else 'EN EL AIRE'}")
                prev = l
    if bat is not None:
        v, i, r, w = bat["voltage_v"], bat["current_a"], bat["remaining"], bat["warning"]
        cells = bat["cell_count"][0]
        print(f"  bateria: {cells}S  reposo {v.max():.2f} V ({v.max()/cells:.2f}/celda)  "
              f"minimo {v.min():.2f} V ({v.min()/cells:.2f}/celda)  corriente max {i.max():.1f} A  "
              f"restante {r.max()*100:.0f}%..{r.min()*100:.0f}%")
        prev = None
        for t, ww, vv, rr in zip(bat["timestamp"], w, v, r):
            if ww != prev:
                print(f"  {s(t):6.2f} s  aviso bateria: {WARN.get(int(ww), ww)}  ({vv:.2f} V, {rr*100:.0f}%)")
                prev = ww
    if mot is not None:
        c = np.stack([mot[f"control[{k}]"] for k in range(4)], 1)
        c = np.nan_to_num(c, nan=0)
        mx = c.max(0)
        print("  motores max: " + "  ".join(f"M{k+1} {mx[k]*100:4.0f}%" for k in range(4)))
        if land is not None:
            air = at(mot["timestamp"], land["timestamp"], land["landed"]) == 0
            if air.any():
                m = c[air].mean(0)
                print("  motores promedio en el aire: " + "  ".join(f"M{k+1} {m[k]*100:4.0f}%" for k in range(4)) +
                      f"   (media {m.mean()*100:.0f}%)")
                if bat is not None:
                    va = at(mot["timestamp"][air], bat["timestamp"], bat["voltage_v"])
                    print(f"  voltaje en el aire: {va.mean():.2f} V promedio, {va.min():.2f} V minimo "
                          f"({va.min()/bat['cell_count'][0]:.2f}/celda)")
    if man is not None:
        th = man["throttle"]  # -1..1
        print(f"  acelerador pedido max: {(th.max()+1)/2*100:.0f}%")
    if att is not None:
        q = np.stack([att[f"q[{k}]"] for k in range(4)], 1)
        w, x, y, z = q.T
        roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
        pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
        print(f"  roll {roll.min():.0f}..{roll.max():.0f} deg   pitch {pitch.min():.0f}..{pitch.max():.0f} deg")
    for m in u.logged_messages:
        txt = m.message.strip()
        if any(k in txt.lower() for k in ("fail", "batt", "takeoff", "land", "arm", "attitude")):
            print(f"  {s(m.timestamp):6.2f} s  PX4: {txt}")


if __name__ == "__main__":
    for p in sys.argv[1:]:
        try:
            resumen(p)
        except Exception as e:
            print(f"\n=== {p}: error {e}")
