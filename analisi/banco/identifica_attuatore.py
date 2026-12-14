"""Identificazione del modello d'attuatore dalle bag: resa in rotazione, ritardo e
posizione del centro di istantanea rotazione (ICR) sull'asse x.

    omega_vera(t) = k * F(omega_cmd)(t) + b      F = ritardo puro tau + primo ordine T1
    v_laterale    = -x_icr * omega_vera

Gazebo (ground truth in /odom: la twist del plugin e' quella vera del modello):
    env -u PYTHONPATH uv run banco/identifica_attuatore.py --gazebo dati/fase3_slam/dataset/wf_v040_01
Robot reale (niente ground truth: omega dal giroscopio, velocita' laterale da un ICP fra
scansioni a 0.2 s di distanza; lento, qualche minuto per bag):
    env -u PYTHONPATH uv run banco/identifica_attuatore.py --reale dati/fase6_laboratorio/2026-12-03/giro_slam_01

Risultati del 9/12/2026 in README.md, sezione 3.
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

QUI = Path(__file__).resolve().parent


def zoh(tq, tc, yc):
    i = np.searchsorted(tc, tq, side='right') - 1
    return yc[np.clip(i, 0, len(yc) - 1)]


def primo_ordine(t, u, T1):
    if T1 <= 0:
        return u
    y = np.zeros_like(u)
    for i in range(1, len(u)):
        al = (t[i] - t[i - 1]) / (T1 + t[i] - t[i - 1])
        y[i] = y[i - 1] + al * (u[i] - y[i - 1])
    return y


def fit_dinamica(t, w_vero, tc, w_cmd, soglia=0.2):
    """Griglia su (tau, T1); per ciascuno minimi quadrati di w_vero = k*F(w_cmd) + b
    sui campioni con |F(w_cmd)| > soglia (le curve)."""
    best = None
    for tau in np.arange(0.0, 0.42, 0.02):
        u = zoh(t - tau, tc, w_cmd)
        for T1 in np.arange(0.0, 0.42, 0.02):
            y = primo_ordine(t, u, T1)
            m = np.abs(y) > soglia
            if m.sum() < 50:
                continue
            X = np.c_[y[m], np.ones(m.sum())]
            (k, b), *_ = np.linalg.lstsq(X, w_vero[m], rcond=None)
            res = float(np.std(w_vero[m] - X @ [k, b]))
            if best is None or res < best['rms']:
                best = dict(tau=tau, T1=T1, k=k, b=b, rms=res, n=int(m.sum()))
    return best


def gazebo(cartella):
    ts = get_typestore(Stores.ROS2_HUMBLE)
    od, cm = [], []
    with AnyReader([Path(cartella)], default_typestore=ts) as r:
        cons = [c for c in r.connections if c.topic in ('/odom', '/cmd_vel')]
        for c, t, raw in r.messages(connections=cons):
            m = r.deserialize(raw, c.msgtype)
            if c.topic == '/odom':
                tw = m.twist.twist
                od.append((t * 1e-9, tw.linear.x, tw.linear.y, tw.angular.z))
            else:
                cm.append((t * 1e-9, m.linear.x, m.angular.z))
    od, cm = np.array(od), np.array(cm)
    t, vy, wz = od[:, 0], od[:, 2], od[:, 3]
    m = np.abs(wz) > 0.3
    x_icr = float(-np.sum(vy[m] * wz[m]) / np.sum(wz[m] ** 2))
    print(f'x_icr = {x_icr:.3f} m  (vy = -x_icr*omega su {m.sum()} campioni, '
          f'residuo {1000 * np.std(vy[m] + x_icr * wz[m]):.1f} mm/s)')
    d = fit_dinamica(t, wz, cm[:, 0], cm[:, 2])
    print(f"resa k = {d['k']:.3f}, ritardo {d['tau']:.2f} s, costante di tempo {d['T1']:.2f} s, "
          f"offset {d['b']:+.4f} rad/s, residuo {d['rms']:.3f} rad/s")


def reale(cartella):
    sys.path.insert(0, str(QUI.parent))
    import analisi_lab_reale as L
    D = L.leggi(cartella)
    imu, cmd, od = D['imu'], D['cmd'], D['odom']
    t = imu[:, 0]
    m0 = (t > cmd[0, 0]) & (t < cmd[-1, 0])
    t = t[m0]
    wz = np.convolve(imu[m0, 2], np.ones(5) / 5, mode='same')     # 100 Hz -> media su 50 ms
    d = fit_dinamica(t, wz, cmd[:, 0], cmd[:, 2])
    print(f"resa k = {d['k']:.3f}, ritardo {d['tau']:.2f} s, costante di tempo {d['T1']:.2f} s, "
          f"offset {d['b']:+.4f} rad/s, residuo {d['rms']:.3f} rad/s")
    righe = []
    sc = D['scan']
    for i in range(len(sc) - 2):
        ta, tb = sc[i][0], sc[i + 2][0]
        if ta < cmd[0, 0] or tb > cmd[-1, 0]:
            continue
        PA = L.nuvola(D, ta - 1e-3, ta + 1e-3, passo=1)
        PB = L.nuvola(D, tb - 1e-3, tb + 1e-3, passo=1)
        if PA is None or PB is None or len(PA) < 100:
            continue
        dt = tb - ta
        g = (np.interp(ta, od[:, 0], od[:, 5]) * dt, 0.0, np.interp(ta, imu[:, 0], imu[:, 2]) * dt)
        (dx, dy, dth), inl = L.icp(PA, PB, g, iters=25)
        if inl < 0.9:
            continue
        c, s = math.cos(-dth / 2), math.sin(-dth / 2)        # spostamento nel frame di meta' passo
        righe.append(((c * dx - s * dy) / dt, (s * dx + c * dy) / dt, dth / dt))
    R = np.array(righe)
    m = R[:, 0] > 0.05
    X = np.c_[R[m, 0], R[m, 2]]
    (a, bb), *_ = np.linalg.lstsq(X, R[m, 1], rcond=None)
    print(f'x_icr = {-bb:.3f} m  (vy = {a:+.3f}*vx - x_icr*omega su {m.sum()} coppie ICP; '
          f'il termine in vx e\' un residuo dello yaw del LiDAR: {math.degrees(math.atan(a)):.1f} gradi)')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--gazebo', nargs='*', default=[])
    ap.add_argument('--reale', nargs='*', default=[])
    a = ap.parse_args()
    for c in a.gazebo:
        print(f'== {c} (Gazebo)')
        gazebo(c)
    for c in a.reale:
        print(f'== {c} (reale)')
        reale(c)
