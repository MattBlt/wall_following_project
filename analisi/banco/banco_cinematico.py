"""Banco di prova cinematico del wall following, senza ROS e senza Gazebo.

Stanza (poligono di stanza_gazebo.json), LiDAR simulato con le caratteristiche di quello
di Gazebo (360 raggi su +-2 rad, 8 Hz, rumore 1 cm, montato a x = 0.103 m), e il codice
VERO dei nodi: wall_geometry_detection e wall_follow_controller_logic da src/limo_wf.

Il robot e' un modello d'attuatore a quattro parametri, identificati dalle bag con
identifica_attuatore.py (spiegazione in README.md):

    omega_vera = k_yaw * omega_comandata, dopo un ritardo puro tau e un primo ordine T1
    v_laterale = -x_icr * omega_vera          (il robot ruota attorno a un punto davanti)

Con k_yaw = 1, x_icr = tau = T1 = 0 e' l'uniciclo ideale.

Uso come libreria (vedi orbita_convessa.py):
    from banco_cinematico import corre, metriche, profilo_orbite, PIANTE
    log = corre(T=200, v_nom=0.4, **PIANTE['gazebo'])
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

QUI = Path(__file__).resolve().parent
sys.path.insert(0, str(QUI.parents[1] / 'src' / 'limo_wf'))
from limo_wf.wall_geometry_detection import (DetectionParams, WallTracker, detect_wall,  # noqa: E402
                                             scan_to_points, follow_reference, SIDE_LEFT,
                                             shift_segment, wall_end_ahead)
from limo_wf.wall_follow_controller_logic import ControlParams, WallFollowController  # noqa: E402

STANZA = json.loads((QUI.parent / 'stanza_gazebo.json').read_text())
V = np.array(STANZA['vertici'], float)
A, B = V, np.roll(V, -1, axis=0)

N_RAYS, AMIN, AMAX = 360, -2.0, 2.0
INC = (AMAX - AMIN) / (N_RAYS - 1)
LASER = (0.103, 0.0, 0.0)
REL = AMIN + INC * np.arange(N_RAYS)

# Modelli d'attuatore identificati il 9/12/2026 (README.md, sezione 3)
PIANTE = {
    'ideale': dict(k_yaw=1.0, x_icr=0.0, tau=0.0, T1=0.0),
    'gazebo': dict(k_yaw=0.77, x_icr=0.098, tau=0.06, T1=0.08),
    'reale':  dict(k_yaw=0.89, x_icr=0.085, tau=0.02, T1=0.10),
}

# Spigoli convessi della stanza di Gazebo (angolo interno 270 gradi)
CONVESSI = [np.array([6.925, -4.925]), np.array([5.075, -0.075])]


def raycast(x, y, yaw, rng):
    lx = x + LASER[0] * math.cos(yaw)
    ly = y + LASER[0] * math.sin(yaw)
    ang = yaw + REL
    dx, dy = np.cos(ang)[:, None], np.sin(ang)[:, None]
    ex, ey = (B - A)[:, 0][None], (B - A)[:, 1][None]
    ax, ay = A[:, 0][None] - lx, A[:, 1][None] - ly
    den = dx * ey - dy * ex
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (ax * ey - ay * ex) / den
        u = (ax * dy - ay * dx) / den
    ok = (t > 0) & (u >= 0) & (u <= 1) & (np.abs(den) > 1e-12)
    t = np.where(ok, t, np.inf).min(1)
    t = t + rng.normal(0, 0.01, t.size)
    t[(t < 0.12) | (t > 8.0)] = np.inf
    return t


def dist_poly(p):
    E = B - A
    u = np.clip(((p - A) * E).sum(1) / (E * E).sum(1), 0, 1)
    return float(np.linalg.norm(p - (A + u[:, None] * E), axis=1).min())


def corre(T=120.0, v_nom=0.40, k_yaw=1.0, x_icr=0.0, tau=0.0, T1=0.0, seed=1,
          start=(0.30, -3.0, math.pi / 2), ctrl=None, control_x=0.0, scan_hz=8.0,
          gyro_noise=0.005, k_yaw_fn=None):
    """Un giro di wall following. ctrl: parametri del controllore da cambiare
    (es. yaw_yield, actuator_lag); control_x: punto di controllo del rilevamento.
    Restituisce il log a ogni scansione:
    (t, x, y, yaw, v_cmd, w_cmd, corner, ref_distance, ref_angle, fase, k_hat).
    Il controllore riceve anche il giroscopio: media della rotazione vera sull'ultimo
    periodo, piu' rumore gyro_noise. k_yaw_fn(t), se data, sostituisce k_yaw (es. un
    cambio di pavimento a meta' prova)."""
    rng = np.random.default_rng(seed)
    dp = DetectionParams(side=SIDE_LEFT)
    tr = WallTracker(dp)
    cp = ControlParams(side=SIDE_LEFT, v_nominal=v_nom)
    for k, v in (ctrl or {}).items():
        setattr(cp, k, v)
    ctl = WallFollowController(cp)
    x, y, yaw = start
    dt_sim = 1 / 200.0
    t, next_scan = 0.0, 0.0
    last_corner = False
    v_cmd = w_cmd = 0.0
    pend = []                 # comandi in volo (ritardo puro)
    v_f = w_f = 0.0           # uscita del primo ordine
    log = []
    w_acc, n_acc = 0.0, 0
    while t < T:
        if t >= next_scan - 1e-9:
            next_scan += 1 / scan_hz
            pts = scan_to_points(raycast(x, y, yaw, rng), AMIN, INC, 0.12, 8.0, LASER)
            est = detect_wall(pts, dp, tr)
            ref = follow_reference(pts, est.wall, est.distance, est.angle, dp.side,
                                   dp.corner_max_distance, was_corner=last_corner,
                                   control_x=control_x)
            wend = wall_end_ahead(shift_segment(est.wall, control_x))
            last_corner = ref is not None and ref[2]
            gyro = (w_acc / n_acc + rng.normal(0, gyro_noise)) if n_acc else None
            w_acc, n_acc = 0.0, 0
            if ref is None:
                cmd = ctl.update(False, math.nan, math.nan, est.front_distance, 1 / scan_hz,
                                 omega_meas=gyro)
            else:
                cmd = ctl.update(True, ref[0], ref[1], est.front_distance, 1 / scan_hz,
                                 ref[2], wend, omega_meas=gyro)
            pend.append((t + tau, cmd.v, cmd.omega))
            log.append((t, x, y, yaw, cmd.v, cmd.omega, float(last_corner),
                        ref[0] if ref else math.nan, ref[1] if ref else math.nan, cmd.reason,
                        ctl.yaw_yield_estimate()))
        while pend and pend[0][0] <= t + 1e-9:
            _, v_cmd, w_cmd = pend.pop(0)
        al = 1.0 if T1 <= 0 else dt_sim / (T1 + dt_sim)
        v_f += al * (v_cmd - v_f)
        w_f += al * (w_cmd - w_f)
        kk = k_yaw_fn(t) if k_yaw_fn else k_yaw
        v, w = v_f, kk * w_f
        w_acc += w
        n_acc += 1
        vy = -x_icr * w
        x += (v * math.cos(yaw) - vy * math.sin(yaw)) * dt_sim
        y += (v * math.sin(yaw) + vy * math.cos(yaw)) * dt_sim
        yaw += w * dt_sim
        t += dt_sim
    return log


def tipi_spigoli():
    out, n = [], len(V)
    for i in range(n):
        a, b, c = V[i - 1], V[i], V[(i + 1) % n]
        e1, e2 = b - a, c - b
        sv = math.degrees(math.atan2(e1[0] * e2[1] - e1[1] * e2[0], e1 @ e2))
        inn = 180 - sv
        out.append('convesso' if inn > 180.5 else 'smusso' if inn > 112.5 else 'concavo')
    return out


def metriche(log, d_ref=0.30, zona=1.0, t_min=5.0):
    """Come criterio_uscita.py: RMS sui dritti (fuori da 'zona' m dai vertici) e
    min/max della distanza vera dalla parete per tipo di spigolo."""
    P = np.array([(l[1], l[2]) for l in log if l[0] > t_min])
    d = np.array([dist_poly(p) for p in P])
    dv = np.linalg.norm(P[:, None] - V[None], axis=2)
    iv, vic = dv.argmin(1), dv.min(1) < zona
    T = tipi_spigoli()
    r = {'rms_dritti_mm': 1000 * float(np.sqrt(np.mean((d[~vic] - d_ref) ** 2)))}
    for tp in ('concavo', 'smusso', 'convesso'):
        m = vic & np.array([T[i] == tp for i in iv])
        if m.any():
            r[tp] = (float(d[m].min()), float(d[m].max()))
    r['dmin'] = float(d.min())
    return r


def passaggi_convessi(P, raggio=0.9, min_sweep=150):
    """Indici dei campioni di ogni passaggio attorno a uno spigolo convesso, con
    l'angolo spazzato attorno al vertice (gradi, da quando si entra nel cerchio)."""
    out = []
    for C in CONVESSI:
        r = np.linalg.norm(P - C, axis=1)
        idx = np.where(r < raggio)[0]
        if len(idx) == 0:
            continue
        for g in np.split(idx, np.where(np.diff(idx) > 3)[0] + 1):
            th = np.degrees(np.unwrap(np.arctan2(P[g, 1] - C[1], P[g, 0] - C[0])))
            th = np.abs(th - th[0])
            if th[-1] >= min_sweep:
                out.append((C, g, th, r[g]))
    return out


def profilo_orbite(log, d_ref=0.30, raggio=0.9):
    """Per ogni passaggio: distanza di base_link dal vertice dopo 0/30/60/90 gradi di
    orbita (l'orbita inizia dove il robot e' al traverso del vertice) e massimo della
    distanza vera dalla parete nel cerchio."""
    P = np.array([(l[1], l[2]) for l in log])
    th0 = math.degrees(math.acos(d_ref / raggio))
    out = []
    for C, g, th, r in passaggi_convessi(P, raggio):
        prof = {a: float(np.interp(th0 + a, th, r)) for a in (0, 30, 60, 90)}
        out.append((prof, max(dist_poly(P[i]) for i in g)))
    return out
