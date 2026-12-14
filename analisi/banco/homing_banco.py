"""Banco dell'homing (fase 5): la logica VERA del nodo (src/limo_wf/limo_wf/homing_logic.py)
su un modello cinematico del robot con resa in rotazione, ritardo e centro di rotazione
spostato (PIANTE di banco_cinematico.py, identificate dalle bag).

Due prove:
  1. manovra di Aicardi da quattro pose di partenza tipiche, sui due modelli, con rumore
     sulla posa, senza compensare la resa, e guidando base_link invece del punto P
     (il confronto che mostra perché serve il punto di controllo sul centro di rotazione);
  2. avvicinamento lungo la parete x = 0 verso la partenza di Gazebo (0.30, -0.45, 0°):
     percorso ideale del wall following, a 4 Hz si prova la manovra nei due versi sulla
     mappa della stanza, e si controlla la distanza vera del corpo dalle pareti.

    cd analisi
    env -u PYTHONPATH uv run banco/homing_banco.py

Scrive banco/homing_banco.csv e banco/homing_banco.png.
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

QUI = Path(__file__).resolve().parent
sys.path.insert(0, str(QUI.parents[1] / 'src' / 'limo_wf'))
from limo_wf.homing_logic import Homing, HomingParams, percorso_libero  # noqa: E402
from limo_wf.pianificatore import Mappa, lunghezza  # noqa: E402
from banco_cinematico import PIANTE  # noqa: E402

GOAL = (0.30, -0.45, 0.0)                    # spawn di gazebo.launch.py
STANZA = [(0, 0), (5, 0), (5, 3), (9, 3), (12, 0), (12, -5), (7, -5), (7, -8), (0, -8), (0, 0)]
LUNG, LARG = 0.32, 0.22                      # ingombro vero del LIMO


def griglia(res=0.05, x0=-1.0, y0=-9.0):
    """Mappa d'occupazione della stanza di Gazebo (pareti spesse 0.15 m)."""
    G = np.zeros((int(13 / res), int(15 / res)), np.int8)
    for (ax, ay), (bx, by) in zip(STANZA, STANZA[1:]):
        L = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / L, (by - ay) / L
        for s in np.arange(0, L, res / 3):
            for t in np.arange(-0.075, 0.076, res / 3):
                X, Y = ax + s * ux - t * uy, ay + s * uy + t * ux
                G[int((Y - y0) / res), int((X - x0) / res)] = 100
    return G, (res, x0, y0)


def angoli_corpo(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return [(x + cx * c - cy * s, y + cx * s + cy * c)
            for cx in (LUNG / 2, -LUNG / 2) for cy in (LARG / 2, -LARG / 2)]


def gioco(traccia):
    """Distanza minima [m] fra il bordo dell'ingombro vero e le facce delle pareti
    (negativa = urto), sulle pose (n, 3) di base_link."""
    tr = np.asarray(traccia)[::10]
    bx = np.linspace(-LUNG / 2, LUNG / 2, 9)
    by = np.linspace(-LARG / 2, LARG / 2, 7)
    bordo = np.vstack([np.c_[bx, np.full_like(bx, -LARG / 2)], np.c_[bx, np.full_like(bx, LARG / 2)],
                       np.c_[np.full_like(by, -LUNG / 2), by], np.c_[np.full_like(by, LUNG / 2), by]])
    c, s = np.cos(tr[:, 2])[:, None], np.sin(tr[:, 2])[:, None]
    X = (tr[:, 0][:, None] + c * bordo[:, 0] - s * bordo[:, 1]).ravel()
    Y = (tr[:, 1][:, None] + s * bordo[:, 0] + c * bordo[:, 1]).ravel()
    dmin = np.inf
    for (ax, ay), (bx_, by_) in zip(STANZA, STANZA[1:]):
        vx, vy = bx_ - ax, by_ - ay
        t = np.clip(((X - ax) * vx + (Y - ay) * vy) / (vx * vx + vy * vy), 0, 1)
        dmin = min(dmin, float(np.min(np.hypot(ax + t * vx - X, ay + t * vy - Y))))
    return dmin - 0.075


def simula(start, pianta, hp, mappa, verifica, v0=0.0, rumore=0.0, resa_ctrl=None, seed=0,
           T=300.0):
    """Homing completo in anello chiuso: logica a 20 Hz, pianta integrata a 200 Hz con
    ritardo puro tau, primo ordine T1, resa k_yaw e centro di rotazione x_icr. v0: velocità
    del robot quando si preme H (sta facendo wall following)."""
    rng = np.random.default_rng(seed)
    k, xi, tau, T1 = pianta['k_yaw'], pianta['x_icr'], pianta['tau'], pianta['T1']
    resa = k if resa_ctrl is None else resa_ctrl
    hm = Homing(hp)
    hm.start(GOAL)
    x, y, th = start
    dt, t, nxt = 0.005, 0.0, 0.0
    coda, vf, wf, vc, wc, retro, traccia = [], v0, 0.0, v0, 0.0, 0.0, []
    while t < T and hm.active:
        if t >= nxt - 1e-9:
            nxt += 0.05
            misura = (x + rng.normal(0, rumore), y + rng.normal(0, rumore),
                      th + rng.normal(0, rumore / 3))
            v, w = hm.update(misura, 0.05, math.inf, lambda: mappa, verifica)
            coda.append((t + tau, v, w / resa))
            retro += max(0.0, -v) * 0.05
        while coda and coda[0][0] <= t:
            _, vc, wc = coda.pop(0)
        a = dt / (T1 + dt)
        vf += a * (vc - vf)
        wf += a * (wc - wf)
        wt = k * wf
        vy = -xi * wt
        x += (vf * math.cos(th) - vy * math.sin(th)) * dt
        y += (vf * math.sin(th) + vy * math.cos(th)) * dt
        th += wt * dt
        t += dt
        traccia.append((x, y, th))
    e = math.hypot(x - GOAL[0], y - GOAL[1])
    e_yaw = math.degrees(math.atan2(math.sin(th - GOAL[2]), math.cos(th - GOAL[2])))
    return hm, t, e, e_yaw, retro, np.array(traccia)


def main():
    G, info = griglia()
    mappa = Mappa(G, info)
    righe, tracce = [], []
    casi = [('fine giro: 12 cm prima, 20°', (0.28, -0.56, math.radians(20)), 0.0),
            ('12 cm oltre, -10°', (0.42, -0.45, math.radians(-10)), 0.0),
            ('1.5 m, 90°', (1.70, -1.00, math.pi / 2), 0.0),
            ('0.3 m, alle spalle', (0.60, -0.45, math.pi), 0.0),
            ('H lungo la parete x = 0, a 0.4 m/s', (0.30, -3.0, math.pi / 2), 0.4),
            ('H a metà stanza', (6.0, -2.5, 0.0), 0.4),
            ('H lungo la parete x = 12', (11.62, -3.5, -math.pi / 2), 0.4),
            ('H in fondo alla rientranza', (3.5, -7.6, math.pi), 0.4),
            ('H vicino al vertice (9, 3)', (8.6, 2.6, 0.0), 0.4)]
    varianti = [('gazebo', {}, {}), ('reale', {}, {}),
                ('gazebo, rumore 1 cm', {'rumore': 0.01}, {}),
                ('gazebo, resa non compensata', {'resa_ctrl': 1.0}, {}),
                ('gazebo, guida base_link', {}, {'icr_x': 0.0})]
    for nome, start, v0 in casi:
        for var, kw, par in varianti:
            pianta = PIANTE['reale' if var == 'reale' else 'gazebo']
            hp = HomingParams(icr_x=pianta['x_icr'], lag=pianta['tau'] + pianta['T1'])
            for n, v in par.items():
                setattr(hp, n, v)
            verifica = (lambda man, margine=None, so=False, hp=hp: percorso_libero(G, info, man, hp, margine=margine))
            hm, t, e, ey, retro, tr = simula(start, pianta, hp, mappa, verifica, v0=v0, **kw)
            gm = gioco(tr)
            L = 0.0 if hm.piano is None else lunghezza(hm.piano.percorso)
            righe.append(dict(caso=nome, variante=var, esito=hm.state, tempo_s=round(t, 1),
                              errore_cm=round(100 * e, 1), errore_deg=round(ey, 1),
                              retro_cm=round(100 * retro, 1), percorso_m=round(L, 2),
                              gioco_min_cm=round(100 * gm, 1)))
            print(f'  {nome:36s} {var:28s} {hm.state:8s} {t:5.1f} s  {100 * e:5.1f} cm '
                  f'{ey:+6.1f}°  retro {100 * retro:5.1f} cm  percorso {L:5.2f} m  '
                  f'gioco min {100 * gm:5.1f} cm' + ('  ' + '; '.join(hm.eventi[-1:]) if hm.state != 'fatto' else ''))
            if var == 'gazebo':
                tracce.append((nome, start, tr, hm.piano))

    with open(QUI / 'homing_banco.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(righe[0]))
        w.writeheader()
        w.writerows(righe)

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(15, 7), gridspec_kw={'width_ratios': [1.6, 1]})
    res, x0, y0 = info
    for a in (a1, a2):
        a.imshow(G > 0, origin='lower', cmap='Greys',
                 extent=(x0, x0 + G.shape[1] * res, y0, y0 + G.shape[0] * res))
        a.add_patch(plt.Rectangle((GOAL[0] - 0.25, GOAL[1] - 0.20), 0.5, 0.4, fill=False,
                                  ec='#d4a000', lw=2))
        a.set_aspect('equal')
        a.grid(alpha=0.3)
    for nome, start, tr, piano in tracce:
        for a in (a1, a2):
            a.plot(tr[:, 0], tr[:, 1], lw=1.3, label=nome if a is a1 else None)
            a.plot(start[0], start[1], 'o', ms=4, color=a.lines[-1].get_color())
            if piano is not None:
                ax_, ay_, _ = piano.aggancio
                a.plot(ax_, ay_, 'x', ms=6, color=a.lines[-2].get_color())
    a1.set_xlim(-0.5, 12.5)
    a1.set_ylim(-8.5, 3.5)
    a1.set_title('Homing (modello Gazebo): traccia di base_link; cerchio = H, croce = aggancio')
    a1.legend(fontsize=7, loc='upper right')
    a2.set_xlim(-0.2, 1.6)
    a2.set_ylim(-1.6, 0.2)
    a2.set_title('Aggancio nell\'angolo della partenza')
    fig.tight_layout()
    fig.savefig(QUI / 'homing_banco.png', dpi=120)


if __name__ == '__main__':
    main()
