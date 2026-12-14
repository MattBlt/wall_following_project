"""Errore vero dell'homing (fase 5, legge di Aicardi et al. 1994), dalle bag di run_homing.sh.

In Gazebo /odom è la posa vera del robot. Per ogni prova:
  - posa vera alla partenza: quando lap_counter pubblica /start_pose;
  - posa vera all'inizio dell'homing: primo /homing_status attivo (fine giri o tasto H);
  - posa vera finale: quando /homing_status diventa fatto / fallito.
L'errore di riposizionamento è la differenza fra posa finale e posa di partenza, entrambe
vere: comprende l'errore dello SLAM (la manovra si chiude sulla posa stimata) e quello
della manovra. Si confronta con l'errore secondo lo SLAM, letto dal log della prova.

    cd analisi
    env -u PYTHONPATH uv run homing.py dati/fase5_homing/<data>/homing_*/

Scrive riepilogo_homing.csv e homing.png nella cartella madre delle prove.
"""
import argparse
import csv
import math
import re
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore


ATTIVI = ('frenata', 'percorso', 'orienta', 'aicardi', 'allinea', 'trasla', 'rotazione_finale',
          'assesta')


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def leggi(cartella):
    ts = get_typestore(Stores.ROS2_HUMBLE)
    od, ev = [], []
    with AnyReader([Path(cartella)], default_typestore=ts) as r:
        cons = [c for c in r.connections
                if c.topic in ('/odom', '/start_pose', '/homing_status')]
        for c, t, raw in r.messages(connections=cons):
            m = r.deserialize(raw, c.msgtype)
            tt = t * 1e-9
            if c.topic == '/odom':
                p = m.pose.pose.position
                od.append((tt, p.x, p.y, yaw_q(m.pose.pose.orientation)))
            elif c.topic == '/start_pose':
                ev.append((tt, 'start', None))
            else:
                ev.append((tt, 'status', m.data))
    return np.array(od), ev


def posa(od, t):
    i = min(np.searchsorted(od[:, 0], t), len(od) - 1)
    return od[i, 1:4]


def errore_slam(log):
    if not log.exists():
        return None
    m = None
    for riga in log.read_text(errors='ignore').splitlines():
        r = re.search(r'homing completato in ([\d.]+) s: errore ([\d.]+) cm e ([+-]?[\d.]+)', riga)
        if r:
            m = (float(r.group(1)), float(r.group(2)) / 100, float(r.group(3)))
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('prove', nargs='+')
    a = ap.parse_args()
    righe, tracce = [], []
    for c in sorted(a.prove):
        c = Path(c.rstrip('/'))
        od, ev = leggi(c)
        t_start = next((t for t, k, _ in ev if k == 'start'), None)
        t_done = next((t for t, k, s in ev if k == 'status' and s in ATTIVI), None)
        fin = [(t, s) for t, k, s in ev if k == 'status' and s in ('fatto', 'fallito')]
        if t_start is None or t_done is None or not fin:
            print(f'{c.name}: prova incompleta (start {t_start is not None}, homing partito '
                  f'{t_done is not None}, esito {bool(fin)})')
            continue
        t_fin, esito = fin[-1]
        s, d, f = posa(od, t_start), posa(od, t_done), posa(od, t_fin + 1.0)
        e_giri = (math.hypot(*(d[:2] - s[:2])), math.degrees(wrap(d[2] - s[2])))
        e_fin = (math.hypot(*(f[:2] - s[:2])), math.degrees(wrap(f[2] - s[2])))
        sl = errore_slam(c.parent / f'{c.name}.log')
        righe.append(dict(prova=c.name, esito=esito,
                          inizio_cm=round(100 * e_giri[0], 1), inizio_deg=round(e_giri[1], 1),
                          finale_cm=round(100 * e_fin[0], 1), finale_deg=round(e_fin[1], 2),
                          slam_cm=round(100 * sl[1], 1) if sl else '', slam_deg=sl[2] if sl else '',
                          durata_homing_s=round(t_fin - t_done, 1)))
        print(righe[-1])
        m = (od[:, 0] >= t_done) & (od[:, 0] <= t_fin + 1.0)
        tracce.append((c.name, od[m, 1:4] - np.r_[s[:2], 0.0], s[2], esito))
    if not righe:
        return
    out = Path(a.prove[0].rstrip('/')).parent
    with open(out / 'riepilogo_homing.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(righe[0]))
        w.writeheader()
        w.writerows(righe)

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 5))
    for nome, tr, th0, esito in tracce:
        # nel frame della posa di partenza: x avanti, y a sinistra
        c, s_ = math.cos(-th0), math.sin(-th0)
        x = c * tr[:, 0] - s_ * tr[:, 1]
        y = s_ * tr[:, 0] + c * tr[:, 1]
        a1.plot(100 * x, 100 * y, lw=1.5, label=f'{nome} ({esito})')
        a1.plot(100 * x[0], 100 * y[0], 'o', ms=5, color=a1.lines[-1].get_color())
        a1.plot(100 * x[-1], 100 * y[-1], 's', ms=5, color=a1.lines[-1].get_color())
    a1.plot(0, 0, 'k+', ms=16, mew=2)
    a1.annotate('', xy=(8, 0), xytext=(0, 0), arrowprops=dict(arrowstyle='->', lw=1.5))
    a1.set_aspect('equal')
    a1.set_xlabel('avanti rispetto alla partenza [cm]')
    a1.set_ylabel('a sinistra [cm]')
    a1.set_title('Homing: dall\'inizio (cerchio) alla fine (quadrato), posa vera')
    a1.grid(alpha=0.3)
    a1.legend(fontsize=7)
    n = np.arange(len(righe))
    a2.bar(n - 0.2, [r['inizio_cm'] for r in righe], 0.4, color='#bbbbbb', label='all\'inizio dell\'homing')
    a2.bar(n + 0.2, [r['finale_cm'] for r in righe], 0.4, color='#1f77b4', label='dopo l\'homing')
    a2.set_xticks(n)
    a2.set_xticklabels([r['prova'] for r in righe], rotation=30, fontsize=8)
    a2.set_ylabel('distanza vera dalla posa di partenza [cm]')
    a2.set_yscale('log')
    a2.set_title('Errore di posizione, scala logaritmica')
    a2.grid(alpha=0.3, which='both')
    a2.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out / 'homing.png', dpi=140)


if __name__ == '__main__':
    main()
