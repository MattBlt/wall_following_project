"""Confronto fra due campagne di wall following in Gazebo, dalla posa vera.

Per ogni prova: RMS sui dritti (oltre 1 m dai vertici), minimi e massimi per tipo di spigolo,
distanza dal vertice a fine orbita sui convessi. Usa le funzioni del banco
(banco/banco_cinematico.py) e la pianta stanza_gazebo.json. Legge il CSV della posa vera
(<prova>_odom.csv, colonne t,x,y,...) o distanza_vera.csv.

    cd analisi
    env -u PYTHONPATH uv run confronto_campagne.py \
        dati/fase1_wall_following/campagna_2026-11-12 dati/fase1_wall_following/campagna_2026-12-09
"""
import argparse
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parent / 'banco'))
import banco_cinematico as b  # noqa: E402


def carica(f):
    d = np.genfromtxt(f, delimiter=',', names=True)
    t, x, y = d['t'], d['x'], d['y']
    v = np.hypot(np.gradient(x), np.gradient(y)) / np.maximum(np.gradient(t), 1e-6)
    mov = np.where(v > 0.03)[0]
    i0, i1 = mov[0], mov[-1]
    t, x, y = t[i0:i1], x[i0:i1], y[i0:i1]
    step = max(1, int(round(0.05 / np.median(np.diff(t)))))
    return [(tt - t[0], xx, yy) for tt, xx, yy in zip(t[::step], x[::step], y[::step])]


def prove(cartella):
    out = []
    for p in sorted(Path(cartella).glob('wf_v0*')):
        if not p.is_dir():
            continue
        f = next(iter(p.glob('*_odom.csv')), None) or (p / 'distanza_vera.csv')
        if f.exists():
            out.append((p.name, f))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('campagne', nargs=2, help='prima la campagna di riferimento, poi la nuova')
    a = ap.parse_args()
    nomi = [Path(c).name for c in a.campagne]
    R = {}
    for c in a.campagne:
        for nome, f in prove(c):
            if nome.startswith('wf_v050'):
                continue
            log = carica(f)
            m = b.metriche(log, t_min=5.0)
            orb = b.profilo_orbite(log)
            R[(Path(c).name, nome)] = m
            print(f"{Path(c).name} {nome}: RMS dritti {m['rms_dritti_mm']:.1f} mm, concavo min "
                  f"{m['concavo'][0]:.3f}, smusso {m['smusso'][0]:.3f}/{m['smusso'][1]:.3f}, convesso "
                  f"{m['convesso'][0]:.3f}/{m['convesso'][1]:.3f}, fine orbita "
                  f"{np.round([o[0][90] for o in orb], 3)}")
    fig, ax = plt.subplots(1, 3, figsize=(13, 4.2))
    spec = [('convesso', 1, 'spigoli convessi: distanza massima [m]', 0.30),
            ('concavo', 0, 'spigoli concavi: distanza minima [m]', 0.30),
            ('rms_dritti_mm', None, "tratti dritti: RMS dell'errore [mm]", None)]
    colori = ['#d62728', '#1f77b4']
    for asse, (key, idx, tit, ref) in zip(ax, spec):
        for c, col, off in zip(nomi, colori, (-0.012, 0.012)):
            pts = [(int(n[4:7]) / 100 + off, m[key] if idx is None else m[key][idx])
                   for (cc, n), m in R.items() if cc == c]
            asse.plot(*zip(*pts), 'o', color=col, label=c, ms=6, alpha=0.85)
        if ref:
            asse.axhline(ref, color='grey', ls='--', lw=1)
        asse.set_xticks([0.2, 0.4, 0.6])
        asse.set_xlabel('v_nominal [m/s]')
        asse.set_title(tit, fontsize=10)
        asse.grid(alpha=0.3)
    ax[0].legend(fontsize=8, loc='upper left')
    fig.tight_layout()
    fig.savefig(Path(a.campagne[1]) / 'confronto_campagne.png', dpi=140)


if __name__ == '__main__':
    main()
