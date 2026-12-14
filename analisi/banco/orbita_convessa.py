"""Perche' l'orbita attorno agli spigoli convessi si allarga, e cosa la corregge.

Produce, nella cartella d'uscita:
  decomposizione.png   distanza dal vertice durante l'orbita: uniciclo ideale e un effetto
                       dell'attuatore alla volta (codice senza correzioni), piu' Gazebo
  correzioni.png       le tre correzioni aggiunte una alla volta, sul modello di Gazebo:
                       distanza dal vertice e traiettoria vicino allo spigolo
  confronto_giro.csv   metriche di un giro completo (come criterio_uscita.py) a 0.2/0.4/0.6
                       m/s, senza e con correzioni, sui modelli di Gazebo e del LIMO reale

Uso (dalla cartella analisi/):
    env -u PYTHONPATH uv run banco/orbita_convessa.py
    env -u PYTHONPATH uv run banco/orbita_convessa.py --gazebo dati/fase3_slam/dataset/wf_v040_01/distanza_vera.csv
"""
import argparse
import csv
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from banco_cinematico import (corre, metriche, profilo_orbite, passaggi_convessi, PIANTE,
                              CONVESSI, V)

QUI = Path(__file__).resolve().parent
D_REF, RAGGIO = 0.30, 0.9
TH0 = math.degrees(math.acos(D_REF / RAGGIO))      # angolo del traverso del vertice


def correzioni(pianta, livello):
    """Parametri del codice per 'livello' correzioni: 0 nessuna, 1 resa, 2 + punto di
    controllo nell'ICR, 3 + anteprima del feedforward."""
    p = PIANTE[pianta]
    # resa fissa e nota: qui si separano gli effetti; la stima in linea e' provata
    # a parte (README, sezione 7)
    ctrl, xc = {'yaw_yield_adapt': False}, 0.0
    if livello >= 1:
        ctrl['yaw_yield'] = p['k_yaw']
    if livello >= 2:
        xc = p['x_icr']
    if livello >= 3:
        ctrl['actuator_lag'] = p['tau'] + p['T1']
    return ctrl, xc


def curva(log):
    """Primo passaggio convesso: (angolo di orbita in gradi, distanza dal vertice)."""
    P = np.array([(l[1], l[2]) for l in log])
    C, g, th, r = passaggi_convessi(P, RAGGIO)[0]
    return th - TH0, r, P[g], C


def curva_gazebo(csv_path):
    d = np.genfromtxt(csv_path, delimiter=',', names=True)
    P = np.c_[d['x'], d['y']]
    C, g, th, r = passaggi_convessi(P, RAGGIO)[0]
    return th - TH0, r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--uscita', default=str(QUI.parent / 'dati' / 'fase1_wall_following'
                                            / 'orbita_spigoli_convessi'))
    ap.add_argument('--gazebo', default=None,
                    help='distanza_vera.csv di una prova di Gazebo, per sovrapporla')
    ap.add_argument('--senza-giri', action='store_true', help='salta confronto_giro.csv')
    a = ap.parse_args()
    out = Path(a.uscita)
    out.mkdir(parents=True, exist_ok=True)
    T = 75.0          # basta per il primo spigolo convesso partendo da (0.30, -3.0)

    # ------------------------------------------------------------ decomposizione
    g = PIANTE['gazebo']
    casi = [('uniciclo ideale', PIANTE['ideale'], '#222222'),
            (f"solo ritardo ({g['tau']:.2f} + {g['T1']:.2f} s)",
             dict(PIANTE['ideale'], tau=g['tau'], T1=g['T1']), '#1f77b4'),
            (f"solo resa (k = {g['k_yaw']:.2f})", dict(PIANTE['ideale'], k_yaw=g['k_yaw']), '#2ca02c'),
            (f"solo ICR (x = {g['x_icr']:.3f} m)", dict(PIANTE['ideale'], x_icr=g['x_icr']), '#ff7f0e'),
            ('tutti e tre (modello di Gazebo)', g, '#d62728')]
    fig, ax = plt.subplots(figsize=(8, 4.8))
    for nome, pl, col in casi:
        th, r, _, _ = curva(corre(T=T, **pl))
        ax.plot(th, r, color=col, lw=2, label=nome)
    if a.gazebo:
        th, r = curva_gazebo(a.gazebo)
        ax.plot(th[::4], r[::4], 'o', ms=3, color='#d62728', alpha=0.5, label='Gazebo, misurato')
    ax.axhline(D_REF, color='grey', ls='--', lw=1)
    ax.axvspan(0, 90, color='grey', alpha=0.08)
    ax.set_xlim(-30, 120)
    ax.set_ylim(0.25, 0.60)
    ax.set_xlabel("angolo percorso attorno al vertice [deg]  (0 = al traverso, 90 = fine dell'orbita)")
    ax.set_ylabel('distanza di base_link dal vertice [m]')
    ax.set_title('Orbita sullo spigolo convesso a 0.4 m/s, codice senza correzioni')
    ax.legend(fontsize=8, loc='upper left')
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out / 'decomposizione.png', dpi=140)
    plt.close(fig)

    # ------------------------------------------------------------ correzioni
    nomi = ['senza correzioni', '+ resa compensata', '+ punto di controllo nell\'ICR',
            '+ anteprima del feedforward']
    colori = ['#d62728', '#ff7f0e', '#1f77b4', '#2ca02c']
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 5))
    for lv in range(4):
        ctrl, xc = correzioni('gazebo', lv)
        th, r, P, C = curva(corre(T=T, ctrl=ctrl, control_x=xc, **g))
        a1.plot(th, r, color=colori[lv], lw=2, label=nomi[lv])
        a2.plot(P[:, 0] - C[0], P[:, 1] - C[1], color=colori[lv], lw=2, label=nomi[lv])
    a1.axhline(D_REF, color='grey', ls='--', lw=1)
    a1.axhline(math.hypot(D_REF, g['x_icr']), color='#1f77b4', ls=':', lw=1)
    a1.text(-28, math.hypot(D_REF, g['x_icr']) + 0.003, 'base_link con punto di controllo a d_ref',
            fontsize=7, color='#1f77b4')
    a1.axvspan(0, 90, color='grey', alpha=0.08)
    a1.set_xlim(-30, 120)
    a1.set_ylim(0.25, 0.60)
    a1.set_xlabel('angolo percorso attorno al vertice [deg]')
    a1.set_ylabel('distanza di base_link dal vertice [m]')
    a1.set_title('Modello di Gazebo, 0.4 m/s')
    a1.legend(fontsize=8, loc='upper left')
    a1.grid(alpha=0.3)
    # pareti attorno al vertice (coordinate relative)
    i = int(np.argmin(np.linalg.norm(V - CONVESSI[0], axis=1)))
    for j in (i - 1, i + 1):
        w = V[j % len(V)] - V[i]
        w = w / np.linalg.norm(w) * 1.2
        a2.plot([0, w[0]], [0, w[1]], color='k', lw=3)
    tt = np.linspace(0, 2 * math.pi, 200)
    a2.plot(D_REF * np.cos(tt), D_REF * np.sin(tt), color='grey', ls='--', lw=1,
            label='cerchio di raggio d_ref')
    a2.set_aspect('equal')
    a2.set_xlim(-0.9, 0.9)
    a2.set_ylim(-0.9, 0.9)
    a2.set_xlabel('x dal vertice [m]')
    a2.set_ylabel('y dal vertice [m]')
    a2.set_title('Traiettoria di base_link attorno allo spigolo')
    a2.grid(alpha=0.3)
    a2.legend(fontsize=7, loc='lower right')
    fig.tight_layout()
    fig.savefig(out / 'correzioni.png', dpi=140)
    plt.close(fig)

    # ------------------------------------------------------------ giro completo
    if a.senza_giri:
        return
    righe = []
    for pianta in ('gazebo', 'reale'):
        for v in (0.2, 0.4, 0.6):
            for lv in (0, 3):
                ctrl, xc = correzioni(pianta, lv)
                log = corre(T=400.0 * 0.4 / v + 10, v_nom=v, ctrl=ctrl, control_x=xc,
                            **PIANTE[pianta])
                m = metriche(log)
                orb = profilo_orbite(log)
                righe.append(dict(
                    modello=pianta, v_nom=v, correzioni='tutte' if lv else 'nessuna',
                    rms_dritti_mm=round(m['rms_dritti_mm'], 1),
                    concavo_min_m=round(m['concavo'][0], 3),
                    smusso_min_m=round(m['smusso'][0], 3), smusso_max_m=round(m['smusso'][1], 3),
                    convesso_min_m=round(m['convesso'][0], 3),
                    convesso_max_m=round(m['convesso'][1], 3),
                    orbite=len(orb)))
                print(righe[-1])
    with open(out / 'confronto_giro.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(righe[0]))
        w.writeheader()
        w.writerows(righe)


if __name__ == '__main__':
    main()
