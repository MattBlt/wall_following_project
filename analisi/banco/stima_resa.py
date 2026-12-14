"""Stima in linea della resa in rotazione (integratore su k), provata sul banco.

Produce stima_resa.png in dati/fase1_wall_following/orbita_spigoli_convessi/:
la resa stimata nel tempo, partendo da 1.0 (nessuna conoscenza), sul modello di Gazebo
con un cambio di pavimento a meta' prova (k da 0.77 a 0.62), e la rotazione comandata.

    cd analisi && env -u PYTHONPATH uv run banco/stima_resa.py
"""
import argparse
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from banco_cinematico import corre, PIANTE

QUI = Path(__file__).resolve().parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--uscita', default=str(QUI.parent / 'dati' / 'fase1_wall_following'
                                            / 'orbita_spigoli_convessi'))
    a = ap.parse_args()
    out = Path(a.uscita)
    out.mkdir(parents=True, exist_ok=True)
    g = PIANTE['gazebo']
    T_cambio, k1, k2 = 100.0, 0.77, 0.62
    vera = lambda t: k1 if t < T_cambio else k2
    log = corre(T=200, ctrl=dict(yaw_yield=1.0, actuator_lag=g['tau'] + g['T1']),
                control_x=g['x_icr'], k_yaw_fn=vera, **g)
    t = np.array([l[0] for l in log])
    k = np.array([l[-1] for l in log])
    w = np.array([l[5] for l in log])
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 5.5), sharex=True,
                                 gridspec_kw={'height_ratios': [2, 1]})
    a1.plot(t, [vera(x) for x in t], color='grey', ls='--', lw=1.5, label='resa vera')
    a1.plot(t, k, color='#1f77b4', lw=2, label='resa stimata (parte da 1.0)')
    a1.axvline(T_cambio, color='#d62728', lw=1, ls=':')
    a1.text(T_cambio + 1, 0.97, 'cambio di pavimento', color='#d62728', fontsize=8)
    a1.set_ylabel('resa in rotazione k')
    a1.set_ylim(0.55, 1.05)
    a1.legend(fontsize=8, loc='upper right')
    a1.grid(alpha=0.3)
    a2.plot(t, w, color='#555555', lw=1)
    a2.set_ylabel('omega comandata [rad/s]')
    a2.set_xlabel('tempo [s]')
    a2.grid(alpha=0.3)
    fig.suptitle('Stima in linea della resa dal giroscopio, banco con il modello di Gazebo, 0.4 m/s')
    fig.tight_layout()
    fig.savefig(out / 'stima_resa.png', dpi=140)
    i1 = (t > 60) & (t < T_cambio)
    i2 = t > 150
    print(f'resa stimata: {k[i1].mean():.3f} (vera {k1}), dopo il cambio {k[i2].mean():.3f} (vera {k2})')
    print(f'prima curva: stima a t=10 s {np.interp(10, t, k):.3f}')


if __name__ == '__main__':
    main()
