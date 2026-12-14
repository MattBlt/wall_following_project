"""Fase 2: odometria grezza contro uscita dell'EKF, su una o più bag di Gazebo.

Per ogni prova (una cartella con dentro la bag con /odom, /odom_noisy, /odometry/filtered):
  - le due stime interpolate sui timestamp di /odom (ground truth), tempo = header.stamp;
  - controllo di coerenza: offset iniziale di ciascuna stima rispetto a /odom;
  - errore di posizione e di yaw nel tempo, per grezza e filtrata, valutato a fine moto
    (non all'ultimo campione: da fermo il bias del giroscopio fa ancora derivare l'EKF);
  - confronto con le previsioni teoriche:
        yaw grezza   = -2*eps/L * s(t)      (raggi delle ruote R(1+eps), R(1-eps))
        yaw filtrata = bias * (t - t_ekf0)  (bias costante del giroscopio)
    e, derivata da queste, la previsione di posizione: il percorso vero con ogni
    incremento ruotato dell'errore di yaw previsto in quell'istante;
  - velocità laterale dell'EKF durante il moto (vincolo anolonomo: attesa ~0).
Nessuna ipotesi sulla forma del percorso: vale per il quadrato e per il wall following.

Uso (dalla cartella analisi/):
    env -u PYTHONPATH uv run confronto_ekf.py dati/fase2_ekf/quadrati/quadrato_01
    env -u PYTHONPATH uv run confronto_ekf.py dati/fase2_ekf/quadrati/quadrato_*    # più prove + riepilogo
Opzioni utili:
    --bias 0.001  --eps 0.005  --L 0.172   parametri del modello d'errore (devono essere
                                           quelli usati da imu_noise e odom_noise)
    --senza-allineamento                   non riportare le stime nel frame di /odom
Uscite: <prova>/confronto_ekf.png, <prova>/confronto_ekf.csv, e con più prove
        dati/fase2_ekf/quadrati/riepilogo_ekf.csv
"""
import argparse
import csv
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

TOPIC = {'vera': '/odom', 'grezza': '/odom_noisy', 'filtrata': '/odometry/filtered'}
SOGLIA_V = 0.01          # m/s: sopra questa velocità lineare il robot è in moto
SOGLIA_W = 0.01          # rad/s: idem per la velocità angolare
COLORI = {'vera': '#3a4652', 'grezza': '#c77700', 'filtrata': '#1b7f8c'}


class ProvaNonValida(Exception):
    pass


def wrap(a):
    """Angolo ridotto in [-pi, pi)."""
    return (np.asarray(a) + math.pi) % (2 * math.pi) - math.pi


# --------------------------------------------------------------------------- bag
def leggi_bag(cartella):
    """Per ogni topic un array (N, 7): stamp, x, y, yaw, vx, vy, wz, ordinato per stamp."""
    ts = get_typestore(Stores.ROS2_HUMBLE)
    bags = [p.parent for p in Path(cartella).rglob('metadata.yaml')]
    if not bags:
        raise ProvaNonValida('nessuna bag (metadata.yaml) trovata')
    dati = {k: [] for k in TOPIC}
    nome = {v: k for k, v in TOPIC.items()}
    with AnyReader(bags, default_typestore=ts) as r:
        conn = [c for c in r.connections if c.topic in nome]
        for c, _, raw in r.messages(connections=conn):
            m = r.deserialize(raw, c.msgtype)
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            p, q = m.pose.pose.position, m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            tw = m.twist.twist
            dati[nome[c.topic]].append((st, p.x, p.y, yaw, tw.linear.x, tw.linear.y, tw.angular.z))
    mancano = [TOPIC[k] for k, v in dati.items() if len(v) < 2]
    if mancano:
        raise ProvaNonValida(f"topic assenti nella bag: {', '.join(mancano)}")
    out = {}
    for k, v in dati.items():
        a = np.array(v)
        a = a[np.argsort(a[:, 0], kind='stable')]
        _, uniq = np.unique(a[:, 0], return_index=True)      # stamp ripetuti: si tiene il primo
        out[k] = a[uniq]
    return out


def interpola(stima, t):
    """Posa della stima sui tempi t; NaN fuori dall'intervallo coperto dalla stima.
    Lo yaw si interpola srotolato, altrimenti a cavallo di ±pi verrebbe una media sbagliata."""
    ts = stima[:, 0]
    x = np.interp(t, ts, stima[:, 1], left=np.nan, right=np.nan)
    y = np.interp(t, ts, stima[:, 2], left=np.nan, right=np.nan)
    yaw = wrap(np.interp(t, ts, np.unwrap(stima[:, 3]), left=np.nan, right=np.nan))
    return np.column_stack((x, y, yaw))


def allinea(S, V, k):
    """Rototraslazione che porta la posa della stima all'istante k su quella vera, applicata
    a tutta la stima.  Serve quando i due frame odom hanno origini diverse (l'EKF parte da
    (0, 0), /odom dalla posa di spawn nel mondo Gazebo)."""
    dth = float(wrap(V[k, 2] - S[k, 2]))
    c, s = math.cos(dth), math.sin(dth)
    R = np.array([[c, -s], [s, c]])
    tr = V[k, :2] - R @ S[k, :2]
    out = S.copy()
    out[:, :2] = S[:, :2] @ R.T + tr
    out[:, 2] = wrap(S[:, 2] + dth)
    return out


def errore_posizione_previsto(P, dyaw, k0):
    """Errore di posizione che si avrebbe se l'unico errore fosse lo yaw previsto: ogni
    incremento vero di posizione ruotato di dyaw.  Le stime integrano la velocità nel frame
    del robot con il proprio yaw, quindi l'incremento stimato è R(dyaw) * incremento vero."""
    dP = np.diff(P, axis=0)
    d = np.nan_to_num(dyaw[1:])
    c, s = np.cos(d), np.sin(d)
    ex = (c - 1) * dP[:, 0] - s * dP[:, 1]
    ey = s * dP[:, 0] + (c - 1) * dP[:, 1]
    ex[:k0] = 0.0
    ey[:k0] = 0.0
    E = np.vstack(([0.0, 0.0], np.column_stack((np.cumsum(ex), np.cumsum(ey)))))
    return np.linalg.norm(E, axis=1)


# --------------------------------------------------------------------------- analisi
def analizza(cartella, args):
    b = leggi_bag(cartella)
    vera = b['vera']
    t = vera[:, 0]
    V = vera[:, 1:4]
    t_ekf0 = float(b['filtrata'][0, 0])

    # percorso vero cumulato
    s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(V[:, :2], axis=0), axis=1))))

    # inizio e fine del moto, dalla twist di /odom; se il plugin la pubblica nulla,
    # dalla posa differenziata
    v = np.hypot(vera[:, 4], vera[:, 5])
    w = np.abs(vera[:, 6])
    if not (v.any() or w.any()):
        dt = np.gradient(t)
        v = np.hypot(np.gradient(V[:, 0]), np.gradient(V[:, 1])) / dt
        w = np.abs(np.gradient(np.unwrap(V[:, 2]))) / dt
    moto = np.where((v > SOGLIA_V) | (w > SOGLIA_W))[0]
    if not len(moto):
        raise ProvaNonValida('il robot non si muove mai')
    i0, i1 = int(moto[0]), int(moto[-1])

    res = dict(prova=Path(cartella).name, t_ekf0=t_ekf0, t_inizio=float(t[i0]), t_fine=float(t[i1]),
               durata=float(t[i1] - t[i0]), percorso=float(s[i1] - s[i0]), T=float(t[i1] - t_ekf0))
    serie = dict(t=t, s=s, x=V[:, 0], y=V[:, 1], yaw=V[:, 2])
    traiettorie = {'vera': V}

    prev_yaw = {'grezza': -2.0 * args.eps / args.L * s,
                'filtrata': np.where(t >= t_ekf0, args.bias * (t - t_ekf0), np.nan)}

    for k in ('grezza', 'filtrata'):
        S = interpola(b[k], t)
        valido = np.where(np.isfinite(S[:, 0]))[0]
        if not len(valido) or valido[0] > i1:
            raise ProvaNonValida(f'{TOPIC[k]} non copre il moto')
        kr = int(valido[0])
        # controllo di coerenza, PRIMA dell'allineamento
        res[f'{k}_off_pos'] = float(np.linalg.norm(S[kr, :2] - V[kr, :2]))
        res[f'{k}_off_yaw'] = float(wrap(S[kr, 2] - V[kr, 2]))
        res[f'{k}_t_rif'] = float(t[kr])
        if not args.senza_allineamento:
            S = allinea(S, V, kr)
        e_pos = np.linalg.norm(S[:, :2] - V[:, :2], axis=1)
        # srotolato: errore di yaw continuo anche oltre ±180°
        e_yaw = wrap(S[:, 2] - V[:, 2])
        ok = ~np.isnan(e_yaw)          # unwrap propagherebbe i nan
        e_yaw[ok] = np.unwrap(e_yaw[ok])
        p_pos = errore_posizione_previsto(V[:, :2], prev_yaw[k], kr)
        p_pos[:kr] = np.nan
        traiettorie[k] = S
        serie[f'err_pos_{k}'] = e_pos
        serie[f'err_yaw_{k}'] = e_yaw
        serie[f'prev_pos_{k}'] = p_pos
        serie[f'prev_yaw_{k}'] = prev_yaw[k]
        res[f'{k}_e_pos'] = float(e_pos[i1])
        res[f'{k}_e_yaw'] = float(e_yaw[i1])
        res[f'{k}_p_pos'] = float(p_pos[i1])
        res[f'{k}_p_yaw'] = float(prev_yaw[k][i1])

    # velocità laterale dell'EKF durante il moto
    f = b['filtrata']
    mf = (f[:, 0] >= t[i0]) & (f[:, 0] <= t[i1])
    vy = np.abs(f[mf, 5])
    res['vy_rms'] = float(np.sqrt(np.mean(vy ** 2))) if len(vy) else float('nan')
    res['vy_max'] = float(vy.max()) if len(vy) else float('nan')

    # CSV campione per campione (unità SI: m, rad)
    nomi = ['t', 's', 'x', 'y', 'yaw',
            'err_pos_grezza', 'err_yaw_grezza', 'prev_pos_grezza', 'prev_yaw_grezza',
            'err_pos_filtrata', 'err_yaw_filtrata', 'prev_pos_filtrata', 'prev_yaw_filtrata']
    np.savetxt(Path(cartella) / 'confronto_ekf.csv', np.column_stack([serie[n] for n in nomi]),
               delimiter=',', header=','.join(nomi), comments='', fmt='%.6f')
    figura(cartella, res, serie, traiettorie, i0, i1)
    return res


def figura(cartella, res, serie, traiettorie, i0, i1):
    fig = plt.figure(figsize=(13, 7.5))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.1, 1])
    ax = fig.add_subplot(gs[:, 0])
    for k, P in traiettorie.items():
        ax.plot(P[:, 0], P[:, 1], color=COLORI[k], lw=1.6 if k == 'vera' else 1.1, label=k)
    xv, yv = traiettorie['vera'][i0, :2]
    ax.plot(xv, yv, 'o', color=COLORI['vera'], ms=6, label='inizio moto')
    for k, P in traiettorie.items():
        ax.plot(P[i1, 0], P[i1, 1], 's', color=COLORI[k], ms=5)
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc='best')
    ax.set_title('(a) Traiettorie nel frame di /odom (quadratini: fine moto)', fontsize=10)

    t = serie['t']
    ax2 = fig.add_subplot(gs[0, 1])
    ax3 = fig.add_subplot(gs[1, 1], sharex=ax2)
    for k in ('grezza', 'filtrata'):
        ax2.plot(t, serie[f'err_pos_{k}'], color=COLORI[k], lw=1.1, label=k)
        ax3.plot(t, np.degrees(serie[f'err_yaw_{k}']), color=COLORI[k], lw=1.1, label=k)
        ax3.plot(t, np.degrees(serie[f'prev_yaw_{k}']), color=COLORI[k], lw=1.0, ls='--',
                 label=f'{k}, previsione')
    for a in (ax2, ax3):
        a.axvspan(t[0], res['t_inizio'], color='#8a96a3', alpha=0.12, lw=0)
        a.axvspan(res['t_fine'], t[-1], color='#8a96a3', alpha=0.12, lw=0)
        a.axvline(res['t_ekf0'], color='#3a4652', lw=0.8, ls=':')
        a.grid(alpha=0.3)
    ax2.set_ylabel('errore di posizione [m]')
    ax2.set_title('(b) Errore di posizione (grigio: robot fermo, puntinato: t_ekf0)', fontsize=10)
    ax2.legend(fontsize=8, loc='upper left')
    ax3.axhline(0, color='#3a4652', lw=0.6)
    ax3.set_xlabel('t [s] (tempo simulato)'); ax3.set_ylabel('errore di yaw [deg]')
    ax3.set_title('(c) Errore di yaw, tratteggiate le previsioni teoriche', fontsize=10)
    ax3.legend(fontsize=8, loc='best')
    fig.suptitle(f"{res['prova']} · percorso {res['percorso']:.1f} m in {res['durata']:.0f} s · "
                 f"fine moto: grezza {res['grezza_e_pos']:.3f} m / {math.degrees(res['grezza_e_yaw']):+.1f}°, "
                 f"filtrata {res['filtrata_e_pos']:.3f} m / {math.degrees(res['filtrata_e_yaw']):+.1f}°",
                 fontsize=11)
    fig.tight_layout()
    fig.savefig(Path(cartella) / 'confronto_ekf.png', dpi=130)
    plt.close(fig)


def stampa(res, args):
    print(f"\n== {res['prova']} ==")
    print('  coerenza iniziale (offset rispetto a /odom, prima dell\'allineamento):')
    for k in ('grezza', 'filtrata'):
        nota = ''
        if res[f'{k}_off_pos'] > 0.01 or abs(res[f'{k}_off_yaw']) > math.radians(0.5):
            nota = ('  ← NON nullo: ' + ('stima non allineata' if args.senza_allineamento
                                         else 'allineata con una rototraslazione'))
        print(f"    {k:<9} a t = {res[f'{k}_t_rif']:6.2f} s: posizione {res[f'{k}_off_pos']*1000:7.1f} mm, "
              f"yaw {math.degrees(res[f'{k}_off_yaw']):+6.2f}°{nota}")
    print(f"  t_ekf0 {res['t_ekf0']:.2f} s · moto da {res['t_inizio']:.2f} a {res['t_fine']:.2f} s · "
          f"durata {res['durata']:.1f} s · percorso {res['percorso']:.2f} m · T = {res['T']:.1f} s")
    print("  a fine moto              misurato   previsto")
    for k in ('grezza', 'filtrata'):
        print(f"    {k:<9} posizione  {res[f'{k}_e_pos']:8.3f} m {res[f'{k}_p_pos']:8.3f} m")
        print(f"    {'':<9} yaw        {math.degrees(res[f'{k}_e_yaw']):+8.2f}° {math.degrees(res[f'{k}_p_yaw']):+8.2f}°")
    print(f"  vy filtrata durante il moto: RMS {res['vy_rms']*1000:.3g} mm/s · max {res['vy_max']*1000:.3g} mm/s")


# colonne del riepilogo: (chiave, intestazione, fattore di scala)
COLONNE = [('grezza_e_pos', 'pos grezza [m]', 1.0), ('grezza_p_pos', 'prev [m]', 1.0),
           ('grezza_e_yaw', 'yaw grezza [deg]', 180 / math.pi), ('grezza_p_yaw', 'prev [deg]', 180 / math.pi),
           ('filtrata_e_pos', 'pos filtr. [m]', 1.0), ('filtrata_p_pos', 'prev [m]', 1.0),
           ('filtrata_e_yaw', 'yaw filtr. [deg]', 180 / math.pi), ('filtrata_p_yaw', 'prev [deg]', 180 / math.pi),
           ('vy_rms', 'vy RMS [mm/s]', 1000.0)]


def riepilogo(tutti, cartella):
    print(f'\n== Riepilogo su {len(tutti)} prove: errori a fine moto, media ± dev. std ==')
    for chiave, nome, f in COLONNE:
        a = np.array([r[chiave] for r in tutti]) * f
        print(f"  {nome:<18} {a.mean():+9.3f} ± {a.std(ddof=1):7.3f}")
    out = Path(cartella) / 'riepilogo_ekf.csv'
    campi = ['prova', 'durata', 'percorso', 'T'] + [c for c, _, _ in COLONNE] + ['vy_max']
    with open(out, 'w', newline='') as fh:
        wr = csv.writer(fh)
        wr.writerow(campi)
        for r in tutti:
            wr.writerow([r['prova']] + [f'{r[c]:.6f}' for c in campi[1:]])
        for nome, fn in (('media', np.mean), ('dev_std', lambda a: np.std(a, ddof=1))):
            wr.writerow([nome] + [f'{fn(np.array([r[c] for r in tutti])):.6f}' for c in campi[1:]])
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('prove', nargs='+', help='cartelle delle prove (con la bag dentro)')
    ap.add_argument('--bias', type=float, default=0.001, help='bias del giroscopio [rad/s]')
    ap.add_argument('--eps', type=float, default=0.005, help='errore relativo sui raggi delle ruote')
    ap.add_argument('--L', type=float, default=0.172, help='carreggiata [m]')
    ap.add_argument('--senza-allineamento', action='store_true',
                    help='non riportare le stime nel frame di /odom al primo campione comune')
    args = ap.parse_args()

    prove = [c for c in args.prove if Path(c).is_dir()]
    for c in args.prove:
        if not Path(c).is_dir():
            print(f'(ignoro {c}: non è una cartella)')
    if not prove:
        raise SystemExit('nessuna cartella di prova fra gli argomenti')
    tutti = []
    for c in prove:
        try:
            r = analizza(c, args)
        except ProvaNonValida as e:
            print(f'\n(salto {Path(c).name}: {e})')
            continue
        stampa(r, args)
        tutti.append(r)
    if not tutti:
        raise SystemExit('nessuna prova analizzabile')
    if len(tutti) > 1:
        print(f"\nriepilogo salvato in {riepilogo(tutti, Path(prove[0]).parent)}")
    print('figure e serie delle singole prove: <cartella prova>/confronto_ekf.png, confronto_ekf.csv')


if __name__ == '__main__':
    main()
