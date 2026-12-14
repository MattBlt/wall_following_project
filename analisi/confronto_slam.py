"""Fase 3: posa stimata da slam_toolbox contro EKF e ground truth, su bag d'uscita di run_slam.sh.

Per ogni prova (cartella con la bag che contiene /odom, /odometry/filtered, /tf con map -> odom, /map):
  - posa SLAM = (map -> odom, ultimo valore pubblicato) ∘ (odom -> base_link dell'EKF);
  - errore di posizione e di yaw nel tempo di EKF e SLAM rispetto a /odom (ground truth),
    dopo una rototraslazione al primo istante comune (le origini dei frame sono arbitrarie);
  - CORREZIONI: ogni volta che map -> odom cambia, di quanto si sposta la posa stimata del
    robot (non la trasformazione in sé: una rotazione attorno all'origine della mappa sposta
    il robot tanto più quanto è lontano). Lo scan matching corregge già di 10-15 cm a ogni
    passo, quindi l'ampiezza della correzione da sola NON distingue una chiusura del loop;
  - CHIUSURE DEL LOOP: dal grafo delle pose (/slam_toolbox/graph_visualization). Sfere
    (ns slam_toolbox) = nodi, id = indice del nodo; LINE_LIST blu (ns slam_toolbox_edges,
    id 0) = tutti i lati. Gli estremi dei segmenti si associano ai nodi per posizione; un lato
    fra nodi lontani nella catena (|i - j| > --indici-chiusura) collega il presente a un posto
    visto almeno un giro prima: è una chiusura. Istante = primo messaggio in cui compare;
  - giri: ritorni del ground truth vicino alla posa di partenza;
  - MAPPA: celle occupate dell'ultima /map, portate nel frame del mondo con la stessa
    rototraslazione, distanza dalle pareti vere (stanza_gazebo.json).

Uso (dalla cartella analisi/):
    env -u PYTHONPATH uv run confronto_slam.py dati/fase3_slam/replay/base/wf_v040_01
    env -u PYTHONPATH uv run confronto_slam.py dati/fase3_slam/replay/base/*/          # più prove + riepilogo
Opzioni:
    --indici-chiusura 10    lato di chiusura = nodi distanti più di 10 nella catena
    --stanza stanza_gazebo.json
Uscite: <prova>/confronto_slam.png, confronto_slam.csv, chiusure_slam.csv;
        con più prove <cartella madre>/riepilogo_slam.csv
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

QUI = Path(__file__).resolve().parent
SOGLIA_V = 0.01           # m/s, robot in moto
SOGLIA_W = 0.01           # rad/s
R_PARTENZA = 0.5          # m: "di nuovo alla partenza"
R_LONTANO = 2.0           # m: prima bisogna essersene allontanati di tanto
OCCUPATA = 65             # soglia di occupazione (come map_saver)
TOPIC_GRAFO = '/slam_toolbox/graph_visualization'
COLORI = {'vera': '#3a4652', 'ekf': '#1b7f8c', 'slam': '#b8325a'}


class ProvaNonValida(Exception):
    pass


def wrap(a):
    return (np.asarray(a) + math.pi) % (2 * math.pi) - math.pi


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


# --------------------------------------------------------------------------- lettura
def leggi_bag(cartella, map_frame, odom_frame):
    ts = get_typestore(Stores.ROS2_HUMBLE)
    bags = [p.parent for p in Path(cartella).rglob('metadata.yaml')]
    if not bags:
        raise ProvaNonValida('nessuna bag (metadata.yaml) trovata')
    vera, ekf, mo, mappa, grafi = [], [], [], None, []
    with AnyReader(bags, default_typestore=ts) as r:
        conn = [c for c in r.connections
                if c.topic in ('/odom', '/odometry/filtered', '/tf', '/map', TOPIC_GRAFO)]
        for c, tb, raw in r.messages(connections=conn):
            m = r.deserialize(raw, c.msgtype)
            if c.topic == TOPIC_GRAFO:
                grafi.append(leggi_grafo(m, tb * 1e-9))
            elif c.topic == '/tf':
                for tr in m.transforms:
                    if tr.header.frame_id == map_frame and tr.child_frame_id == odom_frame:
                        st = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
                        p = tr.transform.translation
                        mo.append((st, p.x, p.y, yaw_q(tr.transform.rotation)))
            elif c.topic == '/map':
                mappa = m                           # tiene l'ultima
            else:
                st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                p = m.pose.pose.position
                tw = m.twist.twist
                riga = (st, p.x, p.y, yaw_q(m.pose.pose.orientation),
                        tw.linear.x, tw.linear.y, tw.angular.z)
                (vera if c.topic == '/odom' else ekf).append(riga)
    for nome, v in (('/odom', vera), ('/odometry/filtered', ekf), (f'TF {map_frame} -> {odom_frame}', mo)):
        if len(v) < 2:
            raise ProvaNonValida(f'{nome} assente o quasi vuoto nella bag')
    return ordina(vera), ordina(ekf), ordina(mo), mappa, grafi


def leggi_grafo(m, t_bag):
    """Un MarkerArray del grafo → (t, {id_nodo: (x, y)}, [(i, j), ...]).
    t = stamp degli header (tempo simulato); se nulli, il tempo della bag."""
    nodi, segmenti, stamps = {}, [], []
    for mk in m.markers:
        st = mk.header.stamp.sec + mk.header.stamp.nanosec * 1e-9
        if st > 0:
            stamps.append(st)
        if mk.ns == 'slam_toolbox' and mk.type == 2:                      # SPHERE = nodo
            nodi[int(mk.id)] = (mk.pose.position.x, mk.pose.position.y)
        elif mk.ns == 'slam_toolbox_edges' and mk.type == 5 and mk.id == 0:  # LINE_LIST, tutti i lati
            pts = [(p.x, p.y) for p in mk.points]
            segmenti += list(zip(pts[0::2], pts[1::2]))
    lati = []
    if nodi and segmenti:
        ids = np.array(list(nodi))
        P = np.array([nodi[i] for i in ids])
        for a, b in segmenti:
            ia = ids[np.argmin(np.hypot(*(P - a).T))]
            ib = ids[np.argmin(np.hypot(*(P - b).T))]
            if ia != ib:
                lati.append((int(min(ia, ib)), int(max(ia, ib))))
    return (max(stamps) if stamps else t_bag), nodi, lati


def chiusure_dal_grafo(grafi, min_indici):
    """Lati con |i - j| > min_indici, ciascuno all'istante in cui compare per la prima volta."""
    visti, out = set(), []
    for t, _, lati in sorted(grafi, key=lambda g: g[0]):
        for i, j in lati:
            if (i, j) not in visti:
                visti.add((i, j))
                if j - i > min_indici:
                    out.append((t, i, j))
    return out


def ordina(v):
    a = np.array(v, float)
    a = a[np.argsort(a[:, 0], kind='stable')]
    _, uniq = np.unique(a[:, 0], return_index=True)
    return a[uniq]


def carica_stanza(path):
    s = json.loads(Path(path).read_text())
    return np.array(s['vertici'], float)


def distanza_pareti(P, V):
    """Distanza di ogni punto P (N,2) dal contorno chiuso V (n,2)."""
    A, B = V, np.roll(V, -1, axis=0)
    E = B - A
    L2 = (E * E).sum(1)
    out = np.full(len(P), np.inf)
    for i in range(0, len(P), 20000):              # a blocchi: la matrice N×n può essere grande
        Q = P[i:i + 20000]
        u = np.clip(((Q[:, None, :] - A[None]) * E[None]).sum(2) / L2[None], 0.0, 1.0)
        out[i:i + 20000] = np.linalg.norm(Q[:, None, :] - (A[None] + u[..., None] * E[None]), axis=2).min(1)
    return out


# --------------------------------------------------------------------------- geometria
def componi(T, P):
    """T (N,3) ∘ P (N,3): pose 2D (x, y, yaw)."""
    c, s = np.cos(T[:, 2]), np.sin(T[:, 2])
    return np.column_stack((T[:, 0] + c * P[:, 0] - s * P[:, 1],
                            T[:, 1] + s * P[:, 0] + c * P[:, 1],
                            wrap(T[:, 2] + P[:, 2])))


def interpola(stima, t):
    ts = stima[:, 0]
    x = np.interp(t, ts, stima[:, 1], left=np.nan, right=np.nan)
    y = np.interp(t, ts, stima[:, 2], left=np.nan, right=np.nan)
    yaw = wrap(np.interp(t, ts, np.unwrap(stima[:, 3]), left=np.nan, right=np.nan))
    return np.column_stack((x, y, yaw))


def tieni(stima, t):
    """Ultimo valore pubblicato prima di t (map -> odom è a gradini, non si interpola)."""
    k = np.searchsorted(stima[:, 0], t, side='right') - 1
    out = np.full((len(t), 3), np.nan)
    ok = k >= 0
    out[ok] = stima[k[ok], 1:4]
    return out


def trasformazione_allineamento(S, V, k):
    """(R, tr, dth) che porta la posa S[k] su V[k]."""
    dth = float(wrap(V[k, 2] - S[k, 2]))
    c, s = math.cos(dth), math.sin(dth)
    R = np.array([[c, -s], [s, c]])
    return R, V[k, :2] - R @ S[k, :2], dth


def applica(R, tr, dth, S):
    out = S.copy()
    out[:, :2] = S[:, :2] @ R.T + tr
    if S.shape[1] > 2:
        out[:, 2] = wrap(S[:, 2] + dth)
    return out


def ate_rms(P, Q):
    """RMS di |R P + t - Q| con R, t ai minimi quadrati (Umeyama 1991, solo rotazione e traslazione)."""
    mp, mq = P.mean(0), Q.mean(0)
    H = (P - mp).T @ (Q - mq)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return float(np.sqrt(np.mean(np.sum((P @ R.T + (mq - R @ mp) - Q) ** 2, axis=1))))


def celle_occupate(mappa):
    """Centri delle celle occupate nel frame della mappa (map)."""
    info = mappa.info
    w, h, res = info.width, info.height, info.resolution
    d = np.asarray(mappa.data, dtype=np.int16).reshape(h, w)
    jj, ii = np.nonzero(d >= OCCUPATA)
    lx, ly = (ii + 0.5) * res, (jj + 0.5) * res
    o = info.origin
    th = yaw_q(o.orientation)
    c, s = math.cos(th), math.sin(th)
    return np.column_stack((o.position.x + c * lx - s * ly, o.position.y + s * lx + c * ly)), res


# --------------------------------------------------------------------------- analisi
def analizza(cartella, args, stanza):
    vera, ekf, mo, mappa, grafi = leggi_bag(cartella, args.map_frame, args.odom_frame)
    t = vera[:, 0]
    V = vera[:, 1:4]

    # moto, dalla twist di /odom (o dalla posa differenziata se nulla)
    v, w = np.hypot(vera[:, 4], vera[:, 5]), np.abs(vera[:, 6])
    if not (v.any() or w.any()):
        dt = np.gradient(t)
        v = np.hypot(np.gradient(V[:, 0]), np.gradient(V[:, 1])) / dt
        w = np.abs(np.gradient(np.unwrap(V[:, 2]))) / dt
    moto = np.where((v > SOGLIA_V) | (w > SOGLIA_W))[0]
    if not len(moto):
        raise ProvaNonValida('il robot non si muove mai')
    i0, i1 = int(moto[0]), int(moto[-1])
    s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(V[:, :2], axis=0), axis=1))))

    # stime sui tempi del ground truth
    E = interpola(ekf, t)                       # odom -> base_link
    M = tieni(mo, t)                            # map -> odom
    S = componi(M, E)                           # map -> base_link
    valido = np.where(np.isfinite(S[:, 0]))[0]
    if not len(valido) or valido[0] > i1:
        raise ProvaNonValida('map -> odom non copre il moto')
    kr = int(valido[0])

    Re, tre, dthe = trasformazione_allineamento(E, V, kr)
    Rs, trs, dths = trasformazione_allineamento(S, V, kr)
    E_al, S_al = applica(Re, tre, dthe, E), applica(Rs, trs, dths, S)
    err = {}
    for k, P in (('ekf', E_al), ('slam', S_al)):
        err[f'pos_{k}'] = np.linalg.norm(P[:, :2] - V[:, :2], axis=1)
        err[f'yaw_{k}'] = wrap(P[:, 2] - V[:, 2])

    # giri: ritorni vicino alla posa di inizio moto
    d0 = np.linalg.norm(V[:, :2] - V[i0, :2], axis=1)
    giri_t, lontano = [], False
    for i in range(i0, i1 + 1):
        if d0[i] > R_LONTANO:
            lontano = True
        elif lontano and d0[i] < R_PARTENZA:
            giri_t.append(float(t[i]))
            lontano = False
    giri_rot = abs(float(np.unwrap(V[i0:i1 + 1, 2])[-1] - V[i0, 2])) / (2 * math.pi)

    # correzioni: ogni cambio di map -> odom, effetto sulla posa del robot in quell'istante
    corr = []
    cambia = np.where(np.any(np.abs(np.diff(mo[:, 1:4], axis=0)) > 1e-9, axis=1))[0] + 1
    for j in cambia:
        tj = mo[j, 0]
        p = interpola(ekf, np.array([tj]))
        if not np.isfinite(p[0, 0]):
            continue
        prima = componi(mo[j - 1:j, 1:4], p)[0]
        dopo = componi(mo[j:j + 1, 1:4], p)[0]
        corr.append((tj, float(np.linalg.norm(dopo[:2] - prima[:2])), float(wrap(dopo[2] - prima[2]))))
    corr = np.array(corr) if corr else np.zeros((0, 3))

    # chiusure del loop, dal grafo
    chiusure = []
    if grafi:
        for tc, ni, nj in chiusure_dal_grafo(grafi, args.indici_chiusura):
            ig = int(np.clip(np.searchsorted(t, tc), 1, len(t) - 1))
            # correzione applicata con la chiusura: il grafo viene pubblicato ogni
            # map_update_interval (5 s), quindi la chiusura è avvenuta nei 5 s PRIMA della
            # comparsa del lato; si prende la correzione più grande in quella finestra
            vicine = corr[(corr[:, 0] >= tc - args.periodo_grafo - 0.5) & (corr[:, 0] <= tc + 0.5)] \
                if len(corr) else corr
            k = int(np.argmax(vicine[:, 1])) if len(vicine) else None
            chiusure.append(dict(t=float(tc), nodi=(ni, nj), salto=nj - ni,
                                 giro=int(np.searchsorted(giri_t, tc, side='right')) + 1,
                                 dist_partenza=float(d0[ig]),
                                 dpos=float(vicine[k, 1]) if k is not None else float('nan'),
                                 dyaw=float(vicine[k, 2]) if k is not None else float('nan'),
                                 err_prima=float(err['pos_slam'][max(ig - 25, 0)]),
                                 err_dopo=float(err['pos_slam'][min(ig + 25, len(t) - 1)])))
    ultimo = max(grafi, key=lambda g: g[0]) if grafi else None

    res = dict(prova=Path(cartella).name, durata=float(t[i1] - t[i0]), percorso=float(s[i1] - s[i0]),
               giri=len(giri_t), giri_rot=giri_rot, n_aggiornamenti=len(corr),
               corr_mediana=float(np.median(corr[:, 1])) if len(corr) else float('nan'),
               corr_p95=float(np.percentile(corr[:, 1], 95)) if len(corr) else float('nan'),
               grafo=bool(grafi),
               n_nodi=len(ultimo[1]) if ultimo else float('nan'),
               n_lati=len(ultimo[2]) if ultimo else float('nan'),
               n_chiusure=len(chiusure) if grafi else float('nan'),
               t_prima_chiusura=chiusure[0]['t'] - float(t[i0]) if chiusure else float('nan'),
               giro_prima_chiusura=chiusure[0]['giro'] if chiusure else float('nan'),
               n_chiusure_primo_giro=sum(1 for c in chiusure if c['giro'] == 1) if grafi else float('nan'))
    sel = slice(i0, i1 + 1)
    for k in ('ekf', 'slam'):
        ep = err[f'pos_{k}'][sel]
        res[f'{k}_pos_fine'] = float(err[f'pos_{k}'][i1])
        res[f'{k}_pos_rms'] = float(np.sqrt(np.nanmean(ep ** 2)))
        res[f'{k}_pos_max'] = float(np.nanmax(ep))
        res[f'{k}_yaw_fine'] = float(err[f'yaw_{k}'][i1])
        # ATE: errore di traiettoria assoluto con la rototraslazione OTTIMA su tutto il moto
        # (Umeyama, senza scala), come nei benchmark di SLAM. L'allineamento al primo istante
        # lascia un piccolo errore d'angolo costante che a 10 m dall'origine vale ~10 cm.
        P = {'ekf': E, 'slam': S}[k][sel, :2]
        ok = np.isfinite(P[:, 0])
        res[f'{k}_ate_rms'] = ate_rms(P[ok], V[sel][ok, :2])

    # mappa
    celle = None
    if mappa is not None and stanza is not None:
        Pm, res_m = celle_occupate(mappa)
        if len(Pm):
            celle = applica(Rs, trs, dths, Pm)
            dm = distanza_pareti(celle, stanza)
            res.update(mappa_celle=len(dm), mappa_mediana=float(np.median(dm)),
                       mappa_p95=float(np.percentile(dm, 95)),
                       mappa_entro_1cella=float(np.mean(dm <= res_m)),
                       mappa_oltre_15cm=float(np.mean(dm > 0.15)))
    for k in ('mappa_celle', 'mappa_mediana', 'mappa_p95', 'mappa_entro_1cella', 'mappa_oltre_15cm'):
        res.setdefault(k, float('nan'))

    # file
    nomi = ['t', 'x', 'y', 'yaw', 'pos_ekf', 'yaw_ekf', 'pos_slam', 'yaw_slam']
    np.savetxt(Path(cartella) / 'confronto_slam.csv',
               np.column_stack((t, V, err['pos_ekf'], err['yaw_ekf'], err['pos_slam'], err['yaw_slam'])),
               delimiter=',', header=','.join(nomi), comments='', fmt='%.6f')
    with open(Path(cartella) / 'chiusure_slam.csv', 'w', newline='') as fh:
        wr = csv.writer(fh)
        wr.writerow(['t', 'nodo_i', 'nodo_j', 'giro', 'dist_partenza_m', 'correzione_m',
                     'correzione_deg', 'err_prima_m', 'err_dopo_m'])
        for c in chiusure:
            wr.writerow([f"{c['t']:.3f}", c['nodi'][0], c['nodi'][1], c['giro'], f"{c['dist_partenza']:.3f}",
                         f"{c['dpos']:.4f}", f"{math.degrees(c['dyaw']):.3f}",
                         f"{c['err_prima']:.4f}", f"{c['err_dopo']:.4f}"])
    figura(cartella, res, t, V, E_al, S_al, err, corr, chiusure, giri_t, celle, stanza, i0, i1)
    return res, chiusure


def figura(cartella, res, t, V, E, S, err, corr, chiusure, giri_t, celle, stanza, i0, i1):
    fig = plt.figure(figsize=(14, 8.5))
    gs = fig.add_gridspec(3, 2, width_ratios=[1.15, 1])
    ax = fig.add_subplot(gs[:, 0])
    if celle is not None:
        ax.scatter(celle[:, 0], celle[:, 1], s=1.5, c='#8a96a3', lw=0, label='mappa SLAM (occupate)')
    if stanza is not None:
        P = np.vstack((stanza, stanza[:1]))
        ax.plot(P[:, 0], P[:, 1], color='k', lw=0.8, label='pareti vere')
    sel = slice(i0, i1 + 1)
    ax.plot(V[sel, 0], V[sel, 1], color=COLORI['vera'], lw=1.4, label='vera')
    ax.plot(E[sel, 0], E[sel, 1], color=COLORI['ekf'], lw=0.9, label='EKF')
    ax.plot(S[sel, 0], S[sel, 1], color=COLORI['slam'], lw=0.9, label='SLAM')
    for n, c in enumerate(chiusure):
        k = int(np.clip(np.searchsorted(t, c['t']), 0, len(t) - 1))
        ax.plot(S[k, 0], S[k, 1], '*', color='#f2a900', ms=13, mec='k', mew=0.6,
                label='chiusura del loop' if n == 0 else None)
    ax.plot(V[i0, 0], V[i0, 1], 'o', color=COLORI['vera'], ms=7, label='partenza')
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc='best')
    ax.set_title('(a) Mappa e traiettorie nel frame del mondo (stelle: chiusure del loop)', fontsize=10)

    axs = [fig.add_subplot(gs[i, 1]) for i in range(3)]
    for a in axs[1:]:
        a.sharex(axs[0])
    for k in ('ekf', 'slam'):
        axs[0].plot(t, err[f'pos_{k}'], color=COLORI[k], lw=1.0, label=k.upper())
        axs[1].plot(t, np.degrees(np.unwrap(np.nan_to_num(err[f'yaw_{k}']))), color=COLORI[k], lw=1.0,
                    label=k.upper())
    if len(corr):
        axs[2].vlines(corr[:, 0], 0, corr[:, 1] * 100, color=COLORI['slam'], lw=0.8,
                      label='scan matching')
    for c in chiusure:
        if math.isfinite(c['dpos']):
            axs[2].plot(c['t'], c['dpos'] * 100, '*', color='#f2a900', ms=10, mec='k', mew=0.5)
    for a in axs:
        for tg in giri_t:
            a.axvline(tg, color='#8a96a3', lw=0.8, ls='--')
        for c in chiusure:
            a.axvline(c['t'], color='#f2a900', lw=0.9, alpha=0.8)
        a.grid(alpha=0.3)
    axs[0].set_ylabel('errore pos. [m]')
    axs[0].set_title('(b) Errore di posizione (grigio: fine giro, arancio: chiusura del loop)', fontsize=10)
    axs[0].legend(fontsize=8, loc='upper left')
    axs[1].set_ylabel('errore yaw [deg]')
    axs[1].set_title('(c) Errore di yaw', fontsize=10)
    axs[2].set_ylabel('correzione [cm]')
    axs[2].set_xlabel('t [s] (tempo simulato)')
    axs[2].set_title('(d) Spostamento della posa stimata a ogni aggiornamento di map → odom', fontsize=10)
    axs[2].legend(fontsize=8, loc='upper left')
    nc = res['n_chiusure']
    fig.suptitle(f"{res['prova']} · {res['percorso']:.0f} m, {res['giri']} giri · fine moto: "
                 f"EKF {res['ekf_pos_fine']:.3f} m / {math.degrees(res['ekf_yaw_fine']):+.1f}°, "
                 f"SLAM {res['slam_pos_fine']:.3f} m / {math.degrees(res['slam_yaw_fine']):+.1f}° · "
                 f"chiusure del loop: {nc if math.isfinite(nc) else 'grafo assente'}", fontsize=11)
    fig.tight_layout()
    fig.savefig(Path(cartella) / 'confronto_slam.png', dpi=130)
    plt.close(fig)


def stampa(res, chiusure):
    print(f"\n== {res['prova']} ==")
    print(f"  moto {res['durata']:.0f} s · percorso {res['percorso']:.1f} m · giri {res['giri']} "
          f"(da rotazione {res['giri_rot']:.2f})")
    print(f"  aggiornamenti di map -> odom: {res['n_aggiornamenti']} · correzione mediana "
          f"{res['corr_mediana']*1000:.1f} mm, p95 {res['corr_p95']*1000:.1f} mm")
    print("                   fine moto            RMS sul moto   max         ATE RMS")
    for k in ('ekf', 'slam'):
        print(f"    {k.upper():<5} {res[f'{k}_pos_fine']:7.3f} m {math.degrees(res[f'{k}_yaw_fine']):+7.2f}°"
              f"   {res[f'{k}_pos_rms']:7.3f} m   {res[f'{k}_pos_max']:7.3f} m   {res[f'{k}_ate_rms']:7.3f} m")
    if not res['grafo']:
        print(f'  chiusure del loop: {TOPIC_GRAFO} assente nella bag, non contate')
    else:
        print(f"  grafo finale: {res['n_nodi']} nodi, {res['n_lati']} lati · chiusure del loop: "
              f"{res['n_chiusure']} ({res['n_chiusure_primo_giro']} durante il primo giro)")
        for c in chiusure:
            print(f"    t {c['t']:8.2f} s · giro {c['giro']} · nodi {c['nodi'][0]:>3}–{c['nodi'][1]:<3} · "
                  f"a {c['dist_partenza']:5.2f} m dalla partenza · correzione {c['dpos']*100:5.1f} cm "
                  f"{math.degrees(c['dyaw']):+5.2f}° · errore {c['err_prima']*100:.1f} → {c['err_dopo']*100:.1f} cm")
    if math.isfinite(res['mappa_mediana']):
        print(f"  mappa: {res['mappa_celle']} celle occupate · distanza dalle pareti vere mediana "
              f"{res['mappa_mediana']*1000:.0f} mm, p95 {res['mappa_p95']*1000:.0f} mm · "
              f"entro una cella {res['mappa_entro_1cella']*100:.0f}% · oltre 15 cm {res['mappa_oltre_15cm']*100:.1f}%")
    else:
        print('  mappa: assente nella bag (o stanza non caricata)')


COLONNE = ['durata', 'percorso', 'giri', 'n_aggiornamenti', 'corr_mediana', 'corr_p95',
           'n_nodi', 'n_lati', 'n_chiusure', 'n_chiusure_primo_giro', 't_prima_chiusura',
           'giro_prima_chiusura',
           'ekf_pos_fine', 'ekf_pos_rms', 'ekf_pos_max', 'ekf_yaw_fine', 'ekf_ate_rms',
           'slam_pos_fine', 'slam_pos_rms', 'slam_pos_max', 'slam_yaw_fine', 'slam_ate_rms',
           'mappa_celle', 'mappa_mediana', 'mappa_p95', 'mappa_entro_1cella', 'mappa_oltre_15cm']


def riepilogo(tutti, cartella):
    print(f'\n== Riepilogo su {len(tutti)} prove (media ± dev. std) ==')
    for c, f, u in (('slam_pos_fine', 1, 'm'), ('ekf_pos_fine', 1, 'm'), ('slam_pos_rms', 1, 'm'),
                    ('ekf_pos_rms', 1, 'm'), ('slam_ate_rms', 1, 'm'), ('ekf_ate_rms', 1, 'm'),
                    ('slam_yaw_fine', 180 / math.pi, '°'),
                    ('ekf_yaw_fine', 180 / math.pi, '°'), ('n_chiusure', 1, ''),
                    ('t_prima_chiusura', 1, 's'), ('mappa_mediana', 1000, 'mm'),
                    ('mappa_oltre_15cm', 100, '%')):
        a = np.array([r[c] for r in tutti], float) * f
        sd = np.nanstd(a, ddof=1) if np.sum(np.isfinite(a)) > 1 else 0.0
        print(f"  {c:<18} {np.nanmean(a):+9.3f} ± {sd:7.3f} {u}")
    con = sum(1 for r in tutti if math.isfinite(r['n_chiusure']) and r['n_chiusure'] > 0)
    print(f"  prove con almeno una chiusura del loop: {con} su {len(tutti)}")
    out = Path(cartella) / 'riepilogo_slam.csv'
    with open(out, 'w', newline='') as fh:
        wr = csv.writer(fh)
        wr.writerow(['prova'] + COLONNE)
        for r in tutti:
            wr.writerow([r['prova']] + [f'{float(r[c]):.6f}' for c in COLONNE])
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('prove', nargs='+')
    ap.add_argument('--indici-chiusura', type=int, default=10,
                    help='lato di chiusura: nodi distanti più di tanto nella catena del grafo')
    ap.add_argument('--periodo-grafo', type=float, default=5.0,
                    help='periodo di pubblicazione del grafo [s] (= map_update_interval)')
    ap.add_argument('--stanza', default=str(QUI / 'stanza_gazebo.json'))
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--odom-frame', default='odom')
    args = ap.parse_args()

    stanza = carica_stanza(args.stanza) if Path(args.stanza).is_file() else None
    prove = [c for c in args.prove if Path(c).is_dir()]
    if not prove:
        raise SystemExit('nessuna cartella di prova fra gli argomenti')
    tutti = []
    for c in prove:
        try:
            r, chiusure = analizza(c, args, stanza)
        except ProvaNonValida as e:
            print(f'\n(salto {Path(c).name}: {e})')
            continue
        stampa(r, chiusure)
        tutti.append(r)
    if not tutti:
        raise SystemExit('nessuna prova analizzabile')
    if len(tutti) > 1:
        print(f"\nriepilogo salvato in {riepilogo(tutti, Path(prove[0]).resolve().parent)}")


if __name__ == '__main__':
    main()
