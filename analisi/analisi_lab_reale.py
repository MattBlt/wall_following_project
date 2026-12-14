"""Laboratorio (robot reale): giri con SLAM + lap_counter, senza ground truth.

Per ogni bag (cartella con /odom, /imu, /cmd_vel, /wall_info, /tf, /tf_static, /scan, /map,
/laps_completed, registrata sul robot):
  - finestra del giro: dal primo /cmd_vel (lap_counter abilita il controllore) al messaggio
    su /laps_completed;
  - ROTAZIONE accumulata nel giro secondo tre sorgenti: giroscopio (integrale di /imu
    angular_velocity.z), odometria del driver (yaw di /odom) e SLAM (map->odom ∘ odom->base_link);
  - ARRIVO: distanza dalla partenza secondo lo SLAM (quella che usa lap_counter) e secondo il
    dead reckoning con la velocità dell'odometria e lo yaw del giroscopio;
  - VERIFICA SENZA GROUND TRUTH: allineamento ICP fra le scansioni a robot fermo prima della
    partenza e dopo l'arresto. Dà la posa vera dell'arresto rispetto alla partenza, se
    l'allineamento è buono (frazione di punti allineati entro 5 cm, colonna icp_inlier);
  - QUALITÀ DELLO SLAM: salti della posa stimata del robot a ogni aggiornamento di map->odom;
  - WALL FOLLOWING: d_ref, K_d e K_psi ricavati dai comandi (d_ref non è nella bag), distanza
    dalla parete sui tratti dritti;
  - RESA IN ROTAZIONE: giroscopio = k * omega comandata + b (regressione sul giro), e
    giroscopio contro omega dell'odometria;
  - bias del giroscopio a robot fermo (prima della partenza e dopo l'arresto).

Il TF del LiDAR (x = 0.18 m, yaw calibrato) viene letto da /tf_static della bag.

Uso (dalla cartella analisi/):
    env -u PYTHONPATH uv run analisi_lab_reale.py dati/fase6_laboratorio/2026-12-03/giro_slam_01 dati/fase6_laboratorio/2026-12-03/giro_slam_02
Uscite (nella cartella madre della prima bag): analisi_lab.png, riepilogo_lab.csv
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
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

WALLINFO = """std_msgs/Header header
bool wall_detected
float32 distance
float32 angle
uint8 SIDE_LEFT = 0
uint8 SIDE_RIGHT = 1
uint8 side
float32 segment_length
uint16 inlier_count
float32 fit_residual
float32 front_distance
bool ref_valid
float32 ref_distance
float32 ref_angle
bool ref_corner
"""
SALTO = 0.10          # m: salto della posa SLAM da contare
ICP_SOGLIA = 0.05     # m: punto "allineato"
COLORI = {'gyro': '#1b7f8c', 'odom': '#c0392b', 'slam': '#2c3e9e'}


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def leggi(cartella):
    ts = get_typestore(Stores.ROS2_FOXY)
    ts.register(get_types_from_msg(WALLINFO, 'limo_wf_msgs/msg/WallInfo'))
    D = {k: [] for k in ('odom', 'imu', 'cmd', 'wall', 'mo', 'ob', 'scan', 'laps')}
    D['laser'] = (0.18, 0.0, 0.0)
    D['map'] = None
    with AnyReader([Path(cartella)], default_typestore=ts) as r:
        for con, t, raw in r.messages():
            tb = t * 1e-9
            m = r.deserialize(raw, con.msgtype)
            tp = con.topic
            if tp == '/odom':
                p = m.pose.pose
                D['odom'].append((tb, stamp(m.header), p.position.x, p.position.y,
                                  yaw_q(p.orientation), m.twist.twist.linear.x,
                                  m.twist.twist.angular.z))
            elif tp == '/imu':
                D['imu'].append((tb, stamp(m.header), m.angular_velocity.z))
            elif tp == '/cmd_vel':
                D['cmd'].append((tb, m.linear.x, m.angular.z))
            elif tp == '/wall_info':
                D['wall'].append((tb, m.wall_detected, m.ref_valid, m.ref_distance,
                                  m.ref_angle, m.ref_corner, m.front_distance))
            elif tp in ('/tf', '/tf_static'):
                for tr in m.transforms:
                    pc = (tr.header.frame_id, tr.child_frame_id)
                    tt = tr.transform.translation
                    row = (tb, stamp(tr.header), tt.x, tt.y, yaw_q(tr.transform.rotation))
                    if pc == ('map', 'odom'):
                        D['mo'].append(row)
                    elif pc == ('odom', 'base_link'):
                        D['ob'].append(row)
                    elif pc == ('base_link', 'laser_link'):
                        D['laser'] = (tt.x, tt.y, row[4])
            elif tp == '/scan':
                D['scan'].append((tb, m.angle_min, m.angle_increment,
                                  np.asarray(m.ranges, dtype=float)))
            elif tp == '/laps_completed':
                D['laps'].append((tb, m.data))
            elif tp == '/map':
                D['map'] = (m.info.width, m.info.height, m.info.resolution,
                            m.info.origin.position.x, m.info.origin.position.y,
                            np.asarray(m.data, dtype=np.int16).reshape(m.info.height,
                                                                      m.info.width))
    for k in ('odom', 'imu', 'cmd', 'wall', 'mo', 'ob', 'laps'):
        D[k] = np.asarray(D[k], dtype=float)
    return D


def componi(a, b):
    x, y, t = a
    return (x + math.cos(t) * b[0] - math.sin(t) * b[1],
            y + math.sin(t) * b[0] + math.cos(t) * b[1], t + b[2])


def inversa(a):
    x, y, t = a
    return (-math.cos(t) * x - math.sin(t) * y, math.sin(t) * x - math.cos(t) * y, -t)


def posa_slam(D):
    """map->base_link a ogni odom->base_link, con l'ultimo map->odom già pubblicato."""
    mo, ob = D['mo'], D['ob']
    out, j = [], 0
    for r in ob:
        while j + 1 < len(mo) and mo[j + 1, 1] <= r[1]:
            j += 1
        out.append((r[0], *componi(mo[j, 2:5], r[2:5])))
    out = np.asarray(out)
    out[:, 3] = np.unwrap(out[:, 3])
    return out


def salti_slam(D):
    """Spostamento della posa stimata del robot a ogni cambio di map->odom."""
    mo, ob = D['mo'], D['ob']
    salti = []
    for j in range(1, len(mo)):
        k = min(np.searchsorted(ob[:, 1], mo[j, 1]), len(ob) - 1)
        a = componi(mo[j - 1, 2:5], ob[k, 2:5])
        b = componi(mo[j, 2:5], ob[k, 2:5])
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        dy = (b[2] - a[2] + math.pi) % (2 * math.pi) - math.pi
        salti.append((mo[j, 0], d, math.degrees(dy)))
    return np.asarray(salti)


def integra(t, w):
    return np.concatenate([[0.0], np.cumsum(0.5 * (w[1:] + w[:-1]) * np.diff(t))])


def dead_reckoning(D, t0, t1):
    """Velocità dell'odometria, yaw dal giroscopio."""
    o = D['odom'][(D['odom'][:, 0] >= t0) & (D['odom'][:, 0] <= t1)]
    t = o[:, 1]
    th = integra(t, np.interp(t, D['imu'][:, 1], D['imu'][:, 2]))
    dt = np.diff(t)
    x = np.concatenate([[0.0], np.cumsum(o[:-1, 5] * np.cos(th[:-1]) * dt)])
    y = np.concatenate([[0.0], np.cumsum(o[:-1, 5] * np.sin(th[:-1]) * dt)])
    return o[:, 0], x, y, th


# ------------------------------------------------------------------ ICP
def nuvola(D, t0, t1, passo=3):
    lx, ly, lyaw = D['laser']
    c, s = math.cos(lyaw), math.sin(lyaw)
    pts = []
    for tb, amin, inc, r in D['scan']:
        if not (t0 <= tb <= t1):
            continue
        a = amin + inc * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.12) & (r < 8.0)
        xl, yl = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        pts.append(np.c_[lx + c * xl - s * yl, ly + s * xl + c * yl])
    if not pts:
        return None
    return np.vstack(pts)[::passo]


def vicini(A, B, blocco=800):
    d = np.empty(len(B))
    i = np.empty(len(B), dtype=int)
    for k in range(0, len(B), blocco):
        dd = ((B[k:k + blocco, None, :] - A[None, :, :]) ** 2).sum(-1)
        i[k:k + blocco] = dd.argmin(1)
        d[k:k + blocco] = np.sqrt(dd[np.arange(len(dd)), i[k:k + blocco]])
    return d, i


def icp(A, B, init, iters=40):
    """Posa del frame di B nel frame di A che sovrappone le due nuvole."""
    x, y, th = init
    for it in range(iters):
        c, s = math.cos(th), math.sin(th)
        Bt = np.c_[x + c * B[:, 0] - s * B[:, 1], y + s * B[:, 0] + c * B[:, 1]]
        d, i = vicini(A, Bt)
        soglia = max(ICP_SOGLIA, np.percentile(d, 80 if it > 10 else 90))
        m = d < soglia
        P, Q = Bt[m], A[i[m]]
        mp, mq = P.mean(0), Q.mean(0)
        U, _, Vt = np.linalg.svd((P - mp).T @ (Q - mq))
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[1] *= -1
            R = Vt.T @ U.T
        tv = mq - R @ mp
        x, y = tv[0] + R[0, 0] * x + R[0, 1] * y, tv[1] + R[1, 0] * x + R[1, 1] * y
        th += math.atan2(R[1, 0], R[0, 0])
    c, s = math.cos(th), math.sin(th)
    d, _ = vicini(A, np.c_[x + c * B[:, 0] - s * B[:, 1], y + s * B[:, 0] + c * B[:, 1]])
    return (x, y, th), float(np.mean(d < ICP_SOGLIA))


def icp_globale(A, B, guess=None):
    """Più partenze; vince la soluzione con più punti allineati."""
    inits = [(dx, dy, math.radians(dt)) for dx in (-1.5, -0.75, 0, 0.75, 1.5)
             for dy in (-1.5, -0.75, 0, 0.75, 1.5) for dt in range(-45, 46, 15)]
    if guess is not None:
        inits.insert(0, guess)
    best = None
    for g in inits:
        T, inl = icp(A[::2], B[::2], g, iters=15)
        if best is None or inl > best[1]:
            best = (T, inl)
    return icp(A, B, best[0], iters=40)


# ------------------------------------------------------------------ analisi di un giro
def analizza(cartella):
    D = leggi(cartella)
    if len(D['laps']) == 0 or len(D['cmd']) == 0:
        raise SystemExit(f'{cartella}: manca /laps_completed o /cmd_vel')
    t_on, t_lap = D['cmd'][0, 0], D['laps'][0, 0]
    t_bag0, t_bag1 = D['odom'][0, 0], D['odom'][-1, 0]
    R = {'prova': Path(cartella).name, 'durata_giro_s': t_lap - t_on}

    # rotazione accumulata
    imu = D['imu'][(D['imu'][:, 0] >= t_on) & (D['imu'][:, 0] <= t_lap)]
    o = D['odom'][(D['odom'][:, 0] >= t_on) & (D['odom'][:, 0] <= t_lap)]
    P = posa_slam(D)
    Pm = P[(P[:, 0] >= t_on) & (P[:, 0] <= t_lap)]
    R['rot_gyro_deg'] = math.degrees(integra(imu[:, 1], imu[:, 2])[-1])
    R['rot_odom_deg'] = math.degrees(np.unwrap(o[:, 4])[-1] - np.unwrap(o[:, 4])[0])
    R['rot_slam_deg'] = math.degrees(Pm[-1, 3] - Pm[0, 3])

    # arrivo
    R['arrivo_slam_m'] = math.hypot(Pm[-1, 1] - Pm[0, 1], Pm[-1, 2] - Pm[0, 2])
    _, x, y, _ = dead_reckoning(D, t_on, t_lap)
    R['arrivo_dr_m'] = math.hypot(x[-1], y[-1])
    R['percorso_odom_m'] = float(np.hypot(np.diff(x), np.diff(y)).sum())
    R['percorso_slam_m'] = float(np.hypot(np.diff(Pm[:, 1]), np.diff(Pm[:, 2])).sum())

    # verifica con le scansioni a robot fermo
    A = nuvola(D, t_bag0, t_on - 0.3)
    B = nuvola(D, t_lap + 1.0, t_bag1)
    R['_nuvole'] = (A, B)
    if A is not None and B is not None and len(A) > 200 and len(B) > 200:
        (tx, ty, tth), inl = icp_globale(A, B)
        R.update(icp_arrivo_m=math.hypot(tx, ty), icp_x_m=tx, icp_y_m=ty,
                 icp_dyaw_deg=math.degrees(tth), icp_inlier=inl)
    else:
        R.update(icp_arrivo_m=float('nan'), icp_x_m=float('nan'), icp_y_m=float('nan'),
                 icp_dyaw_deg=float('nan'), icp_inlier=float('nan'))

    # salti dello SLAM nel giro
    S = salti_slam(D)
    S = S[(S[:, 0] >= t_on) & (S[:, 0] <= t_lap)]
    R['slam_salti_oltre_10cm'] = int((S[:, 1] > SALTO).sum())
    R['slam_salto_max_m'] = float(S[:, 1].max())
    R['slam_salto_max_deg'] = float(np.abs(S[:, 2]).max())

    # wall following: d_ref e guadagni dai comandi
    w = D['wall']
    m = ((w[:, 0] > t_on + 1) & (w[:, 0] < t_lap) & (w[:, 2] == 1) & (w[:, 5] == 0)
         & (w[:, 6] > 1.2) & (np.abs(w[:, 4]) < 0.3))
    ws = w[m]
    c = D['cmd']
    idx = np.clip(np.searchsorted(c[:, 0], ws[:, 0]), 0, len(c) - 1)
    sol = np.linalg.lstsq(np.c_[ws[:, 3], ws[:, 4], np.ones(len(ws))], c[idx, 2], rcond=None)[0]
    R['k_d_stimato'], R['k_psi_stimato'] = sol[0], sol[1]
    R['d_ref_stimato_m'] = -sol[2] / sol[0]
    dritti = m & (np.abs(w[:, 4]) < 0.10) & (w[:, 6] > 1.0)
    R['frazione_dritti'] = float(dritti[(w[:, 0] > t_on) & (w[:, 0] < t_lap)].mean())
    R['dist_dritti_mediana_m'] = float(np.median(w[dritti, 3]))
    R['parete_rilevata'] = float(w[(w[:, 0] > t_on) & (w[:, 0] < t_lap), 1].mean())

    # resa in rotazione (ritardo comando -> giroscopio 0.1 s)
    cc = c[(c[:, 0] > t_on) & (c[:, 0] < t_lap)]
    g = np.interp(cc[:, 0] + 0.1, D['imu'][:, 0], D['imu'][:, 2])
    k, b = np.linalg.lstsq(np.c_[cc[:, 2], np.ones(len(cc))], g, rcond=None)[0]
    R['resa_rotazione'], R['omega_spontanea_rad_s'] = k, b
    g = np.interp(o[:, 1], D['imu'][:, 1], D['imu'][:, 2])
    k2, b2 = np.linalg.lstsq(np.c_[o[:, 6], np.ones(len(o))], g, rcond=None)[0]
    R['gyro_su_odom_k'], R['gyro_su_odom_b_rad_s'] = k2, b2

    # bias del giroscopio da fermo
    fermo = (D['imu'][:, 0] < t_on - 0.3) | (D['imu'][:, 0] > t_lap + 1.0)
    R['bias_gyro_rad_s'] = float(D['imu'][fermo, 2].mean())
    R['bias_gyro_durata_s'] = float(fermo.sum() * np.median(np.diff(D['imu'][:, 1])))
    R['v_media_m_s'] = float(o[o[:, 5] > 0.05, 5].mean())

    R['_D'], R['_P'], R['_t'] = D, P, (t_on, t_lap)
    return R


# ------------------------------------------------------------------ grafici
def grafici(risultati, uscita):
    n = len(risultati)
    fig, ax = plt.subplots(n, 3, figsize=(17, 5.6 * n), squeeze=False,
                           gridspec_kw={'width_ratios': [1.25, 1, 1]})
    for r, row in zip(risultati, ax):
        D, P, (t_on, t_lap) = r['_D'], r['_P'], r['_t']
        # mappa e traiettorie
        a = row[0]
        if D['map'] is not None:
            W, H, res, ox, oy, g = D['map']
            img = np.full(g.shape, 0.85)
            img[g == 0] = 1.0
            img[g > 65] = 0.0
            a.imshow(img, cmap='gray', origin='lower', vmin=0, vmax=1,
                     extent=[ox, ox + W * res, oy, oy + H * res])
        m = (P[:, 0] >= t_on) & (P[:, 0] <= t_lap)
        s = P[np.argmax(m)]
        a.plot(P[m, 1], P[m, 2], color=COLORI['slam'], lw=1.2, label='SLAM')
        _, x, y, _ = dead_reckoning(D, t_on, t_lap)
        X = s[1] + math.cos(s[3]) * x - math.sin(s[3]) * y
        Y = s[2] + math.sin(s[3]) * x + math.cos(s[3]) * y
        a.plot(X, Y, color=COLORI['gyro'], lw=1.2, label='odom (v) + giroscopio')
        a.plot(s[1], s[2], 'ko', ms=8, label='partenza')
        e = P[m][-1]
        a.plot(e[1], e[2], 's', color=COLORI['slam'], ms=7, label='arresto secondo lo SLAM')
        if not math.isnan(r['icp_x_m']):
            ex = s[1] + math.cos(s[3]) * r['icp_x_m'] - math.sin(s[3]) * r['icp_y_m']
            ey = s[2] + math.sin(s[3]) * r['icp_x_m'] + math.cos(s[3]) * r['icp_y_m']
            a.plot(ex, ey, 'D', color='#e67e22', ms=7,
                   label=f"arresto da ICP (allineati {r['icp_inlier']:.0%})")
        S = salti_slam(D)
        for tb, d, _ in S[(S[:, 0] >= t_on) & (S[:, 0] <= t_lap) & (S[:, 1] > 0.3)]:
            k = np.searchsorted(P[:, 0], tb)
            a.plot(P[k, 1], P[k, 2], '*', color='#8e44ad', ms=10)
        a.plot([], [], '*', color='#8e44ad', label='salto della posa SLAM > 0.3 m')
        a.set_aspect('equal')
        a.set_title(f"{r['prova']}: mappa a fine bag e traiettorie")
        a.legend(fontsize=7, loc='lower left')
        xs = np.r_[P[m, 1], X]
        ys = np.r_[P[m, 2], Y]
        a.set_xlim(xs.min() - 1.5, xs.max() + 1.5)
        a.set_ylim(ys.min() - 1.5, ys.max() + 1.5)

        # rotazione accumulata
        a = row[1]
        imu = D['imu'][(D['imu'][:, 0] >= t_on) & (D['imu'][:, 0] <= t_lap)]
        o = D['odom'][(D['odom'][:, 0] >= t_on) & (D['odom'][:, 0] <= t_lap)]
        a.plot(imu[:, 0] - t_on, np.degrees(integra(imu[:, 1], imu[:, 2])),
               color=COLORI['gyro'], label=f"giroscopio ({r['rot_gyro_deg']:.0f}°)")
        a.plot(o[:, 0] - t_on, np.degrees(np.unwrap(o[:, 4]) - np.unwrap(o[:, 4])[0]),
               color=COLORI['odom'], label=f"odometria del driver ({r['rot_odom_deg']:.0f}°)")
        a.plot(P[m, 0] - t_on, np.degrees(P[m, 3] - P[m, 3][0]), color=COLORI['slam'],
               label=f"SLAM ({r['rot_slam_deg']:.0f}°)")
        a.axhline(-360, color='k', lw=0.6, ls=':')
        a.set_xlabel('tempo dalla partenza [s]')
        a.set_ylabel('rotazione accumulata [°]')
        a.set_title('rotazione nel giro')
        a.legend(fontsize=8)
        a.grid(alpha=0.3)

        # distanza dalla parete
        a = row[2]
        w = D['wall'][(D['wall'][:, 0] >= t_on) & (D['wall'][:, 0] <= t_lap)]
        ok = w[:, 2] == 1
        a.plot(w[ok, 0] - t_on, w[ok, 3], '.', ms=2, color='#555', label='ref_distance')
        sp = ok & (w[:, 5] == 1)
        a.plot(w[sp, 0] - t_on, w[sp, 3], '.', ms=2, color='#e67e22', label='riferimento = spigolo')
        a.axhline(r['d_ref_stimato_m'], color=COLORI['slam'], lw=1,
                  label=f"d_ref stimato {r['d_ref_stimato_m']:.2f} m")
        a.set_ylim(0, 1.2)
        a.set_xlabel('tempo dalla partenza [s]')
        a.set_ylabel('distanza [m]')
        a.set_title(f"wall following, v media {r['v_media_m_s']:.2f} m/s")
        a.legend(fontsize=8, markerscale=4)
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(uscita, dpi=110)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag', nargs='+')
    args = ap.parse_args()
    ris = [analizza(b) for b in args.bag]

    # catena: se una bag riparte dove finisce la precedente, ICP fra le partenze dà la
    # posa dell'arresto della prima per una seconda strada (utile se l'ICP diretto è debole)
    for prec, succ in zip(ris, ris[1:]):
        A = prec['_nuvole'][0]
        B = succ['_nuvole'][1]
        if A is None or B is None or math.isnan(succ['icp_x_m']):
            continue
        T13, inl13 = icp_globale(A, B)
        T23 = (succ['icp_x_m'], succ['icp_y_m'], math.radians(succ['icp_dyaw_deg']))
        T12 = componi(T13, inversa(T23))
        q = min(inl13, succ['icp_inlier'])
        print(f"{prec['prova']}: arresto ricostruito passando per la fine di {succ['prova']}: "
              f"{math.hypot(T12[0], T12[1]):.2f} m (x {T12[0]:+.2f}, y {T12[1]:+.2f}), "
              f"dyaw {math.degrees(T12[2]):+.1f}° (allineamenti {inl13:.0%} e "
              f"{succ['icp_inlier']:.0%}); diretto: {prec['icp_arrivo_m']:.2f} m "
              f"({prec['icp_inlier']:.0%})")
        if q > prec['icp_inlier']:
            prec.update(icp_arrivo_m=math.hypot(T12[0], T12[1]), icp_x_m=T12[0],
                        icp_y_m=T12[1], icp_dyaw_deg=math.degrees(T12[2]), icp_inlier=q)
            prec['icp_via'] = f"catena con {succ['prova']}"

    cartella = Path(args.bag[0]).resolve().parent
    grafici(ris, cartella / 'analisi_lab.png')
    campi = [k for k in ris[0] if not k.startswith('_')]
    campi += [k for r in ris for k in r if not k.startswith('_') and k not in campi]
    with open(cartella / 'riepilogo_lab.csv', 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=campi)
        wr.writeheader()
        for r in ris:
            wr.writerow({k: (f'{v:.4f}' if isinstance(v, float) else v)
                         for k, v in r.items() if not k.startswith('_')})
    for r in ris:
        print(f"\n== {r['prova']}  (giro {r['durata_giro_s']:.1f} s, v media {r['v_media_m_s']:.2f} m/s)")
        for k in campi:
            if k in r and k != 'prova':
                v = r[k]
                print(f'  {k:24s} {v:.4f}' if isinstance(v, float) else f'  {k:24s} {v}')
    print(f'\nscritti {cartella / "analisi_lab.png"} e {cartella / "riepilogo_lab.csv"}')


if __name__ == '__main__':
    main()
