"""Homing: ritorno alla posa di partenza — calcolo puro, nessun import di rclpy.

Tre parti, in quest'ordine:

1. FRENATA: il robot si ferma (con il wall following spento). Il piano parte da fermo,
   perché la previsione della manovra assume velocità iniziale nulla.

2. PERCORSO sulla mappa dello SLAM (pianificatore.py): Dijkstra per il punto di controllo P
   lontano dalle pareti, fino a una posa di aggancio a 0.5-0.9 m dalla partenza, scelta in
   modo che la manovra finale (simulata in anticipo) sia libera. Il percorso si segue con un
   inseguitore pure pursuit su P: curvatura kappa = 2 sin(a) / L verso il punto del
   percorso a distanza L più avanti; se il punto è oltre 60° si ruota prima sul posto.
   Arrivati, rotazione sul posto (attorno a P, che non si sposta) all'orientamento della
   posa di aggancio.

3. AGGANCIO con la legge di Aicardi, Casalino, Balestrino, Bicchi, "Closed loop smooth
   steering of unicycle-like vehicles", IEEE CDC 1994. Due strategie (parametro strategia):
     'rotazione' (default): la legge con h = 0 porta solo la POSIZIONE di P sulla partenza,
        arrivando in avanti da qualunque direzione; poi rotazione sul posto attorno a P (che
        non sposta P) fino all'orientamento iniziale. Proposta di Mattia (10/12): con la
        partenza in un angolo, con la parete alle spalle, l'arrivo lungo l'asse della posa
        finale imposto da h > 0 si può fare solo in retromarcia;
     'aicardi': la legge completa, posizione e orientamento insieme in una manovra. Coordinate polari rispetto al frame
   obiettivo: e distanza, theta direzione del vettore robot -> obiettivo misurata
   dall'orientamento finale voluto, alpha angolo fra l'asse del robot e quel vettore.

       e' = -u cos(alpha)      alpha' = -w + u sin(alpha) / e      theta' = u sin(alpha) / e

   Con V = 1/2 lambda e^2 + 1/2 (alpha^2 + h theta^2):

       u = gamma cos(alpha) e
       w = k alpha + gamma cos(alpha) sin(alpha)/alpha (alpha + h theta)
       V' = -gamma lambda cos^2(alpha) e^2 - k alpha^2 <= 0

   Con h > 1 e 2 gamma < k < (h + 1) gamma la curvatura w/u tende a zero: si arriva dritti e
   allineati. La legge vale per un uniciclo; il LIMO (a slittamento) lo è solo nel punto P
   = base_link + R(th)(icr_x, 0), senza velocità laterale: tutto si calcola su P. Sul
   banco, guidando base_link, la manovra non converge.

In più rispetto all'articolo:
  - saturazione a curvatura costante (u e w scalati insieme), velocità minima, limiti di
    accelerazione su tutti i comandi;
  - retromarcia: la stessa legge sul veicolo "girato" (verso = -1) fa arrivare all'indietro.
    Si usa solo se in avanti non c'è aggancio libero, e solo da 0.5 m: la partenza della
    stanza di Gazebo è in un angolo con la parete alle spalle, e in avanti ci si arriverebbe
    solo venendo dalla parete;
  - durante l'aggancio la manovra residua si ri-simula ogni ricontrollo secondi: se non è
    più libera si frena e si ripianifica (al massimo max_ripiani volte);
  - arrivo: la legge si usa solo finché P è a più di e_fine dalla partenza. Vicino
    all'obiettivo theta (la direzione del vettore robot -> obiettivo) non è più definita:
    con e di 1-2 cm un centimetro di rumore della posa la fa saltare di decine di gradi e w
    satura (in Gazebo il robot ha girato su se stesso per 20 s). Sotto e_fine: correzione
    ruota-trasla-ruota attorno a P (ruotare attorno a P non sposta P, quindi la correzione
    è esatta): si gira verso la partenza (in avanti o all'indietro, il verso più vicino),
    si trasla fino a lei, si gira all'orientamento finale; dopo l'assestamento, se serve,
    si ripete (al massimo max_correzioni). Rotazioni sul posto lente (w_rot_max): veloci
    disturbano SLAM ed EKF;
  - sicurezza: con un ostacolo davanti più vicino di stop_front non si avanza;
  - ICP finale (13/12/2026): arrivato sulla partenza secondo lo SLAM, il robot si ferma e
    allinea la scansione attuale a quella presa alla partenza (icp_scan.py). Ne esce la posa
    vera rispetto alla partenza, senza la mappa: lungo le pareti lunghe lo scan matching dello
    SLAM scivola e la mappa nasce spostata di 10-20 cm (prove del 12/12: errore vero 15 cm,
    secondo lo SLAM 1 cm). Se l'errore misurato supera le tolleranze, l'obiettivo diventa la
    partenza misurata e si fa la correzione fine ruota-trasla-ruota; poi un nuovo ICP verifica
    (al massimo max_icp misure). Se l'ICP non è affidabile resta il risultato dello SLAM.
    Dopo l'ICP la correzione si fa nel frame dell'odometria (EKF), non della mappa: durante le
    rotazioni lo SLAM aggiorna map -> odom e la posa salterebbe della stessa quantità che l'ICP
    ha appena misurato (prove del 13/12: dopo la prima correzione restavano 6 cm). E niente
    controllo sulla mappa né pianificazione: la mappa è proprio ciò che sbaglia (la partenza
    vera vi risulta addosso alla parete disegnata; prove del 13/12: 8 homing su 10 falliti con
    "nessuna posa di aggancio libera"), mentre la partenza vera è libera per costruzione.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from limo_wf.pianificatore import PianoParams, pianifica

(IDLE, FRENATA, PERCORSO, ORIENTA, AICARDI, ALLINEA, TRASLA, ROTAZIONE, ASSESTA, ICP, FATTO,
 FALLITO) = ('idle', 'frenata', 'percorso', 'orienta', 'aicardi', 'allinea', 'trasla',
             'rotazione_finale', 'assesta', 'icp', 'fatto', 'fallito')
ATTIVI = (FRENATA, PERCORSO, ORIENTA, AICARDI, ALLINEA, TRASLA, ROTAZIONE, ASSESTA, ICP)


@dataclass
class HomingParams:
    icr_x: float = 0.0            # [m] punto di controllo davanti a base_link
    # legge di Aicardi
    gamma: float = 1.0            # [1/s] guadagno sulla distanza
    k: float = 4.0                # [1/s] guadagno su alpha
    h: float = 4.0                # peso di theta (h > 1; 2g < k < (h+1)g: arrivo dritto)
    v_max: float = 0.20           # [m/s] nell'aggancio
    w_max: float = 1.0            # [rad/s]
    v_min: float = 0.02           # [m/s] sotto il robot non si muove
    pos_tol: float = 0.02         # [m]
    yaw_tol_deg: float = 2.0      # [deg]
    e_fine: float = 0.08          # [m] sotto, niente Aicardi: ruota-trasla-ruota
    k_rot: float = 1.5            # [1/s] rotazioni sul posto
    w_rot_max: float = 0.4        # [rad/s] rotazioni sul posto
    w_min: float = 0.15           # [rad/s] rotazione minima sul posto (attrito)
    v_trasla: float = 0.06        # [m/s] traslazione fine
    k_trasla: float = 1.0         # [1/s]
    lag: float = 0.0              # [s] ritardo dell'attuatore: anticipo dello stop in rotazione
    settle: float = 0.5           # [s] fermo prima di rimisurare
    stop_front: float = 0.25      # [m] da base_link: il muso è a 0.16 m, quindi ~9 cm di spazio
    timeout: float = 240.0        # [s] tutta la manovra
    # percorso
    v_percorso: float = 0.25      # [m/s]
    lookahead: float = 0.35       # [m] pure pursuit
    ang_ruota_deg: float = 60.0   # [deg] oltre, si ruota sul posto prima di avanzare
    a_frenata: float = 0.3        # [m/s^2] rallentamento verso la fine del percorso
    toll_percorso: float = 0.05   # [m] fine del percorso
    toll_orienta_deg: float = 3.0
    # comandi
    a_max: float = 0.5            # [m/s^2]
    dw_max: float = 2.0           # [rad/s^2]
    t_frenata: float = 1.0        # [s]
    ricontrollo: float = 0.5      # [s] fra due ricontrolli della manovra
    t_blocco: float = 3.0         # [s] fermo davanti a un ostacolo, poi si ripianifica
    max_ripiani: int = 3
    max_correzioni: int = 5
    strategia: str = 'rotazione'  # 'rotazione': h = 0 e rotazione finale; 'aicardi': posa completa
    retromarcia: bool = False     # manovre in retromarcia (dagli ultimi 0.5 m). Spenta: in
                                  # retromarcia il LIMO ruota attorno a base_link (x_ICR ~ 0,
                                  # bag prova_homing_04), non al centro di rotazione usato per
                                  # stima e controllo (+0.098 m): l'EKF sbagliava di ~20 cm
    # verifica dell'ingombro lungo la manovra prevista
    lunghezza: float = 0.32       # [m]
    larghezza: float = 0.22       # [m]
    margine: float = 0.04         # [m] in più per lato, per scegliere la manovra
    margine_ricontrollo: float = 0.015  # [m] durante la manovra (isteresi: il rumore della
                                  #     posa non deve far ripianificare a ogni ricontrollo)
    t_previsione: float = 40.0    # [s]
    # ICP finale sulla scansione di partenza
    icp: bool = True
    max_icp: int = 3              # misure ICP al più (la prima misura, le altre verificano)
    t_icp: float = 0.4            # [s] dopo l'assestamento, perché arrivi una scansione da fermo
    piano: PianoParams = field(default_factory=PianoParams)


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def aicardi(px, py, ph, goal, gamma, k, h):
    """Legge di Aicardi et al. per il punto (px, py) con orientamento ph verso goal
    (gx, gy, gth). Restituisce u, w, e, alpha, theta."""
    gx, gy, gth = goal
    dx, dy = gx - px, gy - py
    e = math.hypot(dx, dy)
    theta = wrap(math.atan2(dy, dx) - gth)
    alpha = wrap(theta - wrap(ph - gth))
    u = gamma * math.cos(alpha) * e
    sinc = 1.0 if abs(alpha) < 1e-6 else math.sin(alpha) / alpha
    w = k * alpha + gamma * math.cos(alpha) * sinc * (alpha + h * theta)
    return u, w, e, alpha, theta


def comando(px, py, ph, goal, p: 'HomingParams', verso=1):
    """Legge di Aicardi con le saturazioni usate sul robot: (u, w, e).
    verso = -1: manovra in retromarcia. Si applica la stessa legge al veicolo "girato"
    (orientamento ph + pi, obiettivo gth + pi) e si inverte u: il robot arriva
    sull'obiettivo all'indietro, dritto e con l'orientamento giusto, senza girarsi."""
    h = 0.0 if p.strategia == 'rotazione' else p.h
    if verso < 0:
        u, w, e, _, _ = aicardi(px, py, ph + math.pi, (goal[0], goal[1], goal[2] + math.pi),
                                p.gamma, p.k, h)
        u = -u
    else:
        u, w, e, _, _ = aicardi(px, py, ph, goal, p.gamma, p.k, h)
    s = max(1.0, abs(u) / p.v_max, abs(w) / p.w_max)       # saturazione a curvatura costante
    u, w = u / s, w / s
    if 0.0 < abs(u) < p.v_min:                                # sotto il minimo: si scala in su
        s = min(p.v_min / abs(u), p.w_max / max(abs(w), 1e-9))
        u, w = u * s, w * s
    return u, w, e


def prevedi(pose, goal, p: 'HomingParams', verso=1, dt=0.1):
    """Simula in avanti la manovra (uniciclo ideale nel punto P). pose e goal: posa di
    base_link. Restituisce le pose di base_link lungo il percorso, array (n, 3), e la
    lunghezza del percorso di P (inf se non converge entro t_previsione)."""
    c = p.icr_x
    px, py, ph = pose[0] + c * math.cos(pose[2]), pose[1] + c * math.sin(pose[2]), pose[2]
    gp = (goal[0] + c * math.cos(goal[2]), goal[1] + c * math.sin(goal[2]), goal[2])
    out, L = [], 0.0
    for _ in range(int(p.t_previsione / dt)):
        out.append((px - c * math.cos(ph), py - c * math.sin(ph), ph))
        u, w, e = comando(px, py, ph, gp, p, verso)
        if e <= p.pos_tol:
            break
        px += u * math.cos(ph) * dt
        py += u * math.sin(ph) * dt
        ph += w * dt
        L += abs(u) * dt
    else:
        L = math.inf
    return np.array(out), L


def percorso_libero(grid, info, pose, p: 'HomingParams', soglia=65, margine=None):
    """True se l'ingombro del robot (rettangolo lunghezza x larghezza attorno a base_link,
    più `margine` per lato) lungo le pose (n, 3) tocca solo celle libere o sconosciute.
    grid: array (righe, colonne) di int8 come nav_msgs/OccupancyGrid; info: (risoluzione,
    x0, y0) dell'origine della mappa (senza rotazione, come la pubblica slam_toolbox)."""
    res, x0, y0 = info
    m = p.margine if margine is None else margine
    hl, hw = p.lunghezza / 2 + m, p.larghezza / 2 + m
    passo = res / 2
    bx = np.arange(-hl, hl + passo / 2, passo)
    by = np.arange(-hw, hw + passo / 2, passo)
    # solo il bordo del rettangolo: l'interno è coperto dal bordo delle pose vicine
    bordo = np.vstack([np.c_[bx, np.full_like(bx, -hw)], np.c_[bx, np.full_like(bx, hw)],
                       np.c_[np.full_like(by, -hl), by], np.c_[np.full_like(by, hl), by]])
    pose = np.asarray(pose)[:: max(1, int(len(pose) / 400))]
    cs, sn = np.cos(pose[:, 2])[:, None], np.sin(pose[:, 2])[:, None]
    X = pose[:, 0][:, None] + cs * bordo[:, 0] - sn * bordo[:, 1]
    Y = pose[:, 1][:, None] + sn * bordo[:, 0] + cs * bordo[:, 1]
    c = np.floor((X - x0) / res).astype(int)
    r = np.floor((Y - y0) / res).astype(int)
    dentro = (r >= 0) & (r < grid.shape[0]) & (c >= 0) & (c < grid.shape[1])
    return not np.any(grid[r[dentro], c[dentro]] >= soglia)




def proietta(punti, x, y, i0=0):
    """Proiezione di (x, y) sulla spezzata dal segmento i0 in poi: (indice, ascissa s)."""
    best, i_best, s_acc = math.inf, i0, 0.0
    cum = [0.0]
    for a, b in zip(punti, punti[1:]):
        cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    for i in range(i0, len(punti) - 1):
        (ax, ay), (bx, by) = punti[i], punti[i + 1]
        L = cum[i + 1] - cum[i]
        t = 0.0 if L < 1e-9 else max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / L ** 2))
        d = math.hypot(ax + t * (bx - ax) - x, ay + t * (by - ay) - y)
        if d < best:
            best, i_best, s_acc = d, i, cum[i] + t * L
    return i_best, s_acc, cum


def punto_a(punti, cum, s):
    s = max(0.0, min(cum[-1], s))
    for i in range(len(punti) - 1):
        if s <= cum[i + 1] or i == len(punti) - 2:
            L = cum[i + 1] - cum[i]
            t = 0.0 if L < 1e-9 else (s - cum[i]) / L
            (ax, ay), (bx, by) = punti[i], punti[i + 1]
            return ax + t * (bx - ax), ay + t * (by - ay)
    return punti[-1]


class Homing:
    """start(goal), poi a ogni ciclo update(pose, dt, front, mappa_fn, verifica) -> (v, w).

    pose e goal: pose di base_link (x, y, th) nel frame della mappa.
    front: distanza [m] da base_link del primo ostacolo davanti, nel corridoio largo quanto il
    robot (più qualche cm): la calcola il nodo dalla scansione.
    mappa_fn(): pianificatore.Mappa con la mappa più recente, o None se non c'è.
    verifica(pose_prev, margine=None) -> bool: ingombro del robot libero lungo le pose (n, 3)
    con il margine dato (None: quello dei parametri); verifica None: tutto libero.
    Il nodo comanda (v, w) finché active; eventi contiene i messaggi da scrivere nel log."""

    def __init__(self, params: HomingParams):
        self.p = params
        self.state = IDLE
        self.goal = None
        self.piano = None
        self.verso = 1
        self.t = self.t_state = 0.0
        self.last = None
        self.eventi = []
        self._reset()

    def _reset(self):
        self.v_out = self.w_out = 0.0
        self.correzioni = self.ripiani = 0
        self.t_check = -math.inf
        self.t_bloccato = 0.0
        self.i_seg = 0
        self.dir_fine = 0.0
        self.segno_fine = 1.0
        self.n_icp = 0
        self.icp_ultimo = None        # (errore di P [m], errore di yaw [rad]) dall'ultimo ICP
        self.dopo_icp = False         # da qui obiettivo e posa sono nel frame dell'odometria
        self.pose_odom = None

    # ------------------------------------------------------------ geometria
    def punto(self, x, y, th):
        return x + self.p.icr_x * math.cos(th), y + self.p.icr_x * math.sin(th)

    def goal_p(self):
        gx, gy = self.punto(*self.goal)
        return gx, gy, self.goal[2]

    def errori(self, pose):
        gx, gy, gth = self.goal_p()
        px, py = self.punto(*pose)
        return math.hypot(gx - px, gy - py), wrap(gth - pose[2])

    @property
    def active(self) -> bool:
        return self.state in ATTIVI

    def scegli_verso(self, pose, verifica=None):
        """Verso con la manovra (libera) più corta; None se nessuna è libera."""
        migliore, L_min = None, math.inf
        for verso in ((1, -1) if self.p.retromarcia else (1,)):
            pr, L = prevedi(pose, self.goal, self.p, verso)
            if L < L_min and (verifica is None or verifica(pr)):
                migliore, L_min = verso, L
        return migliore

    # ------------------------------------------------------------ comandi
    def start(self, goal):
        self.goal = tuple(goal)
        self.goal_slam = tuple(goal)
        self.t = 0.0
        self.last = None
        self.piano = None
        self._reset()
        self._set(FRENATA)

    def stop(self):
        self.state = IDLE

    def _set(self, s):
        self.state = s
        self.t_state = 0.0

    def _fallisci(self, motivo):
        self.eventi.append(f'homing fallito: {motivo}')
        self._set(FALLITO)

    def _limita(self, v, w, dt):
        p = self.p
        dv, dw = p.a_max * dt, p.dw_max * dt
        self.v_out += max(-dv, min(dv, v - self.v_out))
        self.w_out += max(-dw, min(dw, w - self.w_out))
        return self.v_out, self.w_out

    def _ripianifica(self, motivo):
        self.ripiani += 1
        if self.ripiani > self.p.max_ripiani:
            self._fallisci(f'{motivo}, troppe ripianificazioni')
        else:
            self.eventi.append(f'{motivo}: si frena e si ripianifica ({self.ripiani}/{self.p.max_ripiani})')
            self.t_bloccato = 0.0
            self._set(FRENATA)

    def update(self, pose, dt, front=math.inf, mappa_fn=None, verifica=None, icp_fn=None,
               pose_odom=None):
        """pose_odom: posa di base_link nel frame dell'odometria (EKF), usata dopo l'ICP."""
        if not self.active:
            return 0.0, 0.0
        self.pose_odom = pose_odom
        if self.dopo_icp and pose_odom is not None:
            pose = pose_odom
        self.t += dt
        self.t_state += dt
        e, e_yaw = self.errori(pose)
        self.last = (e, e_yaw)
        if self.t > self.p.timeout:
            self._fallisci(f'tempo scaduto ({self.p.timeout:.0f} s)')
            return self._limita(0.0, 0.0, dt)
        self.icp_fn = icp_fn
        v, w = self._passo(pose, dt, front, mappa_fn, verifica, e, e_yaw)
        if not self.active:
            self.v_out = self.w_out = 0.0
            return 0.0, 0.0
        return self._limita(v, w, dt)

    def _ruota(self, err):
        p = self.p
        w = p.k_rot * err
        return math.copysign(max(p.w_min, min(p.w_rot_max, abs(w))), err)

    def _ruota_verso(self, err, toll):
        """Rotazione sul posto con stop anticipato del ritardo (solo quando gira già davvero).
        Restituisce (w, finito)."""
        w = self._ruota(err)
        anticipo = abs(w) * self.p.lag if self.t_state > self.p.settle + self.p.lag else 0.0
        if abs(err) <= max(toll, anticipo):
            return 0.0, True
        return w, False

    def _vai_fine(self, pose):
        """Prossimo passo della correzione fine: trasla se P è lontano, altrimenti ruota."""
        e, _ = self.errori(pose)
        if e > self.p.pos_tol:
            gx, gy, _ = self.goal_p()
            px, py = self.punto(*pose)
            c, s = math.cos(pose[2]), math.sin(pose[2])
            lungo, lato = (gx - px) * c + (gy - py) * s, -(gx - px) * s + (gy - py) * c
            if abs(lato) <= self.p.pos_tol / 2:
                # errore quasi tutto lungo l'asse: si trasla e basta, senza ruotare verso un
                # obiettivo a pochi cm (la sua direzione, col rumore, è casuale)
                self.segno_fine = 1.0 if lungo >= 0 else -1.0
                self._set(TRASLA)
                return
            d = math.atan2(gy - py, gx - px)
            # verso più vicino: avanti se la partenza è davanti, indietro se è dietro
            self.dir_fine = d if abs(wrap(d - pose[2])) <= math.pi / 2 else wrap(d + math.pi)
            self.segno_fine = 1.0 if abs(wrap(d - pose[2])) <= math.pi / 2 else -1.0
            self._set(ALLINEA)
        else:
            self._set(ROTAZIONE)

    def _arrivato(self):
        """Arrivo secondo lo SLAM: ICP di verifica se c'è e se restano misure, se no fatto."""
        if self.p.icp and getattr(self, 'icp_fn', None) is not None and self.n_icp < self.p.max_icp:
            self._set(ICP)
        else:
            self._set(FATTO)

    def _misura_icp(self, pose):
        """Una misura ICP. Se vale, l'obiettivo diventa la partenza misurata e si corregge."""
        p = self.p
        self.n_icp += 1
        r = self.icp_fn()
        if r is None or not r.valido:
            motivo = 'nessuna scansione' if r is None else r.motivo
            self.eventi.append(f'ICP {self.n_icp}: non affidabile ({motivo}), resta la posa dello SLAM')
            self._set(FATTO)
            return
        T = r.T                       # posa attuale di base_link nel frame della partenza
        c = p.icr_x
        # P attuale nel frame della partenza contro P della partenza, (c, 0)
        pxr = T[0] + c * math.cos(T[2]) - c
        pyr = T[1] + c * math.sin(T[2])
        e_p, e_y = math.hypot(pxr, pyr), wrap(-T[2])
        self.icp_ultimo = (e_p, e_y)
        self.eventi.append(f'ICP {self.n_icp}: dalla partenza {100 * e_p:.1f} cm e '
                           f'{math.degrees(e_y):+.2f}° (residuo {100 * r.residuo:.2f} cm, '
                           f'{r.coppie} coppie, vincolo {r.vincolo:.0f})')
        if e_p <= p.pos_tol and abs(e_y) <= math.radians(p.yaw_tol_deg):
            self._set(FATTO)
            return
        if self.n_icp >= p.max_icp:
            self.eventi.append('ICP: tolleranze non raggiunte con le misure disponibili')
            self._set(FATTO)
            return
        # obiettivo = partenza misurata: rif ∘ T^-1, con rif la posa nel frame dell'odometria
        # (se il nodo la fornisce; altrimenti quella della mappa)
        rif = self.pose_odom if self.pose_odom is not None else pose
        self.dopo_icp = self.pose_odom is not None or self.dopo_icp
        cs, sn = math.cos(T[2]), math.sin(T[2])
        ix, iy, ith = -cs * T[0] - sn * T[1], sn * T[0] - cs * T[1], -T[2]
        c0, s0 = math.cos(rif[2]), math.sin(rif[2])
        self.goal = (rif[0] + c0 * ix - s0 * iy, rif[1] + s0 * ix + c0 * iy, wrap(rif[2] + ith))
        self.correzioni = 0
        self._vai_fine(rif)          # sempre la correzione fine: niente mappa, niente Aicardi

    def _passo(self, pose, dt, front, mappa_fn, verifica, e, e_yaw):
        p = self.p
        px, py = self.punto(*pose)

        if self.state == FRENATA:
            if self.t_state < p.t_frenata:
                return 0.0, 0.0
            mappa = mappa_fn() if mappa_fn else None
            if mappa is None:
                # senza mappa: solo l'aggancio diretto, se la manovra è corta
                if e > 1.0:
                    self._fallisci('mappa dello SLAM non disponibile e partenza lontana')
                    return 0.0, 0.0
                self.verso = self.scegli_verso(pose) or 1
                self.eventi.append('mappa non disponibile: aggancio diretto')
                self._set(AICARDI)
                return 0.0, 0.0
            self.piano = pianifica(mappa, pose, self.goal, p, p.piano,
                                   verifica or (lambda m, margine=None, solo_occupato=False: True))
            if self.piano is None:
                self._fallisci('nessuna posa di aggancio libera raggiungibile')
                return 0.0, 0.0
            self.verso = self.piano.verso if p.retromarcia else 1
            L = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                    for a, b in zip(self.piano.percorso, self.piano.percorso[1:]))
            ax, ay, ath = self.piano.aggancio
            self.eventi.append(
                f'piano: percorso {L:.2f} m in {len(self.piano.percorso) - 1} tratti, aggancio in '
                f'({ax:.2f}, {ay:.2f}) a {math.degrees(ath):.0f}°, manovra '
                f'{"in avanti" if self.verso > 0 else "in retromarcia"} '
                f'({self.piano.candidati} pose di aggancio valide)')
            self.i_seg = 0
            self._set(PERCORSO)

        if self.state == PERCORSO:
            pts = self.piano.percorso
            self.i_seg, s, cum = proietta(pts, px, py, self.i_seg)
            resto = cum[-1] - s
            fine = math.hypot(pts[-1][0] - px, pts[-1][1] - py)
            if fine < p.toll_percorso or (resto < p.toll_percorso and fine < 3 * p.toll_percorso):
                self._set(ORIENTA)
                return 0.0, 0.0
            tx, ty = punto_a(pts, cum, s + p.lookahead)
            a = wrap(math.atan2(ty - py, tx - px) - pose[2])
            if abs(a) > math.radians(p.ang_ruota_deg):
                return 0.0, self._ruota(a)
            Ld = max(math.hypot(tx - px, ty - py), 1e-3)
            kappa = 2.0 * math.sin(a) / Ld
            v = min(p.v_percorso, math.sqrt(2 * p.a_frenata * fine) + 0.03,
                    p.w_max / max(abs(kappa), 1e-6))
            if front < p.stop_front:
                self.t_bloccato += dt
                if self.t_bloccato > p.t_blocco:
                    self._ripianifica(f'ostacolo davanti a {front:.2f} m')
                return 0.0, 0.0
            self.t_bloccato = 0.0
            return v, v * kappa

        if self.state == ORIENTA:
            if self.t_state < p.settle:
                return 0.0, 0.0
            w, fatto = self._ruota_verso(wrap(self.piano.aggancio[2] - pose[2]),
                                         math.radians(p.toll_orienta_deg))
            if fatto:
                self.t_check = -math.inf
                self._set(AICARDI)
            return 0.0, w

        if self.state == AICARDI:
            if e <= p.e_fine:
                self._set(ASSESTA)
                return 0.0, 0.0
            if verifica is not None and self.t - self.t_check >= p.ricontrollo:
                self.t_check = self.t
                man, _ = prevedi(pose, self.goal, p, self.verso)
                if not verifica(man, p.margine_ricontrollo):
                    self._ripianifica('la manovra residua non è più libera')
                    return 0.0, 0.0
            u, w, _ = comando(px, py, pose[2], self.goal_p(), p, self.verso)
            if u > 0.0 and front < p.stop_front:
                u = 0.0
            return u, w

        if self.state == ALLINEA:
            if self.t_state < p.settle:
                return 0.0, 0.0
            w, fatto = self._ruota_verso(wrap(self.dir_fine - pose[2]), math.radians(1.0))
            if fatto:
                self._set(TRASLA)
            return 0.0, w

        if self.state == TRASLA:
            if self.t_state < p.settle:
                return 0.0, 0.0
            gx, gy, _ = self.goal_p()
            # avanzamento che manca, lungo l'asse del robot
            lungo = (gx - px) * math.cos(pose[2]) + (gy - py) * math.sin(pose[2])
            if abs(lungo) <= p.pos_tol / 2 or lungo * self.segno_fine < 0:
                self._set(ASSESTA)
                return 0.0, 0.0
            v = math.copysign(max(p.v_min, min(p.v_trasla, p.k_trasla * abs(lungo))), lungo)
            if v > 0.0 and front < p.stop_front:
                v = 0.0
            return v, 0.0

        if self.state == ROTAZIONE:
            if self.t_state < p.settle:
                return 0.0, 0.0
            w, fatto = self._ruota_verso(e_yaw, math.radians(p.yaw_tol_deg) / 2)
            if fatto:
                self._set(ASSESTA)
            return 0.0, w

        if self.state == ASSESTA:
            if self.t_state < p.settle:
                return 0.0, 0.0
            if e <= p.pos_tol and abs(e_yaw) <= math.radians(p.yaw_tol_deg):
                self._arrivato()
                return 0.0, 0.0
            if self.correzioni >= p.max_correzioni:
                if abs(e_yaw) > math.radians(p.yaw_tol_deg) and self.correzioni == p.max_correzioni:
                    self.correzioni += 1          # un'ultima rotazione, poi si giudica
                    self._set(ROTAZIONE)
                    return 0.0, 0.0
                ok = e <= 3 * p.pos_tol and abs(e_yaw) <= math.radians(3 * p.yaw_tol_deg)
                if ok:
                    self._arrivato()
                else:
                    self._fallisci(f'non converge: {100 * e:.1f} cm e {math.degrees(e_yaw):+.1f}°')
                return 0.0, 0.0
            self.correzioni += 1
            if e > p.e_fine and self.n_icp == 0:
                self.verso = self.scegli_verso(pose) or 1     # ancora lontano: Aicardi
                self._set(AICARDI)
            else:
                self._vai_fine(pose)
            return 0.0, 0.0

        if self.state == ICP:
            if self.t_state < p.t_icp:
                return 0.0, 0.0
            self._misura_icp(pose)
            return 0.0, 0.0

        return 0.0, 0.0
