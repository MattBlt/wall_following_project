"""Pianificazione del ritorno sulla mappa dello SLAM — calcolo puro, nessun import di rclpy.

Si pianifica per il punto di controllo P (il centro di rotazione, icr_x davanti a base_link),
lo stesso punto che inseguono il percorso e la legge di Aicardi.

  1. Mappa: dalla OccupancyGrid di slam_toolbox, distanza di ogni cella dall'ostacolo più
     vicino (fino a r_max). Ostacoli sono le celle occupate e le ZONE sconosciute collegate
     al bordo della mappa: il fuori della stanza e le pareti mai viste, come quella alle
     spalle della partenza finché il robot non ci torna (il LiDAR non vede dietro). Le
     celle ignote isolate e le sacche ignote chiuse dentro lo spazio libero (ombre della
     scansione dietro gli spigoli) non contano: in Gazebo, a metà del primo giro, le ombre
     sotto la prima parete coprivano tutta la zona della partenza. Lo spazio
     occupato dal robot alla partenza è libero per definizione, anche se il LiDAR non l'ha
     visto (ci stava il robot).
  2. Dijkstra dalla posizione del robot su tutta la stanza (8 vicini), con le celle a meno di
     r_hard dagli ostacoli vietate e un costo che cresce sotto r_soft: il percorso passa
     lontano dalle pareti quando può.
  3. Posa di aggancio: attorno alla partenza si provano pose a 0.5-0.9 m, in 16
     orientamenti; per ognuna si simula la manovra di Aicardi fino alla partenza e si tiene
     se l'ingombro del robot resta libero per tutta la manovra. Si sceglie quella con il
     costo minore (percorso per arrivarci + lunghezza della manovra). Prima solo manovre in
     avanti; la retromarcia solo se in avanti non c'è niente, e solo vicino (0.5 m).
  4. Il percorso fino alla posa di aggancio viene accorciato tagliando i vertici, ma solo se
     la scorciatoia non passa più vicino agli ostacoli del tratto che sostituisce (o resta
     comunque oltre r_corto): così l'accorciamento non porta il percorso rasente gli
     spigoli.
"""
import heapq
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

SOGLIA_OCC = 65


@dataclass
class PianoParams:
    r_hard: float = 0.30          # [m] distanza minima di P dagli ostacoli lungo il percorso
    r_soft: float = 0.60          # [m] sotto, il percorso costa di più
    r_corto: float = 0.50         # [m] una scorciatoia oltre questa distanza va sempre bene
    peso_vicino: float = 4.0      # costo in più (fattore) a r_hard
    peso_ignoto: float = 2.0      # costo in più (fattore) sulle celle sconosciute
    r_partenza: float = 0.45      # [m] intorno al robot le celle vicine ai muri sono ammesse
    r_rot: float = 0.31           # [m] distanza di P dagli ostacoli per ruotare sul posto
    raggi_aggancio: tuple = (0.5, 0.7, 0.9)   # [m] distanza della posa di aggancio
    n_angoli: int = 24            # posizioni attorno alla partenza
    n_orient: int = 16            # orientamenti provati in ogni posizione
    raggio_retro: float = 0.5     # [m] retromarcia ammessa solo da qui
    peso_manovra: float = 1.5     # peso della lunghezza della manovra rispetto al percorso
    peso_rotazione: float = 0.6   # [m/rad] costo della rotazione finale sul posto: a 0.4 rad/s
                                  # contro 0.25 m/s, un radiante costa come ~0.6 m di percorso
    r_max: float = 0.8            # [m] fin dove si calcola la distanza dagli ostacoli
    zona_ignota: float = 0.35     # [m] lato del quadrato in cui si guarda se l'ignoto è una zona
    frazione_ignota: float = 0.6  # oltre questa frazione di celle ignote nel quadrato: ostacolo
    margine_libero: float = 0.07  # [m] attorno alle pose dove il robot è stato: libero


def media_quadrato(a, n):
    """Media su un quadrato n x n centrato (bordi: solo le celle dentro), con somme cumulate."""
    a = a.astype(float)
    k = n // 2
    S = np.pad(a, ((k + 1, k), (k + 1, k))).cumsum(0).cumsum(1)
    N = np.pad(np.ones_like(a), ((k + 1, k), (k + 1, k))).cumsum(0).cumsum(1)
    tot = S[n:, n:] - S[:-n, n:] - S[n:, :-n] + S[:-n, :-n]
    cnt = N[n:, n:] - N[:-n, n:] - N[n:, :-n] + N[:-n, :-n]
    return tot / np.maximum(cnt, 1)


def libera_percorsi(ost, info, pose, lunghezza, larghezza, margine=0.02):
    """Toglie gli ostacoli IGNOTI sotto l'ingombro del robot nelle pose date (dove il robot
    è passato davvero). Lavora su una finestra attorno a ogni posa: è veloce anche con
    migliaia di pose."""
    res, x0, y0 = info
    H, W = ost.shape
    R = int(math.ceil((math.hypot(lunghezza, larghezza) / 2 + margine) / res)) + 1
    for px, py, th in pose:
        r0, c0 = int((py - y0) / res), int((px - x0) / res)
        ra, rb, ca, cb = max(r0 - R, 0), min(r0 + R + 1, H), max(c0 - R, 0), min(c0 + R + 1, W)
        if ra >= rb or ca >= cb:
            continue
        yy, xx = np.mgrid[ra:rb, ca:cb]
        X = x0 + (xx + 0.5) * res - px
        Y = y0 + (yy + 0.5) * res - py
        c, s = math.cos(th), math.sin(th)
        m = (np.abs(c * X + s * Y) <= lunghezza / 2 + margine) & \
            (np.abs(-s * X + c * Y) <= larghezza / 2 + margine)
        ost[ra:rb, ca:cb] &= ~m
    return ost


def collegate_al_bordo(m):
    """Celle di m raggiungibili dal bordo della griglia passando solo per celle di m
    (4 vicini)."""
    H, W = m.shape
    out = np.zeros_like(m)
    coda = deque()
    for r, c in zip(*np.nonzero(m)):
        if r == 0 or c == 0 or r == H - 1 or c == W - 1:
            out[r, c] = True
            coda.append((r, c))
    while coda:
        r, c = coda.popleft()
        for rr, cc in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if 0 <= rr < H and 0 <= cc < W and m[rr, cc] and not out[rr, cc]:
                out[rr, cc] = True
                coda.append((rr, cc))
    return out


def griglia_ostacoli(grid, info, libero_pose=None, p: 'PianoParams' = None,
                     lunghezza=0.32, larghezza=0.22):
    """Griglia (stessa forma) con 100 dove c'è un ostacolo e 0 altrove: celle occupate più
    zone ignote (vedi docstring del modulo). libero_pose: una posa o una lista di pose di
    base_link dove il robot è stato: sotto il suo ingombro le zone ignote non sono ostacoli."""
    p = p or PianoParams()
    g = np.asarray(grid, dtype=np.int8)
    res = info[0]
    ignoto = g < 0
    n = max(3, int(round(p.zona_ignota / res)) | 1)
    occ = g >= SOGLIA_OCC
    ign = collegate_al_bordo(ignoto & (media_quadrato(ignoto, n) >= p.frazione_ignota))
    if libero_pose is not None and len(libero_pose):
        pose = [libero_pose] if np.isscalar(libero_pose[0]) else list(libero_pose)
        # margine più largo di quello con cui si controllano le manovre (4 cm): altrimenti la
        # posa di partenza stessa risulterebbe in collisione con la parete non vista dietro
        ign = libera_percorsi(ign, info, pose, lunghezza, larghezza, p.margine_libero)
    return np.where(occ | ign, 100, 0).astype(np.int8)


class Mappa:
    """OccupancyGrid in array: grid (righe, colonne) int8, info (risoluzione, x0, y0).
    libero_pose: pose di base_link dove il robot è stato (la partenza, il percorso fatto):
    il loro ingombro non è un ostacolo ignoto."""

    def __init__(self, grid, info, r_max=0.8, libero_pose=None, p: 'PianoParams' = None):
        self.grid = np.asarray(grid, dtype=np.int8)
        self.res, self.x0, self.y0 = info
        self.ostacoli = griglia_ostacoli(self.grid, info, libero_pose, p)
        self.occ = self.ostacoli >= SOGLIA_OCC
        self.ignoto = (self.grid < 0) & ~self.occ
        self.dist = distanza_ostacoli(self.occ, self.res, r_max)

    def cella(self, x, y):
        return int(math.floor((y - self.y0) / self.res)), int(math.floor((x - self.x0) / self.res))

    def centro(self, r, c):
        return self.x0 + (c + 0.5) * self.res, self.y0 + (r + 0.5) * self.res

    def dentro(self, r, c):
        return 0 <= r < self.grid.shape[0] and 0 <= c < self.grid.shape[1]

    def distanza(self, x, y):
        r, c = self.cella(x, y)
        return float(self.dist[r, c]) if self.dentro(r, c) else 0.0


def distanza_ostacoli(occ, res, r_max):
    """Distanza euclidea [m] di ogni cella dal centro della cella occupata più vicina,
    saturata a r_max. Forza bruta sugli spostamenti entro r_max (nessuna dipendenza da scipy)."""
    H, W = occ.shape
    d = np.full(occ.shape, r_max, dtype=float)
    R = int(math.ceil(r_max / res))
    for dy in range(-R, R + 1):
        for dx in range(-R, R + 1):
            r = math.hypot(dy, dx) * res
            if r >= r_max:
                continue
            s = np.zeros_like(occ)
            s[max(dy, 0):H + min(dy, 0), max(dx, 0):W + min(dx, 0)] = \
                occ[max(-dy, 0):H + min(-dy, 0), max(-dx, 0):W + min(-dx, 0)]
            np.minimum(d, np.where(s, r, r_max), out=d)
    return d


def dijkstra(mappa: Mappa, start_xy, p: PianoParams):
    """Costo minimo [m equivalenti] da start_xy a ogni cella, e il predecessore di ognuna."""
    H, W = mappa.grid.shape
    res = mappa.res
    dist = mappa.dist
    # costo per metro di ogni cella: 1 lontano dai muri, cresce sotto r_soft, inf sotto r_hard
    vic = np.clip((p.r_soft - dist) / (p.r_soft - p.r_hard), 0.0, None)
    peso = 1.0 + p.peso_vicino * vic ** 2 + p.peso_ignoto * mappa.ignoto
    sr, sc = mappa.cella(*start_xy)
    yy, xx = np.mgrid[0:H, 0:W]
    vicino_start = np.hypot((yy - sr) * res, (xx - sc) * res) <= p.r_partenza
    ammessa = ((dist >= p.r_hard) | (vicino_start & (dist >= 0.12))) & ~mappa.occ
    peso = np.where(ammessa, peso, np.inf)
    g = np.full((H, W), np.inf)
    prec = np.full((H, W), -1, dtype=np.int64)
    if not mappa.dentro(sr, sc):
        return g, prec
    g[sr, sc] = 0.0
    coda = [(0.0, sr, sc)]
    passi = [(dy, dx, math.hypot(dy, dx) * res) for dy in (-1, 0, 1) for dx in (-1, 0, 1)
             if dy or dx]
    while coda:
        gc, r, c = heapq.heappop(coda)
        if gc > g[r, c]:
            continue
        for dy, dx, L in passi:
            rr, cc = r + dy, c + dx
            if not (0 <= rr < H and 0 <= cc < W):
                continue
            w = peso[rr, cc]
            if w == np.inf:
                continue
            ng = gc + L * 0.5 * (w + peso[r, c] if peso[r, c] < np.inf else 2 * w)
            if ng < g[rr, cc]:
                g[rr, cc] = ng
                prec[rr, cc] = r * W + c
                heapq.heappush(coda, (ng, rr, cc))
    return g, prec


def ricostruisci(mappa: Mappa, prec, goal_rc):
    W = mappa.grid.shape[1]
    r, c = goal_rc
    celle = [(r, c)]
    while prec[r, c] >= 0:
        k = int(prec[r, c])
        r, c = divmod(k, W)
        celle.append((r, c))
    celle.reverse()
    return [mappa.centro(r, c) for r, c in celle]


def segmento_libero(mappa: Mappa, a, b, r_min):
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(2, int(L / (mappa.res / 2)) + 1)
    for s in np.linspace(0.0, 1.0, n):
        if mappa.distanza(a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])) < r_min:
            return False
    return True


def accorcia(mappa: Mappa, punti, r_min, r_corto):
    """Taglia i vertici del percorso (string pulling), ma una scorciatoia i -> j si accetta
    solo se resta lontana dagli ostacoli almeno quanto il tratto che sostituisce (al più
    r_corto) e comunque oltre r_min."""
    if len(punti) <= 2:
        return list(punti)
    d = [mappa.distanza(x, y) for x, y in punti]
    out = [punti[0]]
    i = 0
    while i < len(punti) - 1:
        j = len(punti) - 1
        while j > i + 1:
            soglia = max(r_min, min(r_corto, min(d[i + 1:j])))
            if segmento_libero(mappa, punti[i], punti[j], soglia):
                break
            j -= 1
        out.append(punti[j])
        i = j
    return out


def lunghezza(punti):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(punti, punti[1:]))


def rotazione_finale(man, goal, c, hp):
    """Con la strategia 'rotazione': pose della rotazione sul posto attorno a P,
    dall'orientamento d'arrivo della manovra a quello della partenza (verso più corto).
    None con la strategia 'aicardi'."""
    if hp.strategia != 'rotazione' or len(man) == 0:
        return None
    gx, gy = goal[0] + c * math.cos(goal[2]), goal[1] + c * math.sin(goal[2])
    th0 = man[-1][2]
    d = math.atan2(math.sin(goal[2] - th0), math.cos(goal[2] - th0))
    ths = th0 + np.linspace(0.0, d, max(2, int(abs(d) / math.radians(5)) + 1))
    return np.c_[gx - c * np.cos(ths), gy - c * np.sin(ths), ths]


@dataclass
class Piano:
    percorso: list            # punti (x, y) di P, dal robot alla posa di aggancio
    aggancio: tuple           # posa di base_link da cui parte la manovra (x, y, th)
    verso: int                # +1 in avanti, -1 retromarcia
    manovra: np.ndarray       # pose previste di base_link durante la manovra
    costo: float
    candidati: int            # pose di aggancio valide trovate


def pianifica(mappa: Mappa, pose, goal, hp, p: PianoParams, verifica):
    """pose, goal: pose di base_link (x, y, th). hp: HomingParams (icr_x, guadagni, limiti).
    verifica(pose_prev, margine=None, solo_occupato=False) -> bool: ingombro libero lungo le
    pose previste (solo_occupato: contano solo le celle viste occupate, non le zone ignote).
    Restituisce un Piano o None."""
    from limo_wf.homing_logic import prevedi   # import qui: homing_logic importa questo modulo
    c = hp.icr_x
    px, py = pose[0] + c * math.cos(pose[2]), pose[1] + c * math.sin(pose[2])
    gx, gy = goal[0] + c * math.cos(goal[2]), goal[1] + c * math.sin(goal[2])
    g, prec = dijkstra(mappa, (px, py), p)

    def candidati(versi, raggi):
        out = []
        for rho in raggi:
            for i in range(p.n_angoli):
                a = 2 * math.pi * i / p.n_angoli
                qx, qy = gx + rho * math.cos(a), gy + rho * math.sin(a)
                r, cc = mappa.cella(qx, qy)
                if not mappa.dentro(r, cc) or not np.isfinite(g[r, cc]) \
                        or mappa.dist[r, cc] < p.r_rot:
                    continue
                verso_goal = math.atan2(gy - qy, gx - qx)
                for j in range(p.n_orient):
                    th = 2 * math.pi * j / p.n_orient
                    for verso in versi:
                        # in avanti il robot guarda (circa) la partenza, in retromarcia le dà le spalle
                        fronte = th if verso > 0 else th + math.pi
                        if abs(math.atan2(math.sin(fronte - verso_goal),
                                          math.cos(fronte - verso_goal))) > math.radians(100):
                            continue
                        base = (qx - c * math.cos(th), qy - c * math.sin(th), th)
                        man, L = prevedi(base, goal, hp, verso)
                        if not math.isfinite(L):
                            continue
                        if not verifica(man):
                            continue
                        giro = rotazione_finale(man, goal, c, hp)
                        # rotazione finale attorno alla partenza: ingombro senza margine (la
                        # partenza di Gazebo ha la parete 30 cm dietro e gli angoli posteriori,
                        # girando attorno a P, le passano a 4.4 cm: limite fisico della posa;
                        # con un margine, la quantizzazione a 5 cm della mappa basta a
                        # bocciarla) e solo le celle viste occupate (a metà del primo giro la
                        # parete dietro la partenza non è ancora vista; la posa di partenza è
                        # valida per definizione)
                        if giro is not None and not verifica(giro, 0.0, True):
                            continue
                        ruota = 0.0
                        if giro is not None:
                            ruota = abs(float(giro[-1, 2] - giro[0, 2]))
                            man = np.vstack([man, giro])
                        costo = g[r, cc] + p.peso_manovra * L + p.peso_rotazione * ruota
                        out.append((costo, (r, cc), base, verso, man))
        return out

    # in avanti da 0.5-0.9 m; con la retromarcia ammessa, anche all'indietro dagli ultimi
    # raggio_retro metri, e si sceglie il costo minore (percorso + manovra + rotazione finale)
    cand = candidati((1,), p.raggi_aggancio)
    if hp.retromarcia:
        cand += candidati((-1,), [r for r in p.raggi_aggancio if r <= p.raggio_retro])
    if not cand:
        return None
    costo, rc, base, verso, man = min(cand, key=lambda k: k[0])
    punti = ricostruisci(mappa, prec, rc)
    punti[0] = (px, py)
    punti[-1] = (base[0] + c * math.cos(base[2]), base[1] + c * math.sin(base[2]))
    punti = accorcia(mappa, punti, p.r_hard, p.r_corto)
    return Piano(punti, base, verso, man, float(costo), len(cand))
