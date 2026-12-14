"""ICP fra due scansioni del LiDAR — calcolo puro, nessun import di rclpy.

Serve all'homing per l'ultimo tratto: la posa del robot rispetto alla partenza si misura
allineando la scansione attuale a quella presa alla partenza, senza passare dalla mappa dello
SLAM. La mappa porta il robot vicino alla partenza (percorso, ostacoli); l'ICP misura gli
ultimi centimetri. Motivo (12/12/2026): lungo le pareti lunghe lo scan matching dello SLAM
scivola di 5-15 cm e la mappa nasce spostata; prima della prima chiusura del loop l'homing si
allineava a una mappa sbagliata (errore vero 15 cm, dichiarato 1 cm).

Metodo: ICP punto-retta (Chen & Medioni 1992; Censi 2008 per la versione 2D). Le normali si
stimano sulla scansione di riferimento dai punti vicini nell'ordine della scansione. Ogni
iterazione: punto più vicino (forza bruta, poche centinaia di punti), scarto delle coppie oltre
una soglia che si stringe e del 20% peggiore, minimi quadrati linearizzati su (dx, dy, dth).

Convenzione: icp(ref, cur) restituisce T = (x, y, th) tale che p_ref = R(th) p_cur + (x, y):
è la posa del robot di adesso nel frame del robot alla partenza, se ref e cur sono punti in
base_link.
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class IcpParams:
    iterazioni: int = 40
    soglia_iniziale: float = 0.30     # [m] coppie più lontane scartate alla prima iterazione
    soglia_finale: float = 0.05       # [m] e all'ultima (si stringe in modo geometrico)
    # quota delle coppie migliori che si tiene. 1.0: nessuno scarto oltre la soglia di distanza.
    # Scartare il 20% peggiore toglieva proprio i pochi punti della parete dietro la partenza,
    # gli unici che fissano la posizione lungo la parete: errore lungo l'asse 9-11 cm (banco
    # sulle bag del 12/12) invece di 0-3 mm.
    frazione_tenuta: float = 1.0
    vicini_normale: float = 0.20      # [m] distanza massima dei vicini per stimare la normale
    min_punti: int = 60               # coppie valide sotto le quali il risultato non vale
    min_vincolo: float = 8.0          # vincolo nella direzione più debole (somma di (n·d)^2 sulle
                                      # coppie, cioè 'punti equivalenti'): sotto, la scansione non
                                      # fissa la posizione in quella direzione (corridoio)
    max_residuo: float = 0.02         # [m] residuo mediano sopra il quale non vale
    min_frazione: float = 0.5         # quota minima di punti attuali accoppiati
    max_correzione: float = 0.5       # [m] correzione più grande accettata
    max_correzione_deg: float = 20.0
    portata_max: float = 6.0          # [m] punti più lontani: più rumore, meno utili


def punti_scan(ranges, angle_min, angle_inc, laser_tf, range_min, range_max, portata_max=math.inf):
    """Punti (n, 2) in base_link, nell'ordine della scansione. laser_tf: (x, y, yaw) del laser
    in base_link. Scarta inf, nan, 0 (raggi non validi del LiDAR reale) e fuori portata."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > max(range_min, 0.02)) & (r < min(range_max, portata_max))
    lx, ly, lth = laser_tf
    return np.c_[lx + r[ok] * np.cos(a[ok] + lth), ly + r[ok] * np.sin(a[ok] + lth)]


def normali(P, raggio, k=5, max_spessore=0.01):
    """Normale per ogni punto: componente principale minore (PCA) dei vicini nell'ordine della
    scansione (fino a k per lato, entro `raggio`). Con i soli due vicini immediati il rumore del
    LiDAR (circa 1 cm) supera la distanza fra raggi vicini a una parete vicina (5 mm a 0.45 m)
    e le normali escono casuali. nan dove i vicini non stanno su una retta (spessore, cioè
    deviazione standard perpendicolare, oltre max_spessore) o sono troppo pochi."""
    n = np.full_like(P, np.nan)
    for i in range(len(P)):
        lo, hi = max(0, i - k), min(len(P), i + k + 1)
        Q = P[lo:hi]
        Q = Q[np.hypot(*(Q - P[i]).T) < raggio]
        if len(Q) < 5:
            continue
        C = np.cov((Q - Q.mean(0)).T)
        w, v = np.linalg.eigh(C)
        if math.sqrt(max(w[0], 0.0)) > max_spessore:
            continue
        n[i] = v[:, 0]
    return n


def trasforma(P, T):
    c, s = math.cos(T[2]), math.sin(T[2])
    return np.c_[c * P[:, 0] - s * P[:, 1] + T[0], s * P[:, 0] + c * P[:, 1] + T[1]]


def componi(A, B):
    """A ∘ B fra pose (x, y, th)."""
    c, s = math.cos(A[2]), math.sin(A[2])
    return (A[0] + c * B[0] - s * B[1], A[1] + s * B[0] + c * B[1], A[2] + B[2])


def inversa(A):
    c, s = math.cos(A[2]), math.sin(A[2])
    return (-c * A[0] - s * A[1], s * A[0] - c * A[1], -A[2])


@dataclass
class IcpRisultato:
    T: tuple            # (x, y, th): posa attuale nel frame della partenza
    valido: bool
    residuo: float      # [m] distanza mediana punto-retta delle coppie tenute
    coppie: int
    frazione: float     # quota dei punti attuali accoppiati all'ultima iterazione
    vincolo: float = 0.0  # punti equivalenti nella direzione di traslazione più debole
    motivo: str = ''


def icp(ref, cur, p: IcpParams = IcpParams(), T0=(0.0, 0.0, 0.0)) -> IcpRisultato:
    ref = np.asarray(ref, dtype=float)
    cur = np.asarray(cur, dtype=float)
    N = normali(ref, p.vicini_normale)
    buone = np.isfinite(N[:, 0])
    R, N = ref[buone], N[buone]
    if len(R) < p.min_punti or len(cur) < p.min_punti:
        return IcpRisultato(tuple(T0), False, math.inf, 0, 0.0, motivo='troppo pochi punti')
    T = np.array(T0, dtype=float)
    residuo, tenute, frazione, vincolo = math.inf, 0, 0.0, 0.0
    for it in range(p.iterazioni):
        soglia = p.soglia_iniziale * (p.soglia_finale / p.soglia_iniziale) ** (it / max(1, p.iterazioni - 1))
        Q = trasforma(cur, T)
        d2 = ((Q[:, None, :] - R[None, :, :]) ** 2).sum(-1)
        j = d2.argmin(1)
        dist = np.sqrt(d2[np.arange(len(Q)), j])
        m = dist < soglia
        if m.sum() < p.min_punti:
            return IcpRisultato(tuple(T), False, math.inf, int(m.sum()), float(m.mean()),
                                motivo=f'coppie insufficienti ({m.sum()}) a soglia {soglia:.2f} m')
        q, r_, n = Q[m], R[j[m]], N[j[m]]
        e = ((q - r_) * n).sum(1)                       # distanza punto-retta con segno
        k = max(p.min_punti, int(p.frazione_tenuta * len(e)))
        keep = np.argsort(np.abs(e))[:k]
        q, n, e = q[keep], n[keep], e[keep]
        # linearizzazione attorno a T: rotazione piccola dth attorno all'origine del frame ref
        A = np.c_[n[:, 0], n[:, 1], n[:, 1] * q[:, 0] - n[:, 0] * q[:, 1]]
        dx, *_ = np.linalg.lstsq(A, -e, rcond=None)
        c, s = math.cos(dx[2]), math.sin(dx[2])
        T = np.array([c * T[0] - s * T[1] + dx[0], s * T[0] + c * T[1] + dx[1], T[2] + dx[2]])
        residuo, tenute, frazione = float(np.median(np.abs(e))), len(e), float(m.mean())
        vincolo = float(np.linalg.eigvalsh(n.T @ n)[0])
        if np.hypot(dx[0], dx[1]) < 1e-5 and abs(dx[2]) < 1e-5 and it > 5:
            break
    T = (float(T[0]), float(T[1]), float(math.atan2(math.sin(T[2]), math.cos(T[2]))))
    motivo = ''
    if residuo > p.max_residuo:
        motivo = f'residuo {100 * residuo:.1f} cm'
    elif vincolo < p.min_vincolo:
        motivo = f'posizione poco vincolata (vincolo {vincolo:.1f} punti)'
    elif frazione < p.min_frazione:
        motivo = f'solo {100 * frazione:.0f}% dei punti accoppiati'
    elif math.hypot(T[0], T[1]) > p.max_correzione or abs(math.degrees(T[2])) > p.max_correzione_deg:
        motivo = f'correzione troppo grande ({100 * math.hypot(T[0], T[1]):.0f} cm, {math.degrees(T[2]):+.1f}°)'
    return IcpRisultato(T, motivo == '', residuo, tenute, frazione, vincolo=vincolo, motivo=motivo)
