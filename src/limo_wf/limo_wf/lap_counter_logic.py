"""Conteggio dei giri sul perimetro — calcolo puro, nessun import di rclpy.

Un giro è completato quando il robot torna nel punto più vicino alla posa di partenza,
dopo averne fatto il giro. Tre condizioni insieme:

  1. si è prima allontanato dalla partenza di almeno `leave_radius` (altrimenti la
     partenza stessa conterebbe come arrivo);
  2. ha ruotato in totale di almeno un giro, a meno di `turn_margin`: percorrere il
     perimetro di una stanza chiusa vuol dire ruotare di 2π, mentre ripassare vicino alla
     partenza a metà giro (un corridoio stretto, un'isola) no;
  3. è rientrato entro `capture_radius` dalla partenza e la distanza ha appena smesso di
     diminuire (minimo locale, con `min_hysteresis` contro il rumore): è il punto del
     percorso più vicino alla partenza, dove ci si vuole fermare.

Prima versione (1/12) con un traguardo perpendicolare alla direzione di partenza:
falliva quando la partenza è vicino a uno spigolo, perché il robot ci torna dalla
direzione perpendicolare (girando lo spigolo) e la retta del traguardo non viene mai
attraversata. Verificato sulla traiettoria vera di slam_vivo_01: zero giri contati su tre.

La posa da usare è quella in `map` (SLAM): con la sola odometria la partenza "si sposta"
con la deriva.
"""
import math
from dataclasses import dataclass


@dataclass
class LapParams:
    laps: int = 0                 # giri da fare; 0 = nessun limite (conta e basta)
    leave_radius: float = 1.5     # [m] allontanamento minimo prima di poter chiudere un giro
    capture_radius: float = 0.5   # [m] distanza dalla partenza entro cui si cerca il minimo
    min_hysteresis: float = 0.02  # [m] la distanza deve risalire di tanto sul minimo
    turn_margin: float = 1.0      # [rad] rotazione minima per giro = 2π - turn_margin


def angle_diff(a: float, b: float) -> float:
    return (a - b + math.pi) % (2 * math.pi) - math.pi


class LapCounter:
    """update() restituisce None, 'lap' (giro completato, non l'ultimo) o 'done'
    (completato l'ultimo dei giri richiesti)."""

    def __init__(self, params: LapParams):
        self.p = params
        self.reset()

    def reset(self):
        self.start = None
        self.count = 0
        self.done = False
        self._nuovo_giro()

    def _nuovo_giro(self):
        self.armed = False          # allontanato abbastanza
        self.turned = 0.0           # rotazione accumulata nel giro [rad], con segno
        self.d_min = math.inf       # distanza minima dalla partenza dentro capture_radius
        self.prev_th = None

    @property
    def active(self) -> bool:
        return self.start is not None and not self.done

    def start_at(self, x: float, y: float, th: float):
        self.reset()
        self.start = (x, y, th)
        self.prev_th = th

    def distance(self, x: float, y: float) -> float:
        return math.hypot(x - self.start[0], y - self.start[1])

    def update(self, x: float, y: float, th: float):
        if not self.active:
            return None
        if self.prev_th is not None:
            self.turned += angle_diff(th, self.prev_th)
        self.prev_th = th
        d = self.distance(x, y)
        if d > self.p.leave_radius:
            self.armed = True
        if not (self.armed and abs(self.turned) >= 2 * math.pi - self.p.turn_margin):
            return None
        if d > self.p.capture_radius:
            self.d_min = math.inf
            return None
        if d < self.d_min:
            self.d_min = d
            return None
        if d < self.d_min + self.p.min_hysteresis:
            return None
        # la distanza ha ripreso a crescere: il minimo è appena stato superato
        self.count += 1
        self._nuovo_giro()
        self.prev_th = th
        if self.p.laps > 0 and self.count >= self.p.laps:
            self.done = True
            return 'done'
        return 'lap'
