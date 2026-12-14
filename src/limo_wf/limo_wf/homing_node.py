#!/usr/bin/env python3
"""homing — riporta il robot sulla posa di partenza: percorso sulla mappa dello SLAM, poi
aggancio con la legge di Aicardi et al. 1994 (homing_logic.py, pianificatore.py).

Legge:      start_pose   (geometry_msgs/PoseStamped, latched) posa di partenza, da lap_counter.
                         Se non arriva, si usa la prima posa vista in map (lo spawn).
            laps_done    (std_msgs/Bool, latched) true quando lap_counter ha fermato il robot
            homing_cmd   (std_msgs/String) 'start' | 'stop' | 'toggle' (tasto H, nodo tastiera)
            scan         (sensor_msgs/LaserScan) per la sicurezza in avanti: primo ostacolo
                         nel corridoio largo quanto il robot (+3 cm per lato); e per l'ICP
                         finale: la scansione presa alla partenza fa da riferimento
            map          (nav_msgs/OccupancyGrid) per pianificare e controllare la manovra
            yaw_yield_estimate (std_msgs/Float32) resa in rotazione stimata dal controllore
            TF map -> base_link
Pubblica:   cmd_vel      solo durante l'homing (da fermo tace)
            homing_status (std_msgs/String, latched) idle | frenata | percorso | orienta |
                         aicardi | allinea | trasla | rotazione_finale | assesta | icp | fatto |
                         fallito | interrotto
            homing_percorso (nav_msgs/Path, latched) percorso pianificato del punto P
            homing_manovra  (nav_msgs/Path, latched) manovra prevista di base_link
Comanda:    <controller_node>/set_parameters  enabled = false all'inizio dell'homing

Parte da solo a fine giri (parametro auto) e in qualsiasi momento con 'start' / 'toggle'
su /homing_cmd:
    ros2 run limo_wf tastiera                         # H = homing, S o spazio = stop
    ros2 topic pub --once /homing_cmd std_msgs/msg/String "{data: start}"
"""
import math
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener

from limo_wf.homing_logic import Homing, HomingParams, percorso_libero, IDLE, FATTO, ICP
from limo_wf.pianificatore import Mappa
from limo_wf import icp_scan

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
NUMERICI = ('gamma', 'k', 'h', 'v_max', 'w_max', 'v_min', 'pos_tol', 'yaw_tol_deg', 'k_rot',
            'e_fine', 'w_rot_max', 'v_trasla', 'k_trasla',
            'w_min', 'settle', 'stop_front', 'timeout', 'v_percorso', 'lookahead',
            'ang_ruota_deg', 'a_frenata', 'toll_percorso', 'toll_orienta_deg', 'a_max',
            'dw_max', 't_frenata', 'ricontrollo', 't_blocco', 'lunghezza', 'larghezza',
            'margine', 'margine_ricontrollo', 't_previsione', 't_icp')
INTERI = ('max_ripiani', 'max_correzioni', 'max_icp')
PIANO = ('r_hard', 'r_soft', 'r_rot', 'raggio_retro')     # parametri 'piano_<nome>'


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class HomingNode(Node):

    def __init__(self):
        super().__init__('homing')
        self.declare_parameter('auto', True)
        self.declare_parameter('retromarcia', False)
        self.declare_parameter('strategia', 'rotazione')
        self.declare_parameter('icp', True)       # ICP finale sulla scansione di partenza
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('controller_node', '/wall_follow_controller')
        self.declare_parameter('rate', 20.0)
        # dalla sezione 'robot' dei file dei topic (launch)
        self.declare_parameter('icr_x', 0.0)
        self.declare_parameter('actuator_lag', 0.0)
        self.declare_parameter('yaw_yield', 1.0)
        d = HomingParams()
        for n in NUMERICI:
            self.declare_parameter(n, float(getattr(d, n)))
        for n in INTERI:
            self.declare_parameter(n, int(getattr(d, n)))
        for n in PIANO:
            self.declare_parameter('piano_' + n, float(getattr(d.piano, n)))

        gp = self.get_parameter
        self.params = HomingParams(icr_x=float(gp('icr_x').value),
                                   lag=float(gp('actuator_lag').value),
                                   retromarcia=bool(gp('retromarcia').value),
                                   strategia=str(gp('strategia').value),
                                   icp=bool(gp('icp').value),
                                   **{n: float(gp(n).value) for n in NUMERICI},
                                   **{n: int(gp(n).value) for n in INTERI})
        for n in PIANO:
            setattr(self.params.piano, n, float(gp('piano_' + n).value))
        self.logic = Homing(self.params)
        self.auto = bool(gp('auto').value)
        self.map_frame = gp('map_frame').value
        self.odom_frame = gp('odom_frame').value
        self.base_frame = gp('base_frame').value
        self.controller = '/' + gp('controller_node').value.strip('/')
        self.dt = 1.0 / float(gp('rate').value)
        self.k_yaw = float(gp('yaw_yield').value)

        self.goal = None
        self.goal_da = None
        self.front, self.t_front = math.inf, None
        self.grid = None            # (array, info, contatore)
        self.n_map = 0
        self.mappa_cache = (None, None)
        self.passati = []           # pose dove il robot è stato (ogni 5 cm): spazio libero
        self.stato_prev = IDLE
        self.piano_pubblicato = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_status = self.create_publisher(String, 'homing_status', LATCHED)
        self.pub_percorso = self.create_publisher(Path, 'homing_percorso', LATCHED)
        self.pub_manovra = self.create_publisher(Path, 'homing_manovra', LATCHED)
        self.create_subscription(PoseStamped, 'start_pose', self.on_start_pose, LATCHED)
        self.create_subscription(Bool, 'laps_done', self.on_laps_done, LATCHED)
        self.create_subscription(String, 'homing_cmd', self.on_cmd, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.laser_tf = None        # (x, y, yaw) del laser in base_link
        self.scans = deque(maxlen=40)   # ultime scansioni: (stamp [s], punti in base_link)
        self.rif = None             # scansione di partenza: (punti, posa della partenza nel
                                    # frame del robot di quella scansione, goal di riferimento)
        self.icp_par = icp_scan.IcpParams()
        self.t_fermo = None         # istante in cui il robot si è fermato prima dell'ICP
        self.rif_attesa = None
        self.create_subscription(OccupancyGrid, 'map', self.on_map, LATCHED)
        self.create_subscription(Float32, 'yaw_yield_estimate', self.on_yield, 10)
        self.set_cli = self.create_client(SetParameters, f'{self.controller}/set_parameters')
        self.add_on_set_parameters_callback(self.on_param_change)
        self.create_timer(self.dt, self.on_timer)
        self.status('idle')
        self.get_logger().info(
            f'homing pronto: percorso sulla mappa + aggancio di Aicardi (gamma {self.params.gamma}, '
            f'k {self.params.k}, ' + ('h 0 e rotazione finale sul posto' if self.params.strategia == 'rotazione'
                                      else f'h {self.params.h}, posa completa') + '); punto di controllo a x = '
            f'{self.params.icr_x:.3f} m; retromarcia {"ammessa vicino" if self.params.retromarcia else "vietata"}; '
            f'partenza automatica a fine giri {"accesa" if self.auto else "spenta"}')

    # ------------------------------------------------------------------ ingressi
    def on_start_pose(self, msg: PoseStamped):
        if self.logic.active:
            return          # l'obiettivo resta quello con cui la manovra è partita
        p = msg.pose.position
        self.goal = (p.x, p.y, yaw_from_quat(msg.pose.orientation))
        self.goal_da = 'lap_counter'
        self.get_logger().info(f'posa di partenza: ({p.x:.2f}, {p.y:.2f}) m, '
                               f'{math.degrees(self.goal[2]):.0f}°')
        self.prendi_riferimento(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9)

    def prendi_riferimento(self, t_goal):
        """Scansione di riferimento per l'ICP: quella più vicina all'istante della posa di
        partenza, presa con il robot sulla partenza (posa SLAM della scansione entro 3 cm e 2°
        dalla partenza). Se la partenza viene ripubblicata uguale, il riferimento resta."""
        if self.rif is not None and self.rif[2] is not None and all(
                abs(a - b) < 1e-3 for a, b in zip(self.rif[2], self.goal)):
            return
        if not self.scans:
            self.rif = None
            self.rif_attesa = t_goal      # la prossima scansione, se il robot è ancora lì
            return
        t, pts = min(self.scans, key=lambda s: abs(s[0] - t_goal))
        self.salva_riferimento(t, pts)

    def salva_riferimento(self, t, pts):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame,
                                                 Time(nanoseconds=int(t * 1e9)))
            q = tf.transform
            ps = (q.translation.x, q.translation.y, yaw_from_quat(q.rotation))
        except Exception:   # noqa: BLE001
            ps = self.goal                # TF non più nel buffer: si assume la partenza
        # partenza nel frame del robot della scansione: D = ps^-1 ∘ goal
        D = icp_scan.componi(icp_scan.inversa(ps), self.goal)
        if math.hypot(D[0], D[1]) > 0.03 or abs(D[2]) > math.radians(2.0):
            self.get_logger().warn(f'scansione di riferimento non sulla partenza ({100 * math.hypot(D[0], D[1]):.1f} cm, '
                                   f'{math.degrees(D[2]):+.1f}°): ICP finale spento per questa partenza')
            self.rif = (None, None, self.goal)
            self.rif_attesa = None
            return
        self.rif = (pts, D, self.goal)
        self.rif_attesa = None
        self.get_logger().info(f'scansione di riferimento per l\'ICP: {len(pts)} punti')

    def on_laps_done(self, msg: Bool):
        if msg.data and self.auto and not self.logic.active:
            self.avvia('giri completati')

    def on_cmd(self, msg: String):
        c = msg.data.strip().lower()
        if c == 'toggle':
            c = 'stop' if self.logic.active else 'start'
        if c == 'start' and not self.logic.active:
            self.avvia('richiesta da tastiera')
        elif c == 'stop':
            self.interrompi('fermato da tastiera')

    def on_scan(self, msg: LaserScan):
        if self.laser_tf is None:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, msg.header.frame_id, Time())
            except Exception:   # noqa: BLE001
                return
            t = tf.transform
            self.laser_tf = (t.translation.x, t.translation.y, yaw_from_quat(t.rotation))
        t_scan = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.scans.append((t_scan, icp_scan.punti_scan(
            msg.ranges, msg.angle_min, msg.angle_increment, self.laser_tf, msg.range_min,
            msg.range_max, self.icp_par.portata_max)))
        if getattr(self, 'rif_attesa', None) is not None and self.goal is not None:
            self.salva_riferimento(*self.scans[-1])
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + msg.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.02)) & (r < msg.range_max)
        lx, ly, lth = self.laser_tf
        x = lx + r[ok] * np.cos(a[ok] + lth)
        y = ly + r[ok] * np.sin(a[ok] + lth)
        m = (x > 0.0) & (np.abs(y) <= self.params.larghezza / 2 + 0.03)
        self.front = float(x[m].min()) if m.any() else math.inf
        self.t_front = self.now_s()

    def on_map(self, msg: OccupancyGrid):
        i = msg.info
        self.n_map += 1
        self.grid = (np.asarray(msg.data, dtype=np.int8).reshape(i.height, i.width),
                     (i.resolution, i.origin.position.x, i.origin.position.y), self.n_map)

    def on_yield(self, msg: Float32):
        if 0.3 < msg.data < 1.5:
            self.k_yaw = float(msg.data)

    def on_param_change(self, params):
        for prm in params:
            if prm.name == 'auto':
                self.auto = bool(prm.value)
            elif prm.name == 'retromarcia':
                self.params.retromarcia = bool(prm.value)
            elif prm.name == 'strategia':
                self.params.strategia = str(prm.value)
            elif prm.name == 'icr_x':
                self.params.icr_x = float(prm.value)
            elif prm.name == 'actuator_lag':
                self.params.lag = float(prm.value)
            elif prm.name in NUMERICI:
                setattr(self.params, prm.name, float(prm.value))
            elif prm.name in INTERI:
                setattr(self.params, prm.name, int(prm.value))
            elif prm.name.startswith('piano_') and prm.name[6:] in PIANO:
                setattr(self.params.piano, prm.name[6:], float(prm.value))
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ utilità
    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def pose(self, frame=None):
        try:
            tf = self.tf_buffer.lookup_transform(frame or self.map_frame, self.base_frame, Time())
        except Exception:   # noqa: BLE001 — qualunque errore della TF vuol dire "non ancora"
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, yaw_from_quat(q)

    def mappa(self):
        """Mappa con le distanze dagli ostacoli, ricalcolata solo se è arrivata una mappa nuova
        (o è cambiata la partenza, il cui ingombro è libero per definizione)."""
        if self.grid is None:
            return None
        g, info, n = self.grid
        chiave = (n, self.logic.goal)
        if self.mappa_cache[1] != chiave:
            t0 = time.monotonic()
            liberi = ([self.logic.goal] if self.logic.goal else []) + self.passati
            self.mappa_cache = (Mappa(g, info, self.params.piano.r_max, liberi,
                                      self.params.piano), chiave)
            self.get_logger().info(f'mappa {g.shape[1]} x {g.shape[0]} celle da {info[0]:.3f} m, '
                                   f'distanze dagli ostacoli in {1000 * (time.monotonic() - t0):.0f} ms')
        return self.mappa_cache[0]

    def verifica(self, pose_prev, margine=None, solo_occupato=False):
        """Ingombro libero lungo le pose previste: occupato e zone ignote sono ostacoli
        (solo_occupato: solo le celle viste occupate)."""
        m = self.mappa()
        if m is None:
            return True
        return percorso_libero(m.grid if solo_occupato else m.ostacoli, (m.res, m.x0, m.y0),
                               pose_prev, self.params, margine=margine)

    def controllore(self, enabled: bool):
        if not self.set_cli.service_is_ready():
            self.get_logger().warn(f'{self.controller}/set_parameters non disponibile')
            return
        req = SetParameters.Request()
        req.parameters = [Parameter(name='enabled', value=ParameterValue(
            type=ParameterType.PARAMETER_BOOL, bool_value=enabled))]
        self.set_cli.call_async(req)

    def publish(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub.publish(t)

    def status(self, s: str):
        self.pub_status.publish(String(data=s))

    def path_msg(self, punti):
        msg = Path()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for pt in punti:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(pt[0]), float(pt[1])
            th = float(pt[2]) if len(pt) > 2 else 0.0
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
            msg.poses.append(ps)
        return msg

    def pubblica_piano(self):
        piano = self.logic.piano
        if piano is None or piano is self.piano_pubblicato:
            return
        self.piano_pubblicato = piano
        self.pub_percorso.publish(self.path_msg(piano.percorso))
        self.pub_manovra.publish(self.path_msg(piano.manovra))

    def misura_icp(self):
        """Posa attuale di base_link nel frame della partenza, dall'ICP fra la scansione di
        partenza e l'ultima presa da fermo; None se manca qualcosa."""
        if self.rif is None or self.rif[0] is None or not self.scans:
            return None
        t, pts = self.scans[-1]
        if self.t_fermo is None or t < self.t_fermo + 0.25:
            return None                   # scansione presa prima di fermarsi
        r = icp_scan.icp(self.rif[0], pts, self.icp_par)
        # dal frame del robot della scansione di riferimento a quello della partenza: D^-1 ∘ T
        r.T = icp_scan.componi(icp_scan.inversa(self.rif[1]), r.T)
        return r

    # ------------------------------------------------------------------ manovra
    def avvia(self, perche: str):
        if self.goal is None:
            self.get_logger().warn(f'{perche}, ma la posa di partenza non è nota: niente homing')
            return
        self.logic.start(self.goal)
        # stato prima dello spegnimento del controllore: lap_counter deve sapere che lo
        # spegne l'homing
        self.status(self.logic.state)
        self.stato_prev = self.logic.state
        self.controllore(False)        # da qui comanda solo l'homing
        p = self.pose()
        e = f', a {self.logic.errori(p)[0]:.2f} m dalla partenza' if p else ''
        self.get_logger().info(f'{perche}: homing verso la partenza ({self.goal_da}){e}')

    def interrompi(self, perche: str):
        if not self.logic.active:
            return
        self.logic.stop()
        self.publish(0.0, 0.0)
        self.get_logger().info(perche)
        self.status('interrotto')
        self.stato_prev = IDLE

    def on_timer(self):
        p = self.pose()
        if self.goal is None and p is not None:
            self.goal, self.goal_da = p, 'prima posa vista'
            self.get_logger().info(f'posa di partenza provvisoria (prima posa vista): '
                                   f'({p[0]:.2f}, {p[1]:.2f}) m, {math.degrees(p[2]):.0f}°')
            self.prendi_riferimento(self.now_s())
        if p is not None and (not self.passati or math.hypot(
                p[0] - self.passati[-1][0], p[1] - self.passati[-1][1]) > 0.05):
            self.passati.append(p)
        if not self.logic.active:
            return
        if p is None:
            self.publish(0.0, 0.0)
            return
        front = self.front if self.t_front and self.now_s() - self.t_front < 0.5 else 0.0
        t0 = time.monotonic()
        # il robot è fermo da quando entra in assesta (comandi nulli, poi l'ICP)
        if self.logic.state in ('assesta', ICP):
            if self.t_fermo is None:
                self.t_fermo = self.now_s()
        else:
            self.t_fermo = None
        v, w = self.logic.update(p, self.dt, front, self.mappa, self.verifica,
                                 self.misura_icp if self.params.icp else None,
                                 self.pose(self.odom_frame))
        durata = time.monotonic() - t0
        for ev in self.logic.eventi:
            self.get_logger().info(ev)
        self.logic.eventi.clear()
        if durata > 0.1:
            self.get_logger().info(f'(pianificazione in {1000 * durata:.0f} ms)')
        self.pubblica_piano()
        st = self.logic.state
        if st != self.stato_prev:
            extra = ''
            if st == 'aicardi':
                extra = ' (in avanti)' if self.logic.verso > 0 else ' (in retromarcia)'
            self.get_logger().info(f'fase: {st}{extra}')
            self.status(st)
            self.stato_prev = st
        if self.logic.active:
            self.publish(v, w / max(self.k_yaw, 0.3))
            return
        # manovra finita
        self.publish(0.0, 0.0)
        e, e_yaw = self.logic.last
        if st == FATTO:
            self.get_logger().info(f'homing completato in {self.logic.t:.1f} s: errore '
                                   f'{e * 100:.1f} cm e {math.degrees(e_yaw):+.1f}° '
                                   + ('(secondo lo SLAM)' if not self.logic.dopo_icp else
                                      '(secondo l\'odometria, rispetto alla partenza misurata dall\'ICP)'))
            if self.logic.icp_ultimo is not None:
                ei, yi = self.logic.icp_ultimo
                self.get_logger().info(f'errore secondo l\'ICP (ultima misura): {ei * 100:.1f} cm e '
                                       f'{math.degrees(yi):+.2f}°')
        else:
            self.get_logger().warn(f'homing non riuscito ({st}) dopo {self.logic.t:.0f} s: errore '
                                   f'{e * 100:.1f} cm e {math.degrees(e_yaw):+.1f}°')
        self.stato_prev = IDLE


def main():
    rclpy.init()
    node = HomingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
