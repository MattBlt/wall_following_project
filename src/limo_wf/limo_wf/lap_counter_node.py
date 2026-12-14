#!/usr/bin/env python3
"""lap_counter — fa partire il giro, conta i giri e ferma il robot dopo `laps` giri.

Legge:      TF map -> base_link (posa corretta dallo SLAM)
            /parameter_events (per accorgersi di un'abilitazione/disabilitazione a mano)
            homing_status (std_msgs/String, latched): durante l'homing le accensioni e gli
                        spegnimenti del controllore sono dell'homing, non si contano giri
Pubblica:   laps_completed (std_msgs/Int32), a ogni giro
            start_pose (geometry_msgs/PoseStamped, latched): la posa di partenza in map
            laps_done (std_msgs/Bool, latched): false alla partenza, true quando ha fermato
                        il robot dopo l'ultimo giro (fa partire l'homing)
Comanda:    <controller_node>/set_parameters  enabled = true / false

Il controllore non sa niente di giri e di posa globale (il wall following segue la
parete che vede): partenza, conteggio e arresto stanno qui. Sul controllore questo
nodo fa solo ciò che si farebbe a mano con `ros2 param set ... enabled true/false`.

Uso:
    ros2 launch limo_wf_bringup sim.launch.py laps:=3     # parte da solo e si ferma dopo 3 giri
    ros2 param set /lap_counter laps 3                     # (ri)parte da fermo, oppure cambia
                                                           # il numero di giri a robot in moto
    ros2 param set /wall_follow_controller enabled true    # partenza a mano: conta con il laps attuale
laps = 0 al lancio: nessuna partenza automatica (come prima).

Partenza automatica: appena esiste la TF map -> base_link (cioè lo SLAM ha elaborato la
prima scansione) e il controllore risponde, si aspettano `start_delay` secondi, si fissa
il traguardo sulla posa attuale e si abilita il controllore.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import (Parameter, ParameterEvent, ParameterType, ParameterValue,
                                SetParametersResult)
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import Bool, Int32, String
from tf2_ros import Buffer, TransformListener

from limo_wf.lap_counter_logic import LapCounter, LapParams

FERMO, ATTESA, GIRO = 'fermo', 'attesa', 'giro'
HOMING_FERMO = ('idle', 'fatto', 'fallito', 'interrotto')   # ogni altro stato: homing in corso

# latched: chi si iscrive dopo (homing lanciato in ritardo) riceve l'ultimo valore
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LapCounterNode(Node):

    def __init__(self):
        super().__init__('lap_counter')
        self.declare_parameter('laps', 0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('controller_node', '/wall_follow_controller')
        self.declare_parameter('leave_radius', 1.5)
        self.declare_parameter('capture_radius', 0.5)
        self.declare_parameter('min_hysteresis', 0.02)
        self.declare_parameter('turn_margin_deg', 57.3)
        self.declare_parameter('start_delay', 2.0)
        self.declare_parameter('rate', 10.0)

        gp = self.get_parameter
        self.params = LapParams(laps=int(gp('laps').value),
                                leave_radius=float(gp('leave_radius').value),
                                capture_radius=float(gp('capture_radius').value),
                                min_hysteresis=float(gp('min_hysteresis').value),
                                turn_margin=math.radians(float(gp('turn_margin_deg').value)))
        self.counter = LapCounter(self.params)
        self.map_frame = gp('map_frame').value
        self.base_frame = gp('base_frame').value
        self.start_delay = float(gp('start_delay').value)
        self.controller = '/' + gp('controller_node').value.strip('/')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(Int32, 'laps_completed', 10)
        self.pub_start = self.create_publisher(PoseStamped, 'start_pose', LATCHED)
        self.pub_done = self.create_publisher(Bool, 'laps_done', LATCHED)
        self.create_subscription(ParameterEvent, '/parameter_events', self.on_param_event, 10)
        self.create_subscription(String, 'homing_status', self.on_homing_status, LATCHED)
        self.set_cli = self.create_client(SetParameters, f'{self.controller}/set_parameters')
        self.add_on_set_parameters_callback(self.on_param_change)
        self.create_timer(1.0 / float(gp('rate').value), self.on_timer)

        self.stato = FERMO
        self.da_abilitare = False      # in ATTESA: True = partenza nostra, False = abilitato a mano
        self.t_pronto = None           # primo istante con TF e servizio disponibili
        self.t_avviso = None
        self.atteso_off = False        # la prossima disabilitazione l'abbiamo chiesta noi
        self.homing = False            # homing in corso: il controllore lo comanda lui

        if self.params.laps > 0:
            self.get_logger().info(f'lap_counter: partenza automatica per {self.params.laps} giri '
                                   f'appena lo SLAM e il controllore sono pronti')
            self.richiedi_partenza(abilita=True)
        else:
            self.get_logger().info('lap_counter: nessuna partenza automatica (laps = 0). Partire con '
                                   '"ros2 param set /lap_counter laps N" o abilitando il controllore')

    # ------------------------------------------------------------------ parametri
    def on_param_change(self, params):
        for prm in params:
            if prm.name == 'laps':
                n = int(prm.value)
                if n < 0:
                    return SetParametersResult(successful=False, reason='laps deve essere >= 0')
                self.params.laps = n
                if self.stato == GIRO:
                    self.get_logger().info(f'giri richiesti -> {n or "nessun limite"} '
                                           f'(fatti finora: {self.counter.count})')
                    if 0 < n <= self.counter.count:
                        self.fine()
                elif n > 0:
                    self.get_logger().info(f'giri richiesti -> {n}: partenza')
                    self.richiedi_partenza(abilita=True)
            elif prm.name in ('leave_radius', 'capture_radius', 'min_hysteresis'):
                setattr(self.params, prm.name, float(prm.value))
            elif prm.name == 'turn_margin_deg':
                self.params.turn_margin = math.radians(float(prm.value))
            elif prm.name == 'start_delay':
                self.start_delay = float(prm.value)
        return SetParametersResult(successful=True)

    def on_homing_status(self, msg: String):
        attivo = msg.data not in HOMING_FERMO
        if attivo and not self.homing and self.stato != FERMO:
            self.get_logger().info(f'homing richiesto dopo {self.counter.count} giri: '
                                   f'conteggio interrotto')
            self.counter.reset()
            self.stato = FERMO
        self.homing = attivo

    def on_param_event(self, ev: ParameterEvent):
        """Abilitazioni e disabilitazioni fatte da altri (a mano, da terminale)."""
        if ev.node != self.controller or self.homing:
            return
        # solo changed_parameters: i new_parameters arrivano quando il controllore dichiara
        # i parametri all'avvio e venivano letti come una disabilitazione fatta a mano
        for prm in ev.changed_parameters:
            if prm.name != 'enabled':
                continue
            enabled = bool(prm.value.bool_value)
            if enabled and self.stato == FERMO:
                self.get_logger().info('controllore abilitato a mano: conto i giri da qui')
                self.richiedi_partenza(abilita=False)
            elif not enabled:
                if self.atteso_off:
                    self.atteso_off = False
                elif self.stato != FERMO:
                    self.get_logger().info(f'controllore disabilitato a mano dopo '
                                           f'{self.counter.count} giri: conteggio interrotto')
                    self.counter.reset()
                    self.stato = FERMO

    # ------------------------------------------------------------------ partenza
    def richiedi_partenza(self, abilita: bool):
        self.counter.reset()
        self.stato = ATTESA
        self.da_abilitare = abilita
        self.t_pronto = None
        self.t_avviso = None

    def pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except Exception:   # noqa: BLE001 — qualunque errore della TF vuol dire "non ancora"
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, yaw_from_quat(q)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_timer(self):
        if self.stato == ATTESA:
            self.passo_attesa()
        elif self.stato == GIRO:
            self.passo_giro()

    def passo_attesa(self):
        p = self.pose()
        servizio = self.set_cli.service_is_ready() or not self.da_abilitare
        if p is None or not servizio:
            self.t_pronto = None
            t = self.now_s()
            if self.t_avviso is None or t - self.t_avviso > 5.0:
                manca = []
                if p is None:
                    manca.append(f'TF {self.map_frame} -> {self.base_frame} (SLAM acceso?)')
                if not servizio:
                    manca.append(f'{self.controller}/set_parameters')
                self.get_logger().info('in attesa di: ' + ', '.join(manca))
                self.t_avviso = t
            return
        if self.da_abilitare:
            if self.t_pronto is None:
                self.t_pronto = self.now_s()
            if self.now_s() - self.t_pronto < self.start_delay:
                return
        self.counter.start_at(*p)
        self.stato = GIRO
        self.pubblica_partenza(p)
        self.pub_done.publish(Bool(data=False))
        self.get_logger().info(
            f'partenza in ({p[0]:.2f}, {p[1]:.2f}) m, {math.degrees(p[2]):.0f}° (frame {self.map_frame}): '
            f'giri richiesti {self.params.laps or "nessun limite"}')
        if self.da_abilitare:
            self.imposta_controllore(True)

    # ------------------------------------------------------------------ conteggio
    def passo_giro(self):
        p = self.pose()
        if p is None:
            return
        evento = self.counter.update(*p)
        if evento is None:
            return
        self.pub.publish(Int32(data=self.counter.count))
        if evento == 'lap':
            self.get_logger().info(f'giro {self.counter.count}'
                                   + (f' di {self.params.laps}' if self.params.laps else '')
                                   + ' completato')
        else:
            self.fine()

    def fine(self):
        p = self.pose()
        dove = (f' a {self.counter.distance(p[0], p[1]):.2f} m dalla partenza' if p else '')
        self.get_logger().info(f'giro {self.counter.count} di {self.params.laps} completato: '
                               f'robot fermato{dove}')
        self.counter.done = True
        self.stato = FERMO
        self.imposta_controllore(False)
        self.pub_done.publish(Bool(data=True))

    def pubblica_partenza(self, p):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose.position.x, msg.pose.position.y = float(p[0]), float(p[1])
        msg.pose.orientation.z = math.sin(p[2] / 2.0)
        msg.pose.orientation.w = math.cos(p[2] / 2.0)
        self.pub_start.publish(msg)

    def imposta_controllore(self, enabled: bool):
        if not self.set_cli.service_is_ready():
            self.get_logger().error(f'{self.controller}/set_parameters non disponibile: usare '
                                    f'ros2 param set {self.controller} enabled {str(enabled).lower()}')
            return
        if not enabled:
            self.atteso_off = True
        req = SetParameters.Request()
        req.parameters = [Parameter(name='enabled', value=ParameterValue(
            type=ParameterType.PARAMETER_BOOL, bool_value=enabled))]
        fut = self.set_cli.call_async(req)

        def esito(f):
            try:
                ok = f.result().results[0].successful
            except Exception as e:   # noqa: BLE001
                ok, e_txt = False, str(e)
            else:
                e_txt = f.result().results[0].reason
            if not ok:
                self.get_logger().error(f'impostazione di enabled={enabled} rifiutata: {e_txt}')
        fut.add_done_callback(esito)


def main():
    rclpy.init()
    node = LapCounterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
