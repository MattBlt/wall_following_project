#!/usr/bin/env python3
"""tastiera — comandi da tastiera per il robot, in un terminale a parte.

    ros2 run limo_wf tastiera

    H         homing: torna alla posa di partenza (di nuovo H: interrompe)
    S, spazio stop: ferma l'homing e il wall following
    Q         esce

Pubblica 'toggle' / 'stop' su /homing_cmd (std_msgs/String); con lo stop disabilita anche il
controllore del wall following. Legge i tasti uno alla volta senza Invio (terminale in modo
raw), quindi va lanciato in un terminale vero: non funziona dentro un ros2 launch.
Sul robot via SSH conviene lanciarlo sul PC: arriva al robot come gli altri messaggi.
"""
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import String

AIUTO = 'H = homing (di nuovo H: interrompe)   S/spazio = stop   Q = esci'


class Tastiera(Node):

    def __init__(self):
        super().__init__('tastiera')
        self.declare_parameter('controller_node', '/wall_follow_controller')
        ctrl = '/' + self.get_parameter('controller_node').value.strip('/')
        self.pub = self.create_publisher(String, '/homing_cmd', 10)
        self.set_cli = self.create_client(SetParameters, f'{ctrl}/set_parameters')

    def homing(self):
        self.pub.publish(String(data='toggle'))
        self.get_logger().info('H: homing (o interruzione, se era in corso)')

    def stop(self):
        self.pub.publish(String(data='stop'))
        if self.set_cli.service_is_ready():
            req = SetParameters.Request()
            req.parameters = [Parameter(name='enabled', value=ParameterValue(
                type=ParameterType.PARAMETER_BOOL, bool_value=False))]
            self.set_cli.call_async(req)
        self.get_logger().info('stop: homing e wall following fermati')


def main():
    if not sys.stdin.isatty():
        print('tastiera: serve un terminale interattivo (ros2 run limo_wf tastiera)')
        return
    rclpy.init()
    node = Tastiera()
    vecchio = termios.tcgetattr(sys.stdin)
    print(AIUTO)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            pronto, _, _ = select.select([sys.stdin], [], [], 0.05)
            if not pronto:
                continue
            c = sys.stdin.read(1).lower()
            if c == 'h':
                node.homing()
            elif c in ('s', ' '):
                node.stop()
            elif c == 'q':
                break
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, vecchio)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
