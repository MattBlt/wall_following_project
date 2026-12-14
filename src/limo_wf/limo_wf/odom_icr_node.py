#!/usr/bin/env python3
"""odom_icr — aggiunge all'odometria delle ruote la velocità laterale del robot a slittamento.

L'odometria si calcola dagli encoder con il modello del differential drive: v = (vR + vL)/2,
w = (vR - vL)/L, e velocità laterale ASSUNTA nulla (gli encoder non la misurano). Per il
LIMO, skid-steer, il punto che non scivola di lato non è base_link ma il centro di rotazione
P, icr_x davanti (identificato dalle bag: 0.098 m in Gazebo, ~0.085 m sul robot). Il vincolo
anolonomo vale in P:

    v_P,y = v_y + w * icr_x = 0   =>   v_y = -icr_x * w

Senza questa correzione, in una rotazione sul posto l'EKF crede base_link fermo mentre gira
su un cerchio di raggio icr_x attorno a P: nella prova di homing del 10/12 (145° sul posto)
la posa stimata si è spostata di ~20 cm, e lo SLAM non l'ha recuperata.

Come w si usa quella del giroscopio, non quella delle ruote: negli skid-steer la w degli
encoder sovrastima la rotazione vera (resa in rotazione ~0.78 in Gazebo, ~0.89 sul robot).

Legge:      odom_in  (nav_msgs/Odometry) odometria delle ruote (odom_noisy in Gazebo, /odom sul robot)
            imu      (sensor_msgs/Imu)   giroscopio
Pubblica:   odom_out (nav_msgs/Odometry) stessa odometria con twist.linear.y = -icr_x * w_gyro
            e la sua varianza; è l'ingresso dell'EKF.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class OdomIcr(Node):

    def __init__(self):
        super().__init__('odom_icr')
        self.declare_parameter('icr_x', 0.0)
        self.declare_parameter('sigma_w', 0.02)     # [rad/s] incertezza della w del giroscopio
        self.declare_parameter('sigma_vx_min', 0.005)   # [m/s] se il driver dà covarianza 0
        self.icr_x = float(self.get_parameter('icr_x').value)
        self.sigma_w = float(self.get_parameter('sigma_w').value)
        self.sigma_vx_min = float(self.get_parameter('sigma_vx_min').value)
        self.w_gyro = None
        self.pub = self.create_publisher(Odometry, 'odom_out', 10)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom_in', self.on_odom, 10)
        self.get_logger().info(
            f'odom_icr: v_y = -{self.icr_x:.3f} m * w_gyro (vincolo anolonomo nel centro di rotazione)')

    def on_imu(self, msg: Imu):
        self.w_gyro = msg.angular_velocity.z

    def on_odom(self, msg: Odometry):
        w = self.w_gyro if self.w_gyro is not None else msg.twist.twist.angular.z
        msg.twist.twist.linear.y = -self.icr_x * w
        cov = list(msg.twist.covariance)
        if cov[0] <= 0.0:
            cov[0] = self.sigma_vx_min ** 2
        cov[7] = max(cov[7], 0.0) + (self.icr_x * self.sigma_w) ** 2 + 1e-6
        msg.twist.covariance = cov
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = OdomIcr()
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
