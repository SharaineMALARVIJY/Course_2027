#!/usr/bin/env python3

import threading

import rclpy
from rclpy.node import Node

from ackermann_msgs.msg import AckermannDrive
from std_msgs.msg import Bool


class SimpleReactiveDirectionRecoveryMux(Node):
    """
    Mux Ackermann minimal pour simple reactive + recovery mauvais sens.

    Entrees:
      - /cmd_ackermann_reactive : commande normale du node simple_reactive
      - /cmd_ackermann_direction_recovery : commande recovery camera quand la voiture est a l'envers
      - /direction_recovery_enable : Bool, True = la recovery mauvais sens prend le controle

    Sortie:
      - /cmd_ackermann : commande finale envoyee a la voiture

    Priorite:
      0) STOP tant que l'utilisateur n'a pas appuye sur Entree
      1) direction recovery si /direction_recovery_enable == True
      2) simple reactive sinon
      3) STOP si aucune commande simple reactive recue

    Important:
      - La voiture ne demarre pas tant que Entree n'a pas ete appuye dans le terminal.
      - La recovery garde le controle meme si elle publie speed=0 et steering_angle=0,
        tant que /direction_recovery_enable reste a True.
      - Quand /direction_recovery_enable repasse a False, le mux rend directement
        la main a simple_reactive.
      - Pas de timeout, pas de Nav2, pas de teleop: seulement 2 entrees.
    """

    def __init__(self):
        super().__init__("simple_reactive_direction_recovery_mux")

        self.declare_parameter("reactive_topic", "/cmd_ackermann_reactive")
        self.declare_parameter("direction_recovery_topic", "/cmd_ackermann_direction_recovery")
        self.declare_parameter("direction_recovery_enable_topic", "/direction_recovery_enable")
        self.declare_parameter("output_topic", "/cmd_ackermann")
        self.declare_parameter("publish_rate_hz", 50.0)

        # Si True, le mux attend Entree avant de laisser passer les commandes
        self.declare_parameter("wait_for_enter", True)

        self.reactive_cmd = None
        self.direction_recovery_cmd = AckermannDrive()
        self.direction_recovery_enabled = False

        self.started = not bool(self.get_parameter("wait_for_enter").value)

        self.pub = self.create_publisher(
            AckermannDrive,
            str(self.get_parameter("output_topic").value),
            10,
        )

        self.create_subscription(
            AckermannDrive,
            str(self.get_parameter("reactive_topic").value),
            self.reactive_callback,
            10,
        )

        self.create_subscription(
            AckermannDrive,
            str(self.get_parameter("direction_recovery_topic").value),
            self.direction_recovery_callback,
            10,
        )

        self.create_subscription(
            Bool,
            str(self.get_parameter("direction_recovery_enable_topic").value),
            self.direction_recovery_enable_callback,
            10,
        )

        rate = float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(1.0 / max(rate, 1.0), self.timer_callback)

        if not self.started:
            self.get_logger().warn("En attente: appuie sur ENTREE pour demarrer la voiture.")
            threading.Thread(target=self.wait_for_enter_thread, daemon=True).start()
        else:
            self.get_logger().info("Demarrage direct: wait_for_enter=False")

    def wait_for_enter_thread(self):
        try:
            input()
            self.started = True
            self.get_logger().info("ENTREE detectee: demarrage autorise.")
        except Exception as e:
            self.get_logger().error(f"Erreur attente ENTREE: {e}")

    def select_command(self):
        if not self.started:
            return AckermannDrive()

        if self.direction_recovery_enabled:
            return self.direction_recovery_cmd

        if self.reactive_cmd is not None:
            return self.reactive_cmd

        return AckermannDrive()

    def timer_callback(self):
        self.pub.publish(self.select_command())

    def reactive_callback(self, msg):
        self.reactive_cmd = msg

    def direction_recovery_callback(self, msg):
        self.direction_recovery_cmd = msg

    def direction_recovery_enable_callback(self, msg):
        self.direction_recovery_enabled = bool(msg.data)

    def stop(self):
        self.pub.publish(AckermannDrive())


def main(args=None):
    rclpy.init(args=args)
    node = SimpleReactiveDirectionRecoveryMux()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
