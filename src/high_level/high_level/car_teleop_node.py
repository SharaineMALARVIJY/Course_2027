"""Téléopération clavier de Sorbonne1."""

import math
import sys

from ackermann_msgs.msg import AckermannDrive
import click
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


AJUSTEMENT_VITESSE = 0.05
AJUSTEMENT_DIRECTION = 0.5

FLECHES = {
    '\x1b[A': (1, 0), '\x1bOA': (1, 0),
    '\x1b[B': (-1, 0), '\x1bOB': (-1, 0),
    '\x1b[D': (0, 1), '\x1bOD': (0, 1),
    '\x1b[C': (0, -1), '\x1bOC': (0, -1),
}


class CarTeleopNode(Node):
    """Publier les consignes incrémentales produites par le clavier."""

    def __init__(self):
        super().__init__('car_teleop_node')
        topic = self.declare_parameter('topic_name', '/cmd_ackermann').value
        self.pas_vitesse = self.declare_parameter('linear_speed_increment', 0.5).value
        self.pas_direction = self.declare_parameter('steering_angle_increment_deg', 20.0).value
        self.commandes = self.create_publisher(AckermannDrive, topic, 1)
        self.vitesse = 0.0
        self.direction = 0.0

    def publier(self):
        self.commandes.publish(AckermannDrive(
            speed=self.vitesse,
            steering_angle=math.radians(self.direction),
        ))
        click.echo(f'Vitesse {self.vitesse:+.3f} m/s | Direction {self.direction:+.2f}°')

    def arreter(self):
        self.vitesse = 0.0
        self.direction = 0.0
        self.publier()

    def afficher_pas(self):
        click.echo(f'Pas vitesse {self.pas_vitesse:g} m/s | Pas direction {self.pas_direction:g}°')

    def lire_clavier(self):
        click.echo(f'Téléopération clavier sur {self.commandes.topic_name}')
        self.afficher_pas()
        click.echo('↑/↓ Vitesse   ←/→ Direction   s Stop   q Quitter')
        click.echo('w/x Pas vitesse +/−   e/c Pas direction +/−')

        # getchar restaure le terminal avant chaque mise à jour affichée par echo.
        while rclpy.ok():
            touche = click.getchar()
            if touche == 'q':
                break
            if touche == 's':
                self.arreter()
            elif touche in FLECHES:
                vitesse, direction = FLECHES[touche]
                self.vitesse = round(self.vitesse + vitesse * self.pas_vitesse, 10)
                self.direction = round(self.direction + direction * self.pas_direction, 10)
                self.publier()
            elif touche in ('w', 'x'):
                delta = AJUSTEMENT_VITESSE if touche == 'w' else -AJUSTEMENT_VITESSE
                self.pas_vitesse = max(AJUSTEMENT_VITESSE, round(self.pas_vitesse + delta, 10))
                self.afficher_pas()
            elif touche in ('e', 'c'):
                delta = AJUSTEMENT_DIRECTION if touche == 'e' else -AJUSTEMENT_DIRECTION
                self.pas_direction = max(AJUSTEMENT_DIRECTION, round(self.pas_direction + delta, 10))
                self.afficher_pas()


def main(args=None):
    if not sys.stdin.isatty():
        click.echo('Lance car_teleop dans un terminal interactif (ssh -t à distance).', err=True)
        return 2

    # Laisser le clavier gérer Ctrl+C pour pouvoir publier le neutre avant la fermeture ROS.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    noeud = None
    try:
        noeud = CarTeleopNode()
        if not (math.isfinite(noeud.pas_vitesse) and noeud.pas_vitesse >= AJUSTEMENT_VITESSE
                and math.isfinite(noeud.pas_direction) and noeud.pas_direction >= AJUSTEMENT_DIRECTION):
            click.echo('Pas minimums : 0,05 m/s et 0,5°. Les pas doivent être finis.', err=True)
            return 2
        try:
            noeud.lire_clavier()
        except (KeyboardInterrupt, EOFError, click.Abort):
            click.echo('Arrêt demandé.')
        finally:
            noeud.arreter()
            noeud.commandes.wait_for_all_acked(Duration(seconds=0.2))
    finally:
        if noeud is not None:
            noeud.destroy_node()
        rclpy.try_shutdown()
    return 0
