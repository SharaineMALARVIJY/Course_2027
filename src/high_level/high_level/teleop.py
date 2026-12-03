"""Téléopération clavier de Sorbonne1."""

import math
import sys
import threading
import time

from ackermann_msgs.msg import AckermannDrive
import click
from low_level.msg import Stm32Telemetry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


AJUSTEMENT_VITESSE = 0.05
AJUSTEMENT_DIRECTION = 0.5
BRAQUAGE_MAX_DEG = 30.0
VITESSE_MIN_M_S = -4.0
VITESSE_MAX_M_S = 20.0
PERIODE_COMMANDE_S = 0.05
PERIODE_AFFICHAGE_S = 1.0
FRAICHEUR_VITESSE_S = 0.15
SEUIL_FREIN_M_S = 0.035
CONSIGNE_FREIN_M_S = -0.01

FLECHES = {
    '\x1b[A': (1, 0), '\x1bOA': (1, 0),
    '\x1b[B': (-1, 0), '\x1bOB': (-1, 0),
    '\x1b[D': (0, 1), '\x1bOD': (0, 1),
    '\x1b[C': (0, -1), '\x1bOC': (0, -1),
}


class Teleop(Node):
    """Publier les consignes incrémentales produites par le clavier."""

    def __init__(self):
        super().__init__('teleop')
        topic = self.declare_parameter('topic_name', '/cmd_ackermann').value
        self.pas_vitesse = self.declare_parameter('linear_speed_increment', 0.5).value
        self.pas_direction = self.declare_parameter('steering_angle_increment_deg', 20.0).value
        self.declare_parameter('afficher_vitesse', True)
        self.commandes = self.create_publisher(AckermannDrive, topic, 1)
        self.create_subscription(Stm32Telemetry, '/stm32', self.actualiser_vitesse, 1)
        self.vitesse = 0.0
        self.direction = 0.0
        self.vitesse_mesuree = 0.0
        self.derniere_mesure = None
        self.commande_definie = False
        self.freine = False
        self.verrou = threading.Lock()
        horloge = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(PERIODE_COMMANDE_S, self.republier, clock=horloge)
        self.timer_affichage = self.create_timer(PERIODE_AFFICHAGE_S, self.afficher_suivi_vitesse, clock=horloge)

    def publier(self, vitesse, direction):
        self.commandes.publish(AckermannDrive(
            speed=vitesse,
            steering_angle=math.radians(direction),
        ))

    def afficher_commande(self):
        click.echo(f'Vitesse {self.vitesse:+.3f} m/s | Direction {self.direction:+.2f}°')

    def afficher_suivi_vitesse(self):
        if not self.get_parameter('afficher_vitesse').value:
            return
        # Capturer des valeurs cohérentes sans bloquer la commande pendant l’écriture.
        with self.verrou:
            mesure = self.vitesse_mesuree if self.mesure_recente() else math.nan
            consigne = None
            if self.commande_definie:
                consigne = CONSIGNE_FREIN_M_S if self.freine else self.vitesse
        if not math.isfinite(mesure):
            ligne = 'Vitesse mesurée indisponible'
        elif consigne is None:
            ligne = f'Mesurée {mesure:+.3f} m/s | Consigne non envoyée'
        else:
            ligne = (f'Mesurée {mesure:+.3f} m/s | Consigne {consigne:+.3f} m/s | '
                     f'Écart {mesure - consigne:+.3f} m/s')
        # click.getchar() met le terminal en mode brut pendant l'attente de la touche.
        click.echo(ligne + '\r\n', nl=False)

    def remettre_au_neutre(self):
        # Appelé sous le verrou pour qu’aucune consigne de traction ne suive le neutre.
        self.freine = False
        self.commande_definie = True
        self.vitesse = self.direction = 0.0
        self.publier(0.0, 0.0)

    def mesure_recente(self):
        return (self.derniere_mesure is not None
                and time.monotonic() - self.derniere_mesure < FRAICHEUR_VITESSE_S)

    def actualiser_vitesse(self, message):
        with self.verrou:
            self.vitesse_mesuree = message.speed_m_s
            self.derniere_mesure = time.monotonic()
            if self.freine and (not math.isfinite(self.vitesse_mesuree)
                                or self.vitesse_mesuree <= SEUIL_FREIN_M_S):
                self.remettre_au_neutre()

    def republier(self):
        with self.verrou:
            if self.freine:
                if not self.mesure_recente():
                    self.remettre_au_neutre()
            elif self.commande_definie:
                self.publier(self.vitesse, self.direction)

    def arreter(self):
        with self.verrou:
            self.remettre_au_neutre()
        self.afficher_commande()

    def stop(self):
        with self.verrou:
            if (self.vitesse > 0 and self.mesure_recente()
                    and math.isfinite(self.vitesse_mesuree)
                    and self.vitesse_mesuree > SEUIL_FREIN_M_S):
                # Une seule demande négative. Le timer ne la rafraîchit jamais.
                self.publier(CONSIGNE_FREIN_M_S, self.direction)
                self.vitesse = self.direction = 0.0
                self.freine = True
                frein_lance = True
            else:
                self.remettre_au_neutre()
                frein_lance = False
        if frein_lance:
            click.echo('Stop : freinage demandé, puis neutre dès que la vitesse est faible.')
        else:
            self.afficher_commande()

    def afficher_pas(self):
        click.echo(f'Pas vitesse {self.pas_vitesse:g} m/s | Pas direction {self.pas_direction:g}°')

    def lire_clavier(self):
        click.echo(f'Téléopération clavier sur {self.commandes.topic_name}')
        self.afficher_pas()
        click.echo('↑/↓ Vitesse   ←/→ Direction   s Stop   r Inverser   q Quitter')
        click.echo('u/i Pas vitesse +/−   j/k Pas direction +/−')

        # L’exécuteur ROS tourne en arrière-plan pendant la lecture du clavier.
        while rclpy.ok():
            touche = click.getchar()
            if not touche or touche == 'q':
                break
            if touche == 's':
                self.stop()
            elif touche == 'r' or touche in FLECHES:
                with self.verrou:
                    self.freine = False
                    self.commande_definie = True
                    if touche == 'r':
                        vitesse = -self.vitesse
                    else:
                        variation_vitesse, direction = FLECHES[touche]
                        vitesse = round(self.vitesse + variation_vitesse * self.pas_vitesse, 10)
                        braquage = round(self.direction + direction * self.pas_direction, 10)
                        self.direction = max(-BRAQUAGE_MAX_DEG, min(BRAQUAGE_MAX_DEG, braquage))
                    self.vitesse = max(VITESSE_MIN_M_S, min(VITESSE_MAX_M_S, vitesse))
                self.afficher_commande()
            elif touche in ('u', 'i'):
                delta = AJUSTEMENT_VITESSE if touche == 'u' else -AJUSTEMENT_VITESSE
                self.pas_vitesse = max(AJUSTEMENT_VITESSE, round(self.pas_vitesse + delta, 10))
                self.afficher_pas()
            elif touche in ('j', 'k'):
                delta = AJUSTEMENT_DIRECTION if touche == 'j' else -AJUSTEMENT_DIRECTION
                self.pas_direction = max(AJUSTEMENT_DIRECTION, round(self.pas_direction + delta, 10))
                self.afficher_pas()


def main(args=None):
    if not sys.stdin.isatty():
        click.echo('Lance teleop dans un terminal interactif (ssh -t à distance).', err=True)
        return 2

    # Laisser le clavier gérer Ctrl+C pour pouvoir publier le neutre avant la fermeture ROS.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    noeud = None
    try:
        noeud = Teleop()
        if not (math.isfinite(noeud.pas_vitesse) and noeud.pas_vitesse >= AJUSTEMENT_VITESSE
                and math.isfinite(noeud.pas_direction) and noeud.pas_direction >= AJUSTEMENT_DIRECTION):
            click.echo('Pas minimums : 0,05 m/s et 0,5°. Les pas doivent être finis.', err=True)
            return 2
        executeur = SingleThreadedExecutor()
        executeur.add_node(noeud)
        lecture_ros = threading.Thread(target=executeur.spin, name='teleop-ros')
        lecture_ros.start()
        try:
            noeud.lire_clavier()
        except (KeyboardInterrupt, EOFError, click.Abort):
            click.echo('Arrêt demandé.')
        finally:
            noeud.arreter()
            executeur.shutdown()
            lecture_ros.join()
            noeud.commandes.wait_for_all_acked(Duration(seconds=0.2))
    finally:
        if noeud is not None:
            noeud.destroy_node()
        rclpy.try_shutdown()
    return 0
