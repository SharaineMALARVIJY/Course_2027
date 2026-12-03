"""Commande, télémétrie et arrêt pour les essais rectilignes de calibration."""

import json
import math
import signal
import sys
import termios
import time
import tty

from ackermann_msgs.msg import AckermannDrive
from low_level.msg import Stm32Telemetry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger


PERIODE_S = 0.025
VITESSE_ARRET = 0.035
DUREE_SUIVI_ARRET_S = 8.0


class EssaiRectiligne(Node):
    def __init__(self, nom_noeud, valeurs_initiales):
        super().__init__(nom_noeud)
        defaults = {
            'vitesse': 0.4,
            'duree_max_s': 5.0,
            'distance_max_m': 3.0,
            'marge_m': 0.15,
            'latence_avant_s': 0.20,
            'latence_arriere_s': 0.25,
            'deceleration_avant_m_s2': 1.0,
            'deceleration_arriere_m_s2': 1.0,
            'fraicheur_s': 0.20,
        }
        defaults_positifs = {
            nom for nom, valeur in defaults.items()
            if isinstance(valeur, float) and nom != 'vitesse'
        }
        defaults.update(valeurs_initiales)
        self.reglages = {
            nom: self.declare_parameter(nom, valeur, ParameterDescriptor(read_only=True)).value
            for nom, valeur in defaults.items()
        }
        p = self.reglages
        self.vitesse = p['vitesse']
        self.arriere = self.vitesse < 0
        self.sens = 'arriere' if self.arriere else 'avant'
        for nom, valeur in p.items():
            if isinstance(valeur, float) and not math.isfinite(valeur):
                raise ValueError(f'{nom} doit être fini')
            if isinstance(valeur, float) and nom in defaults_positifs and valeur <= 0:
                raise ValueError(f'{nom} doit être positif')
        self.etat = 'attente'
        self.raison = ''
        self.profil = None
        self.profil_essai = None
        self.mesure = None
        self.reception = None
        self.distance_parcourue = 0.0
        self.debut = None
        self.debut_arret = None
        self.immobile_depuis = None
        self.frein_en_cours = False

        self.commandes = self.create_publisher(AckermannDrive, '/cmd_ackermann', 1)
        self.create_subscription(Stm32Telemetry, '/stm32', self.telemetrie, 1)
        self.topic_profil = '/bridge_stm32/profil_applique'
        self.create_subscription(
            String, self.topic_profil, self.profil_recu,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_service(Trigger, '~/armer', self.armer)
        self.create_service(Trigger, '~/arreter', self.arreter)
        self.timer = self.create_timer(PERIODE_S, self.cycle, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def profil_recu(self, msg):
        try:
            profil = json.loads(msg.data)
        except ValueError:
            profil = None
        self.profil = (
            profil if isinstance(profil, dict) and isinstance(profil.get('id'), int)
            and isinstance(profil.get('parametres'), dict) else None
        )

    def annoncer_distance(self):
        distance = self.reglages['distance_max_m']
        self.get_logger().info(f'Distance de piste nécessaire : {distance:g} m libres par branche, '
                               'arrêt compris (paramètre distance_max_m).')

    def telemetrie(self, msg):
        now = time.monotonic()
        if (self.etat in ('palier', 'arret') and self.frais(self.reception, now)
                and math.isfinite(self.mesure.speed_m_s) and math.isfinite(msg.speed_m_s)):
            self.distance_parcourue += (
                (abs(self.mesure.speed_m_s) + abs(msg.speed_m_s)) * (now - max(self.debut, self.reception)) / 2
            )
        self.mesure, self.reception = msg, now

    def frais(self, reception, now):
        return reception is not None and now - reception <= self.reglages['fraicheur_s']

    def autre_commande(self):
        return self.count_publishers('/cmd_ackermann') != 1

    def motif_arret(self, now):
        """Vérifier que l'essai garde une mesure fraîche et une commande exclusive."""
        if not self.frais(self.reception, now) or not math.isfinite(self.mesure.speed_m_s):
            return 'télémétrie STM32 indisponible'
        if self.autre_commande() or self.commandes.get_subscription_count() == 0:
            return 'voie de commande indisponible ou partagée'
        if self.count_publishers(self.topic_profil) != 1 or self.profil != self.profil_essai:
            return 'profil STM32 modifié ou indisponible'
        return ''

    def publier(self, vitesse, angle=0.0):
        self.commandes.publish(AckermannDrive(speed=vitesse, steering_angle=angle))

    def lancer_arret(self, raison, now):
        if self.etat != 'palier':
            return
        self.etat, self.raison, self.debut_arret = 'arret', raison, now
        # Même impulsion unique que la téléopération, puis neutre à faible vitesse.
        self.frein_en_cours = (
            not self.arriere and self.frais(self.reception, now)
            and self.mesure.speed_m_s > VITESSE_ARRET
        )
        self.publier(-0.01 if self.frein_en_cours else 0.0)
        self.journal_passage(f'Arrêt demandé ({raison})', normal=raison == 'fin de passage')

    def journal_passage(self, message, normal=True):
        self.get_logger().info(message)

    def interrompre(self, raison):
        self.lancer_arret(raison, time.monotonic())

    def suivre_arret(self, now):
        frais = self.frais(self.reception, now)
        if self.frein_en_cours:
            self.frein_en_cours = (
                frais and self.mesure.speed_m_s > VITESSE_ARRET
                and now - self.debut_arret < 0.45
            )
        if not self.frein_en_cours:
            self.publier(0.0)
        if frais and self.mesure.speed_sign_confirmed and self.mesure.speed_m_s == 0:
            if self.immobile_depuis is None:
                self.immobile_depuis = now
            if now - self.immobile_depuis >= 0.35:
                self.etat = 'termine'
        else:
            self.immobile_depuis = None
        if self.etat == 'arret' and now - self.debut_arret >= DUREE_SUIVI_ARRET_S:
            self.etat = 'arret_non_confirme'
            self.get_logger().error('Immobilité non confirmée dans le délai de suivi')

def main(classe_noeud):
    quitter = False

    def signal_arret(_signum, _frame):
        nonlocal quitter
        quitter = True

    precedent = {sig: signal.signal(sig, signal_arret) for sig in (signal.SIGINT, signal.SIGTERM)}
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    noeud = None
    try:
        noeud = classe_noeud()
        while rclpy.ok() and noeud.etat in ('attente', 'palier', 'arret', 'application', 'biais'):
            if quitter:
                if noeud.etat == 'attente':
                    break
                noeud.interrompre('signal d’arrêt')
            rclpy.spin_once(noeud, timeout_sec=0.05)
    finally:
        if noeud is not None:
            if noeud.debut is not None and rclpy.ok():
                noeud.publier(0.0)
            noeud.destroy_node()
        rclpy.try_shutdown()
        for sig, gestionnaire in precedent.items():
            signal.signal(sig, gestionnaire)


def lancer_interactif(classe_noeud):
    """Lire les touches sans attendre Entrée et rendre son état au terminal en sortie."""
    if not sys.stdin.isatty():
        main(classe_noeud)
        return
    clavier = sys.stdin.fileno()
    configuration = termios.tcgetattr(clavier)
    try:
        tty.setcbreak(clavier)
        main(lambda: classe_noeud(clavier))
    finally:
        termios.tcsetattr(clavier, termios.TCSADRAIN, configuration)
