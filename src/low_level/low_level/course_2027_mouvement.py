#!/usr/bin/env python3
"""Exécute un palier rectiligne et enregistre la réponse jusqu'à l'arrêt."""

import csv
from datetime import datetime
import json
import math
from pathlib import Path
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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger


PERIODE_S = 0.025
VITESSE_ARRET = 0.035
PORTEE_SONAR_M = 0.60
DUREE_SUIVI_ARRET_S = 8.0


def distance_lidar(scan, demi_largeur, cap):
    """Distance longitudinale au retour le plus proche dans le couloir."""
    distance = math.inf
    exploitable = False
    for index, rayon in enumerate(scan.ranges):
        angle = scan.angle_min + index * scan.angle_increment - cap
        cosinus = math.cos(angle)
        if cosinus <= 1e-12:
            continue
        if rayon == math.inf and abs(scan.range_max * math.sin(angle)) <= demi_largeur:
            exploitable = True
        if not (math.isfinite(rayon) and scan.range_min <= rayon <= scan.range_max):
            continue
        if abs(rayon * math.sin(angle)) <= demi_largeur:
            exploitable = True
            distance = min(distance, rayon * cosinus)
    return distance if exploitable else None


class EssaiPropulsion(Node):
    def __init__(self, nom_noeud='essai_propulsion', valeurs_initiales=None, *, utiliser_lidar=True, activer_csv=True):
        super().__init__(nom_noeud)
        defaults = {
            'vitesse': 0.4,
            'plafond_arriere': 0.8,
            'duree_max_s': 5.0,
            'distance_max_m': 3.0,
            'marge_m': 0.15,
            'latence_avant_s': 0.20,
            'latence_arriere_s': 0.25,
            'deceleration_avant_m_s2': 1.0,
            'deceleration_arriere_m_s2': 1.0,
            'demi_largeur_m': 0.30,
            'cap_lidar_deg': 180.0,
            'fraicheur_s': 0.20,
            'topic_scan': '/scan',
        }
        if activer_csv:
            defaults['csv'] = ''
        defaults_positifs = {
            nom for nom, valeur in defaults.items()
            if isinstance(valeur, float) and nom not in ('vitesse', 'cap_lidar_deg')
        }
        defaults.update(valeurs_initiales or {})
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
        if not (0 < p['plafond_arriere'] <= 1.2 and
                0.4 <= abs(self.vitesse) <= (p['plafond_arriere'] if self.arriere else 2.0)):
            raise ValueError('Vitesse hors plage pour le sens demandé')
        self.etat = 'attente'
        self.raison = ''
        self.profil = None
        self.profil_essai = None
        self.mesure = None
        self.reception = None
        self.scan_reception = None
        self.distance_scan = None
        self.distance_parcourue = 0.0
        self.debut = None
        self.debut_arret = None
        self.immobile_depuis = None
        self.frein_en_cours = False
        self.derniere_commande = 0.0

        self.commandes = self.create_publisher(AckermannDrive, '/cmd_ackermann', 1)
        self.create_subscription(Stm32Telemetry, '/stm32', self.telemetrie, 1)
        if utiliser_lidar:
            self.create_subscription(
                LaserScan, p['topic_scan'], self.scan,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
        self.topic_profil = '/bridge_stm32/profil_applique'
        self.create_subscription(
            String, self.topic_profil, self.profil_recu,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_service(Trigger, '~/armer', self.armer)
        self.create_service(Trigger, '~/arreter', self.arreter)
        self.timer = self.create_timer(PERIODE_S, self.cycle, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.fichier = self.csv = None
        if not activer_csv:
            return
        nom = datetime.now().strftime(f'{nom_noeud}-%Y%m%d-%H%M%S-%f.csv')
        self.chemin = Path(p['csv'] or nom).expanduser().resolve()
        self.fichier = self.chemin.open('x', newline='', encoding='utf-8')
        self.csv = csv.writer(self.fichier)
        self.csv.writerow([
            'temps_s', 'etat', 'raison', 'consigne_m_s', 'vitesse_m_s', 'signe_confirme',
            'imu_valide', 'accel_x_m_s2', 'yaw_deg', 'batterie_mv', 'age_stm32_s',
            'sonar_m', 'sonar_valide', 'lidar_m', 'age_lidar_s',
            'obstacle_m', 'seuil_m', 'distance_parcourue_m', 'profil_stm32', 'reglages_essai',
        ])
        self.fichier.flush()
        self.get_logger().info(f'En attente d’armement. Trace : {self.chemin}')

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

    def scan(self, msg):
        self.scan_reception = time.monotonic()
        self.distance_scan = distance_lidar(
            msg, self.reglages['demi_largeur_m'], math.radians(self.reglages['cap_lidar_deg'])
        )

    def frais(self, reception, now):
        return reception is not None and now - reception <= self.reglages['fraicheur_s']

    def autre_commande(self):
        return self.count_publishers('/cmd_ackermann') != 1

    def seuil(self):
        vitesse = max(abs(self.vitesse), abs(self.mesure.speed_m_s))
        p = self.reglages
        return (p['marge_m'] + vitesse * p[f'latence_{self.sens}_s']
                + vitesse**2 / (2 * p[f'deceleration_{self.sens}_m_s2']))

    def obstacle(self, now):
        if not self.arriere:
            return self.distance_scan if self.frais(self.scan_reception, now) else None
        if self.mesure.range_valid and 0 < self.mesure.range_m <= PORTEE_SONAR_M:
            return self.mesure.range_m
        return math.inf

    def surveiller_obstacles(self):
        return True

    def motif_arret(self, now):
        if not self.frais(self.reception, now) or not math.isfinite(self.mesure.speed_m_s):
            return 'télémétrie STM32 indisponible'
        if self.autre_commande() or self.commandes.get_subscription_count() == 0:
            return 'voie de commande indisponible ou partagée'
        if self.count_publishers(self.topic_profil) != 1 or self.profil != self.profil_essai:
            return 'profil STM32 modifié ou indisponible'
        if not self.surveiller_obstacles():
            return ''
        obstacle = self.obstacle(now)
        seuil = self.seuil()
        if obstacle is None:
            return 'lidar indisponible'
        if self.arriere and seuil >= PORTEE_SONAR_M:
            return 'seuil hors de portée du sonar'
        if obstacle <= seuil:
            return 'seuil obstacle atteint'
        return ''

    def armer(self, _request, response):
        now = time.monotonic()
        if self.etat != 'attente':
            response.message = 'Un seul palier par lancement'
            return response
        if not self.frais(self.reception, now) or not self.mesure.speed_sign_confirmed or self.mesure.speed_m_s != 0:
            response.message = 'Attendre la confirmation de l’immobilité du véhicule'
            return response
        if self.profil is None or (self.arriere and self.profil['parametres'].get('sonar_actif') is not True):
            response.message = 'Profil STM32 non confirmé ou sonar désactivé pour la marche arrière'
            return response
        self.profil_essai = self.profil
        response.message = self.motif_arret(now)
        if response.message:
            return response
        self.etat, self.debut = 'palier', now
        self.publier(self.vitesse)
        self.tracer(now)
        response.success = True
        response.message = f'Palier à {self.vitesse:+.2f} m/s'
        return response

    def publier(self, vitesse, angle=0.0):
        self.commandes.publish(AckermannDrive(speed=vitesse, steering_angle=angle))
        self.derniere_commande = vitesse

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
        self.tracer(now)
        self.journal_passage(f'Arrêt demandé ({raison})', normal=raison == 'fin de passage')

    def journal_passage(self, message, normal=True):
        self.get_logger().info(message)

    def interrompre(self, raison):
        self.lancer_arret(raison, time.monotonic())

    def arreter(self, _request, response):
        self.interrompre('arrêt opérateur')
        response.success = self.etat == 'arret'
        response.message = self.raison or 'Aucun palier actif'
        return response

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

    def cycle(self):
        now = time.monotonic()
        if self.etat == 'palier':
            raison = self.motif_arret(now)
            if not raison and now - self.debut >= self.reglages['duree_max_s']:
                raison = 'durée maximale'
            if not raison and self.distance_parcourue >= self.reglages['distance_max_m']:
                raison = 'distance maximale'
            if raison:
                self.lancer_arret(raison, now)
                return
            self.publier(self.vitesse)
        elif self.etat == 'arret':
            self.suivre_arret(now)
        else:
            return
        self.tracer(now)

    def tracer(self, now):
        if self.csv is None:
            return
        m = self.mesure
        frais = self.frais(self.reception, now)
        self.csv.writerow([
            now - self.debut, self.etat, self.raison, self.derniere_commande,
            m.speed_m_s, m.speed_sign_confirmed, m.imu_valid, m.accel_x_m_s2, m.yaw_deg,
            m.battery_mv, now - self.reception, m.range_m, m.range_valid, self.distance_scan,
            None if self.scan_reception is None else now - self.scan_reception,
            self.obstacle(now) if frais else None, self.seuil() if frais else None,
            self.distance_parcourue, json.dumps(self.profil_essai), json.dumps(self.reglages),
        ])
        self.fichier.flush()


def main(classe_noeud=EssaiPropulsion):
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
            if noeud.fichier is not None:
                noeud.fichier.close()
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
