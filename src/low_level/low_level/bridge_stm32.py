#!/usr/bin/env python3
"""Transport des commandes, de la télémétrie et des profils STM32 sur l’UART."""

import json
import math
import re
import select
import signal
import sys
import time

from ackermann_msgs.msg import AckermannDrive
from low_level.msg import Stm32Debug, Stm32Telemetry
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
import serial as s
from std_msgs.msg import String

from modules.profil import (
    ASSERVISSEMENT_DEFAUT, ECHELLE_PROFIL, OFFSETS_DIRECTION, PROFIL_DEFAUT,
    PROFIL_MAX_TRANSMISSIBLE, charger_profil, type_profil_valide,
)


TELEMETRIE_MAX_OCTETS = 224
CHAMPS_UART = (
    'speed_mm_s', 'battery_mv', 'qx', 'qy', 'qz', 'qw',
    'gyro_brut', 'accel_x_brut', 'accel_y_brut', 'imu_valid',
    'range_mm', 'range_valid', 'speed_sign_confirmed',
)
FIN_TELEMETRIE = 1 + len(CHAMPS_UART)
LECTURE_MAX_OCTETS = 512
GYRO_RAD_S_PAR_POINT = math.pi / (180.0 * 16.0)
PUBLICATION_HZ_MIN = 20
PUBLICATION_HZ_MAX = 40
ATTENTE_TRAME_S = 0.004
PROFIL_ATTENTE_S = 1.0
PROFIL_DEMARRAGE_S = 5.0
TRAME_ARRET = b'v04000a0900\r'  # 0 m/s et 0° véhicule
PROFIL_ARRET_S = 3.0
NOM_PROFIL_ARRET = 'default_stm32'
REPONSES_PROFIL = {
    b'ok': 'Profil STM32 appliqué',
    b'invalide': 'Profil STM32 refusé, valeurs invalides',
    b'mouvement': 'Profil STM32 refusé, véhicule en mouvement ou propulsion hors neutre',
    b'expire': 'Profil STM32 refusé, trame expirée',
}


class NoeudCommande(Node):
    def __init__(self, port_serie):
        super().__init__('bridge_stm32')
        self._port_serie = port_serie
        self._arret = False
        self._immobile = False
        # Un fragment peut subsister si le bridge précédent s’est arrêté pendant une écriture.
        self._resynchroniser_ecriture = True
        self.create_subscription(AckermannDrive, 'cmd_ackermann', self._cmd_ackermann_callback, 1)

        self.declare_parameter('profil_temporaire', False, ignore_override=True)
        self._profil_initial = None
        self._editeur_essai = None
        self._reprise = False
        self.create_timer(0.25, self._surveiller_profil)
        self._ligne_rx = bytearray()
        self._ligne_rx_trop_longue = False
        self.publisher_stm32 = self.create_publisher(Stm32Telemetry, 'stm32', 10)
        self.publisher_debug = None
        self._derniere_mesure = None
        self._mesure_imu_invalide = None

        # Le choix du fichier se fait au démarrage. Les champs du profil restent réglables.
        nom_profil = self.declare_parameter(
            'profil', 'Sorbonne1', ParameterDescriptor(read_only=True)
        ).value
        try:
            profil = charger_profil(nom_profil)
        except (ValueError, FileNotFoundError) as exc:
            raise SystemExit(str(exc)) from exc
        for nom, valeur in profil.items():
            descripteur = ParameterDescriptor(dynamic_typing=nom in OFFSETS_DIRECTION)
            self.declare_parameter(nom, valeur, descripteur)
        self.publisher_profil = self.create_publisher(
            String, '~/profil_applique', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self._profil_transmis = None
        self._profil_id = time.monotonic_ns() % 99999999
        self._profil_en_attente = None
        self._profil_resultat = None
        self._profil_demarrage = time.monotonic() + PROFIL_DEMARRAGE_S
        self._telemetrie_recue = False
        hz = self.declare_parameter('publication_hz', PUBLICATION_HZ_MAX).value
        if not self._frequence_valide(hz):
            raise SystemExit("publication_hz doit être un entier de 20 à 40 Hz")
        self._attendre_trame = hz == PUBLICATION_HZ_MAX
        self.timer_lecture = self.create_timer(1.0 / hz, self._lire_port_serie_callback)
        self.add_on_set_parameters_callback(self._modifier_profil)
        self.add_post_set_parameters_callback(self._modifier_timer_publication)
        self.get_logger().info('noeud cree')

    def _cmd_ackermann_callback(self, message):
        """Encoder une commande par message ROS. Le STM32 applique la calibration de direction."""
        if self._profil_initial is not None and (
                self._reprise or self._editeur_unique() != self._editeur_essai):
            self._reprise = True
            self._ecrire_trame(TRAME_ARRET)
            return
        direction = math.degrees(message.steering_angle)
        vitesse = 4000 + message.speed * 1000
        if not (0 <= vitesse <= 99999 and math.isfinite(direction)):
            self.get_logger().warn("Consigne Ackermann impossible à encoder sur l’UART")
            return

        champ = f'a{900 + round(10 * max(-90, min(90, direction))):04d}'
        trame = f'v{round(vitesse):05d}{champ}\r'.encode('ascii')
        erreur = self._ecrire_trame(trame)
        if erreur:
            self.get_logger().error(erreur)

    def _ecrire_trame(self, trame):
        if self._resynchroniser_ecriture:
            # Invalider un éventuel fragment avant d'envoyer la nouvelle trame.
            trame = b'!\r' + trame
        try:
            self._resynchroniser_ecriture = self._port_serie.write(trame) != len(trame)
        except (s.SerialException, OSError) as exc:
            self._resynchroniser_ecriture = True
            return f"Erreur d’écriture série : {exc}"
        if self._resynchroniser_ecriture:
            return "Écriture série incomplète"
        return None

    def _envoyer_profil(self, profil):
        """Valider et envoyer le profil dans une seule trame."""
        if any(not type_profil_valide(nom, profil[nom]) for nom in PROFIL_DEFAUT):
            self.get_logger().info(REPONSES_PROFIL[b'invalide'])
            return False

        nom = profil['nom_affiche']
        centre = profil['direction_centre_deg']
        angle_g = profil['angle_max_gauche_deg']
        angle_d = profil['angle_max_droite_deg']
        offset_avant = profil['direction_offset_avant_deg']
        offset_arriere = profil['direction_offset_arriere_deg']
        gauche = profil['direction_gauche_deg']
        droite = profil['direction_droite_deg']
        watchdog = profil['watchdog_ms']
        fourche_filtre_us = profil['fourche_filtre_us']
        sonar_actif = profil['sonar_actif']
        gains_valides = (
            all(0 <= profil[f'kp_{sens}'] <= 1 and 0.05 <= profil[f'ti_{sens}'] <= 10
                for sens in ('avant', 'arriere'))
            and 0 <= profil['anticipation_facteur'] <= PROFIL_MAX_TRANSMISSIBLE
            and all(0 <= profil[champ] <= 1 for champ in (
                'anticipation_max', 'integrale_max_avant', 'integrale_max_arriere',
            ))
            and 1 / ECHELLE_PROFIL <= profil['frein'] <= 5
        )
        min_av, max_av = profil['pwm_min_av_us'], profil['pwm_max_av_us']
        min_ar, max_ar = profil['pwm_min_ar_us'], profil['pwm_max_ar_us']
        seuil_ar = profil['pwm_seuil_armement_ar_us']
        angles_valides = 0 < angle_g <= 90 and -90 <= angle_d < 0 and all(
            math.isclose(a * 10, round(a * 10), abs_tol=1e-8, rel_tol=0.0)
            for a in (angle_g, angle_d)
        )
        offsets_valides = all(
            -25 <= offset <= 25 and angle_d < -offset < angle_g
            and math.isclose(offset * 10, round(offset * 10), abs_tol=1e-8, rel_tol=0.0)
            for offset in (offset_avant, offset_arriere)
        )
        if not (1000 <= max_ar < min_ar < 1480 < min_av < max_av <= 2000
                and min_ar <= seuil_ar <= 1429
                and gains_valides and re.fullmatch(r'[ -~]{1,16}', nom) and ',' not in nom
                and -30 <= droite < centre < gauche <= 30 and angles_valides
                and offsets_valides
                and 100 <= watchdog <= 10000 and 1 <= fourche_filtre_us <= 100):
            self.get_logger().info(REPONSES_PROFIL[b'invalide'])
            return False

        self._profil_id = self._profil_id % 99999999 + 1
        self._profil_resultat = None
        asservissement = ','.join(str(round(profil[champ] * ECHELLE_PROFIL))
                                  for champ in ASSERVISSEMENT_DEFAUT if champ != 'frein')
        frein = round(profil['frein'] * ECHELLE_PROFIL)
        avant_ddeg, arriere_ddeg = round(offset_avant * 10), round(offset_arriere * 10)
        kp_av, kp_ar = (round(profil[f'kp_{sens}'] * ECHELLE_PROFIL) for sens in ('avant', 'arriere'))
        ti_av, ti_ar = (round(profil[f'ti_{sens}'] * ECHELLE_PROFIL) for sens in ('avant', 'arriere'))
        # Garder le champ historique à sa place. Les gains arrière explicites
        # sont envoyés en fin de trame, après le bit de télémétrie debug.
        gain_ki_historique = 2 * ECHELLE_PROFIL
        trame = (
            f'p,{self._profil_id},{kp_av},{ti_av},'
            f'{centre},{int(offset_avant)},{gauche},{droite},{watchdog},{nom},{int(sonar_actif)},'
            f'{gain_ki_historique},{asservissement},1000000,1000000,{frein},'
            f'{int(offset_arriere)},{fourche_filtre_us},'
            f'pwm3,{min_av},{max_av},{min_ar},{max_ar},{seuil_ar},'
            f'{avant_ddeg},{arriere_ddeg},{int(profil["telemetrie_debug"])},{kp_ar},{ti_ar},'
            f'{round(angle_g * 10)},{round(angle_d * 10)}\r'
        ).encode('ascii')
        # Le résultat de la transmission est incertain jusqu'à l'accusé du STM32.
        if not self._arret:
            self.publisher_profil.publish(String(data='null'))
        erreur = self._ecrire_trame(trame)
        if erreur:
            self.get_logger().info(f"Profil STM32 non envoyé, {erreur}")
            return False
        self._profil_transmis = profil.copy()
        self._profil_en_attente = time.monotonic() + PROFIL_ATTENTE_S
        return True

    def _verifier_reponse_profil(self):
        if self._profil_en_attente is not None and time.monotonic() >= self._profil_en_attente:
            self._profil_en_attente = None
            self.get_logger().info('Aucune réponse du STM32 au profil')

    @staticmethod
    def _frequence_valide(hz):
        return type(hz) is int and PUBLICATION_HZ_MIN <= hz <= PUBLICATION_HZ_MAX

    def _modifier_timer_publication(self, parametres):
        for parametre in parametres:
            if parametre.name == 'publication_hz':
                self.timer_lecture.timer_period_ns = round(1_000_000_000 / parametre.value)
                self._attendre_trame = parametre.value == PUBLICATION_HZ_MAX
                self.timer_lecture.reset()

    def _editeur_unique(self):
        editeurs = self.get_publishers_info_by_topic('cmd_ackermann')
        return bytes(editeurs[0].endpoint_gid) if len(editeurs) == 1 else None

    def _surveiller_profil(self):
        """Un arrêt brutal du client ne doit pas laisser son étalonnage actif."""
        if self._profil_initial is None:
            return
        if not self._reprise and self._editeur_unique() == self._editeur_essai:
            return
        self._reprise = True
        self._ecrire_trame(TRAME_ARRET)
        # Le STM32 refuse un profil tant que le véhicule n'est pas immobilisé.
        # Réessayer au prochain cycle, y compris si un acquittement a été perdu.
        parametres = [Parameter(nom, value=v) for nom, v in self._profil_initial.items()]
        parametres.append(Parameter('profil_temporaire', value=False))
        if self.set_parameters_atomically(parametres).successful:
            self.get_logger().info('Profil initial rétabli après interruption de l’essai.')

    def _modifier_profil(self, parametres):
        """Attendre la confirmation STM32 avant de valider la modification côté ROS."""
        for parametre in parametres:
            if parametre.name == 'publication_hz' and not self._frequence_valide(parametre.value):
                return SetParametersResult(successful=False, reason="publication_hz doit être un entier de 20 à 40 Hz")
        modifications = {p.name: p.value for p in parametres if p.name in PROFIL_DEFAUT}
        temporaire = next((p.value for p in parametres if p.name == 'profil_temporaire'), None)
        if not modifications:
            return SetParametersResult(successful=temporaire is None)
        if self._profil_demarrage is not None or self._profil_en_attente is not None:
            return SetParametersResult(successful=False, reason="Profil STM32 de démarrage en cours")
        if any(not type_profil_valide(nom, valeur) for nom, valeur in modifications.items()):
            return SetParametersResult(successful=False, reason="Type de paramètre du profil invalide")

        profil = {nom: self.get_parameter(nom).value for nom in PROFIL_DEFAUT}
        if self._profil_initial is not None:
            if temporaire is not False or dict(profil, **modifications) != self._profil_initial:
                return SetParametersResult(successful=False, reason='Profil temporaire en cours')
            self._reprise = True
        elif temporaire is False:
            return SetParametersResult(successful=False, reason='Aucun profil temporaire à restaurer')
        elif temporaire:
            editeur = self._editeur_unique()
            if editeur is None:
                return SetParametersResult(successful=False, reason='Éditeur Ackermann unique requis')
            self._profil_initial = profil.copy()
            self._editeur_essai = editeur
            # En cas d'échec ou d'ACK perdu, le profil matériel est incertain.
            self._reprise = True
        profil.update(modifications)
        if not self._envoyer_profil(profil):
            return SetParametersResult(successful=False, reason="Profil STM32 non envoyé")

        # Attendre la confirmation avant de modifier la valeur du paramètre ROS.
        while self._profil_en_attente is not None:
            self._lire_port_serie()
            self._verifier_reponse_profil()
            if self._profil_en_attente is not None:
                time.sleep(0.01)
        if self._profil_resultat == b'ok':
            self._reprise = False
            if temporaire is False:
                self._profil_initial = self._editeur_essai = None
            return SetParametersResult(successful=True)
        return SetParametersResult(successful=False, reason="Profil STM32 non confirmé")

    def _decoder_reponse_profil(self, trame):
        """Associer la réponse au profil en cours grâce à son identifiant UART."""
        if self._profil_en_attente is None:
            return
        match = re.fullmatch(rb'p,([0-9]{1,8}),(ok|invalide|mouvement|expire)', trame)
        if match and int(match[1]) == self._profil_id:
            self._profil_resultat = match[2]
            self._profil_en_attente = None
            if self._arret:
                return
            if self._profil_resultat == b'ok':
                self.publisher_profil.publish(String(data=json.dumps({
                    'id': self._profil_id,
                    'nom': self.get_parameter('profil').value,
                    'parametres': self._profil_transmis,
                })))
            self.get_logger().info(REPONSES_PROFIL[self._profil_resultat])

    def _lire_port_serie_callback(self):
        """Lire l’UART, suivre l’envoi du profil et publier au plus un échantillon frais."""
        self._lire_port_serie()
        # À cadence égale, laisser un court créneau à la trame qui arrive juste après le timer.
        if self._derniere_mesure is None and self._attendre_trame:
            fin = time.monotonic() + ATTENTE_TRAME_S
            try:
                while self._derniere_mesure is None:
                    restant = fin - time.monotonic()
                    if restant <= 0 or not select.select([self._port_serie], [], [], restant)[0]:
                        break
                    self._lire_port_serie()
            except OSError as exc:
                self.get_logger().error(f"Erreur de lecture série : {exc}")
        self._verifier_reponse_profil()
        if self._profil_demarrage is not None:
            if self._telemetrie_recue:
                self._profil_demarrage = None
                self._envoyer_profil({nom: self.get_parameter(nom).value for nom in PROFIL_DEFAUT})
            elif time.monotonic() >= self._profil_demarrage:
                self._profil_demarrage = None
                self.get_logger().info('Aucune télémétrie du STM32 pour envoyer le profil de démarrage')

        # Publier la coupure IMU avant la reprise. La mesure valide attend alors le prochain passage.
        if self._mesure_imu_invalide is not None:
            echantillon = self._mesure_imu_invalide
            self._mesure_imu_invalide = None
        else:
            echantillon = self._derniere_mesure
        if echantillon is not None:
            if echantillon is self._derniere_mesure:
                self._derniere_mesure = None
            self._publier_mesure(*echantillon)

    def _lire_port_serie(self):
        """Conserver les fragments et distribuer les lignes CRLF une fois complètes."""
        try:
            taille = min(self._port_serie.in_waiting, LECTURE_MAX_OCTETS)
            if not taille:
                return
            donnees = self._port_serie.read(taille)
        except (s.SerialException, OSError) as exc:
            if self._arret:
                raise
            self.get_logger().error(f"Erreur de lecture série : {exc}")
            return

        # Découper par ligne en C avec bytes.split. Seule la dernière ligne
        # incomplète doit rester en mémoire entre deux lectures série.
        lignes = donnees.split(b'\n')
        for fragment in lignes[:-1]:
            if not self._ligne_rx_trop_longue and len(self._ligne_rx) + len(fragment) <= TELEMETRIE_MAX_OCTETS:
                ligne = self._ligne_rx + fragment if self._ligne_rx else fragment
                if ligne.endswith(b'\r'):
                    if ligne.startswith(b'p,'):
                        self._decoder_reponse_profil(ligne[:-1])
                    else:
                        self._decoder_trame_stm32(ligne[:-1])
            self._ligne_rx.clear()
            self._ligne_rx_trop_longue = False

        fragment = lignes[-1]
        if not self._ligne_rx_trop_longue:
            if len(self._ligne_rx) + len(fragment) <= TELEMETRIE_MAX_OCTETS:
                self._ligne_rx.extend(fragment)
            else:
                # Jeter ce qui a déjà été mis en tampon et ignorer la ligne
                # jusqu'au prochain saut de ligne, même si les lectures se fragmentent.
                self._ligne_rx.clear()
                self._ligne_rx_trop_longue = True

    def _decoder_trame_stm32(self, trame):
        """Mettre de côté la dernière trame complète avec son horodatage de réception."""
        champs = trame.split(b',')
        if champs[0] != b't' or len(champs) not in (FIN_TELEMETRIE, FIN_TELEMETRIE + 10):
            return
        try:
            mesures = dict(zip(CHAMPS_UART, map(int, champs[1:])))
            if len(champs) > FIN_TELEMETRIE:
                # Le suffixe debug appartient au même échantillon UART.
                donnees = tuple(map(int, champs[FIN_TELEMETRIE:]))
                etat, commande, integrale, u, cible, vitesse, pwm, flags, frein_ms, neutre_ms = donnees
                if not (0 <= etat <= 7 and -1000 <= commande <= 1000 and -1000 <= integrale <= 1000
                        and 1000 <= pwm <= 2000 and 0 <= flags <= 15
                        and 0 <= frein_ms <= 20 and 0 <= neutre_ms <= 200
                        and all(abs(x) <= 2147483647 for x in (u, cible, vitesse))):
                    return
                mesures['debug'] = donnees
        except ValueError:
            return

        if not (0 <= mesures['battery_mv'] <= 0xFFFFFFFF
                and all(mesures[champ] in (0, 1) for champ in ('imu_valid', 'range_valid', 'speed_sign_confirmed'))):
            return
        if self._arret:
            self._immobile = mesures['speed_mm_s'] == 0 and mesures['speed_sign_confirmed'] == 1
            return
        # Une trame complète valide le dialogue UART même si son bloc IMU est invalide.
        self._telemetrie_recue = True
        if not any(mesures[axe] for axe in ('qx', 'qy', 'qz', 'qw')):
            mesures['imu_valid'] = 0
        echantillon = (self.get_clock().now().to_msg(), mesures)
        self._derniere_mesure = echantillon
        if not mesures['imu_valid']:
            self._mesure_imu_invalide = echantillon

    def _publier_mesure(self, stamp, mesures):
        """Normaliser le quaternion Q14 et convertir les valeurs utiles dans les unités ROS."""
        msg = Stm32Telemetry()
        msg.header.stamp = stamp
        msg.header.frame_id = 'base_link'
        msg.speed_m_s = mesures['speed_mm_s'] / 1000.0
        msg.speed_sign_confirmed = bool(mesures['speed_sign_confirmed'])
        msg.battery_mv = mesures['battery_mv']
        x, y, z, w = (mesures[axe] for axe in ('qx', 'qy', 'qz', 'qw'))
        # La norme calculée dans l’échelle Q14 annule directement le facteur 2^14.
        norme = math.hypot(x, y, z, w)
        if norme:
            x, y, z, w = x / norme, y / norme, z / norme, w / norme
        else:
            x, y, z, w = 0.0, 0.0, 0.0, 1.0
        msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = x, y, z, w
        msg.yaw_deg = math.degrees(math.atan2(2.0 * (w*z + x*y), 1.0 - 2.0 * (y*y + z*z)))
        msg.yaw_rate_rad_s = mesures['gyro_brut'] * GYRO_RAD_S_PAR_POINT
        msg.accel_x_m_s2 = mesures['accel_x_brut'] / 100.0
        msg.accel_y_m_s2 = mesures['accel_y_brut'] / 100.0
        msg.imu_valid = bool(mesures['imu_valid'])
        msg.range_m = mesures['range_mm'] / 1000.0
        msg.range_valid = bool(mesures['range_valid'])
        self.publisher_stm32.publish(msg)
        if 'debug' in mesures:
            # Créer l’éditeur au premier diagnostic pour éviter son coût en mode normal.
            if self.publisher_debug is None:
                self.publisher_debug = self.create_publisher(Stm32Debug, 'stm32_debug', 10)
            etat, commande, integrale, u, cible, vitesse, pwm, flags, frein_ms, neutre_ms = mesures['debug']
            debug = Stm32Debug(
                header=msg.header, etat_esc=etat,
                commande=commande / 1000.0, integrale=integrale / 1000.0,
                sortie_pi=u / 1000.0, cible_m_s=cible / 1000.0, vitesse_pi_m_s=vitesse / 1000.0,
                pwm_us=pwm, frein_memorise=bool(flags & 1), arret_confirme=bool(flags & 2),
                repos_fourche=bool(flags & 4), commande_active=bool(flags & 8),
                frein_ms=frein_ms, neutre_ms=neutre_ms,
            )
            self.publisher_debug.publish(debug)

    def _restaurer_default_stm32(self):
        """Effectuer la transaction UART une fois le traitement des callbacks ROS terminé."""
        self._arret = True
        self._profil_en_attente = None
        self._ligne_rx.clear()
        self._ligne_rx_trop_longue = False
        self._port_serie.reset_input_buffer()
        erreur = self._ecrire_trame(TRAME_ARRET)
        if erreur:
            return erreur

        try:
            profil = self._profil_initial or charger_profil(NOM_PROFIL_ARRET)
        except Exception as exc:
            return f"chargement du profil impossible : {exc}"

        fin = time.monotonic() + PROFIL_ARRET_S
        while time.monotonic() < fin:
            self._lire_port_serie()
            if self._immobile:
                if not self._envoyer_profil(profil):
                    return "envoi du profil impossible"
                fin_acquittement = min(fin, self._profil_en_attente)
                while time.monotonic() < fin_acquittement:
                    self._lire_port_serie()
                    if self._profil_resultat is not None:
                        break
                    time.sleep(0.01)
                self._profil_en_attente = None
                if self._profil_resultat == b'ok':
                    return None
                if self._profil_resultat != b'mouvement':
                    return (REPONSES_PROFIL[self._profil_resultat] if self._profil_resultat
                            else "aucun acquittement du STM32")
                # Attendre une nouvelle mesure si l’ESC était encore hors neutre.
                self._immobile = False
            time.sleep(0.01)
        return "immobilité et sortie ESC au neutre non confirmées dans le délai"


def main(args=None):
    arret_demande = False

    def demander_arret(_signal, _frame):
        nonlocal arret_demande
        arret_demande = True

    gestionnaires = {sig: signal.signal(sig, demander_arret)
                     for sig in (signal.SIGINT, signal.SIGTERM)}
    noeud = None
    port_serie = None
    arret_normal = False
    try:
        # Laisser le contexte ROS actif jusqu’à la fin du nettoyage.
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        try:
            port_serie = s.Serial(port='/dev/ttyACM0', baudrate=115200, timeout=0, write_timeout=0.05)
        except (s.SerialException, OSError) as exc:
            raise SystemExit(f"Port STM32 indisponible : {exc}") from exc
        noeud = NoeudCommande(port_serie)
        while not arret_demande and rclpy.ok():
            rclpy.spin_once(noeud, timeout_sec=0.1)
        arret_normal = True
    except (KeyboardInterrupt, ExternalShutdownException):
        arret_normal = True
    finally:
        try:
            if arret_normal and noeud is not None and port_serie.is_open:
                try:
                    cible = 'Profil initial' if noeud._profil_initial else NOM_PROFIL_ARRET
                    erreur = noeud._restaurer_default_stm32()
                except (s.SerialException, OSError) as exc:
                    erreur = f"erreur série : {exc}"
                if erreur:
                    print(f"{cible} non confirmé : {erreur}", file=sys.stderr)
                else:
                    print(f"{cible} acquitté par le STM32", file=sys.stderr)
        finally:
            try:
                if port_serie is not None:
                    port_serie.close()
            finally:
                try:
                    if noeud is not None:
                        noeud.destroy_node()
                    rclpy.try_shutdown()
                finally:
                    for sig, gestionnaire in gestionnaires.items():
                        signal.signal(sig, gestionnaire)

if __name__ == '__main__':
    main()
