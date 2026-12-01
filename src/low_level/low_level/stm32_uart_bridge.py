from ackermann_msgs.msg import AckermannDrive
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_dict_from_yaml_file
from rclpy.signals import SignalHandlerOptions
import serial as s
import signal
import time
import math
import re # pour la lecture
from std_msgs.msg import Float64MultiArray  # /stm32_read

# facteurs pour BNO055 (2 configurations possibles pour GYRO_TO_RAD)
YAW_FACTOR = (2.0 * math.pi) / 5760.0
GYRO_TO_RADS = (math.pi / 180.0) / 16.0  # mode DPS : Résolution de 16 LSB/dps -> rad/s
#GYRO_TO_RADS = 1.0 / 900.0  # mode RPS : 1 LSB = 1/900 rad/s

TELEMETRIE_MAX_OCTETS = 64
LECTURE_MAX_OCTETS = 512
PROFIL_ATTENTE_S = 1.0
PROFIL_DEMARRAGE_S = 5.0
PROFIL_DEFAUT = {
    'nom_affiche': '--CoVAPSy 2026--',
    'kp': 0.050,
    'ti': 0.4,
    'direction_centre_deg': 0,
    'direction_offset_deg': -3,
    'direction_gauche_deg': 30,
    'direction_droite_deg': -30,
    'watchdog_ms': 2000,
}
REPONSES_PROFIL = {
    b'ok': 'Profil STM32 appliqué',
    b'invalide': 'Profil STM32 refusé, valeurs invalides',
    b'mouvement': 'Profil STM32 refusé, véhicule en mouvement ou propulsion hors neutre',
    b'expire': 'Profil STM32 refusé, trame expirée',
}

port_serie = s.Serial(port='/dev/ttyACM0', baudrate=115200, bytesize=8, parity='N',
                      stopbits=1, timeout=0, write_timeout=0.05,
                      xonxoff=False, rtscts=False, dsrdtr=False)

class NoeudCommande(Node):
    def __init__(self):
        super().__init__('stm32_uart_bridge')
        # écriture
        # Un fragment peut subsister si le bridge précédent s’est arrêté pendant une écriture.
        self._resynchroniser_ecriture = True
        self.create_subscription(AckermannDrive, 'cmd_ackermann', self._cmd_ackermann_callback, 1)
        
        # lecture
        self._ligne_rx = bytearray()
        self._ligne_rx_trop_longue = False
        self.vitesse_stm32 = 0
        self.yaw = 0
        self.yaw_rate = 0
        self.distance_us = 0
        self.tension_batterie = 0
        self.timer_lecture = self.create_timer(0.02, self._lire_port_serie_callback) # 50Hz

        # /stm32_read
        self.publisher_debug = self.create_publisher(Float64MultiArray, 'stm32_read', 10)

        # Le choix du fichier se fait au démarrage. Les champs du profil restent réglables.
        nom_profil = self.declare_parameter(
            'profil', 'Sorbonne1', ParameterDescriptor(read_only=True)
        ).value
        if not nom_profil or Path(nom_profil).name != nom_profil:
            raise SystemExit(f"Nom de profil invalide : {nom_profil!r}")
        fichier = Path(get_package_share_directory('low_level')) / 'config' / f'{nom_profil.lower()}.yaml'
        if not fichier.is_file():
            raise SystemExit(f"Profil {nom_profil!r} introuvable : {fichier}")

        parametres = parameter_dict_from_yaml_file(str(fichier), target_nodes=['stm32_uart_bridge'])
        for nom, defaut in PROFIL_DEFAUT.items():
            valeur = Parameter.from_parameter_msg(parametres[nom]).value if nom in parametres else defaut
            self.declare_parameter(nom, valeur)
        self._profil_id = time.monotonic_ns() % 99999999
        self._profil_en_attente = None
        self._profil_resultat = None
        self._profil_demarrage = time.monotonic() + PROFIL_DEMARRAGE_S
        self._telemetrie_recue = False
        self.add_on_set_parameters_callback(self._modifier_profil)
        self.get_logger().info('noeud cree')

    def _cmd_ackermann_callback(self, message):
        """Encoder une commande par message ROS. Le STM32 applique la calibration de direction."""
        direction = 90 + math.degrees(message.steering_angle)
        vitesse = 4000 + message.speed * 1000
        if not (0 <= vitesse <= 99999 and 0 <= direction <= 999):
            self.get_logger().warn("Consigne Ackermann impossible à encoder sur l’UART")
            return

        trame = f'v{int(vitesse):05d}d{int(direction):03d}\r'.encode('ascii')
        erreur = self._ecrire_trame(trame)
        if erreur:
            self.get_logger().error(erreur)

    def _ecrire_trame(self, trame):
        if self._resynchroniser_ecriture:
            # Invalider un éventuel fragment avant d'envoyer la nouvelle trame.
            trame = b'!\r' + trame
        try:
            self._resynchroniser_ecriture = port_serie.write(trame) != len(trame)
        except (s.SerialException, OSError) as exc:
            self._resynchroniser_ecriture = True
            return f"Erreur d’écriture série : {exc}"
        if self._resynchroniser_ecriture:
            return "Écriture série incomplète"
        return None

    def _envoyer_profil(self, profil):
        """Valider et envoyer les huit champs du profil dans une seule trame."""
        nom = profil['nom_affiche']
        kp, ti = profil['kp'], profil['ti']
        centre = profil['direction_centre_deg']
        offset = profil['direction_offset_deg']
        gauche = profil['direction_gauche_deg']
        droite = profil['direction_droite_deg']
        watchdog = profil['watchdog_ms']
        if not (re.fullmatch(r'[ -~]{1,16}', nom) and ',' not in nom
                and 0 <= kp <= 1 and 0.05 <= ti <= 10
                and -30 <= droite < centre < gauche <= 30
                and -25 <= offset <= 25 and 100 <= watchdog <= 10000):
            self.get_logger().info(REPONSES_PROFIL[b'invalide'])
            return False

        self._profil_id = self._profil_id % 99999999 + 1
        self._profil_resultat = None
        trame = (
            f'p,{self._profil_id},{round(kp * 1_000_000)},{round(ti * 1_000_000)},'
            f'{centre},{offset},{gauche},{droite},{watchdog},{nom}\r'
        ).encode('ascii')
        erreur = self._ecrire_trame(trame)
        if erreur:
            self.get_logger().info(f"Profil STM32 non envoyé, {erreur}")
            return False
        self._profil_en_attente = time.monotonic() + PROFIL_ATTENTE_S
        return True

    def _verifier_reponse_profil(self):
        if self._profil_en_attente is not None and time.monotonic() >= self._profil_en_attente:
            self._profil_en_attente = None
            self.get_logger().info('Aucune réponse du STM32 au profil')

    def _modifier_profil(self, parametres):
        """Attendre la confirmation STM32 avant de valider la modification côté ROS."""
        modifications = {p.name: p.value for p in parametres if p.name in PROFIL_DEFAUT}
        if not modifications:
            return SetParametersResult(successful=True)
        if self._profil_demarrage is not None or self._profil_en_attente is not None:
            return SetParametersResult(successful=False, reason="Profil STM32 de démarrage en cours")
        if any(type(valeur) is not type(PROFIL_DEFAUT[nom]) for nom, valeur in modifications.items()):
            return SetParametersResult(successful=False, reason="Type de paramètre du profil invalide")

        profil = {nom: self.get_parameter(nom).value for nom in PROFIL_DEFAUT}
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
            return SetParametersResult(successful=True)
        return SetParametersResult(successful=False, reason="Profil STM32 non confirmé")

    def _decoder_reponse_profil(self, trame):
        """Associer la réponse au profil en cours grâce à son identifiant UART."""
        match = re.fullmatch(rb'p,([0-9]{1,8}),(ok|invalide|mouvement|expire)', trame)
        if match and self._profil_en_attente is not None and int(match[1]) == self._profil_id:
            self._profil_resultat = match[2]
            self._profil_en_attente = None
            self.get_logger().info(REPONSES_PROFIL[self._profil_resultat])

    def _lire_port_serie_callback(self):
        """Envoyer le profil initial dès que la télémétrie confirme que le STM32 répond."""
        self._lire_port_serie()
        self._verifier_reponse_profil()
        if self._profil_demarrage is not None:
            if self._telemetrie_recue:
                self._profil_demarrage = None
                self._envoyer_profil({nom: self.get_parameter(nom).value for nom in PROFIL_DEFAUT})
            elif time.monotonic() >= self._profil_demarrage:
                self._profil_demarrage = None
                self.get_logger().info('Aucune télémétrie du STM32 pour envoyer le profil de démarrage')

    def _lire_port_serie(self):
        """Conserver les fragments et distribuer les lignes CRLF une fois complètes."""
        try:
            donnees = port_serie.read(min(port_serie.in_waiting, LECTURE_MAX_OCTETS))
        except (s.SerialException, OSError) as exc:
            self.get_logger().error(f"Erreur de lecture série : {exc}")
            return

        for octet in donnees:
            if octet == ord('\n'):
                if not self._ligne_rx_trop_longue and self._ligne_rx.endswith(b'\r'):
                    trame = self._ligne_rx[:-1]
                    if trame.startswith(b'p,'):
                        self._decoder_reponse_profil(trame)
                    else:
                        self._decoder_trame_stm32(trame)
                self._ligne_rx.clear()
                self._ligne_rx_trop_longue = False
            elif len(self._ligne_rx) < TELEMETRIE_MAX_OCTETS:
                self._ligne_rx.append(octet)
            else:
                self._ligne_rx_trop_longue = True

    def _decoder_trame_stm32(self, trame):
        """ 
        Décode le format "v%5uu%3ub%4uy%6dw%6d" du STM32
        """
        try:
            # Cette regex cherche l'ordre exact des lettres v, u, b, y, w et capture les nombres (positifs ou négatifs) entre elles
            match = re.fullmatch(rb'v\s*(-?\d+)u\s*(-?\d+)b\s*(-?\d+)y\s*(-?\d+)w\s*(-?\d+)', trame)
            
            if match:
                self._telemetrie_recue = True
                # timestamp
                t = self.get_clock().now()
                seconds = t.seconds_nanoseconds()[0]
                nanoseconds = t.seconds_nanoseconds()[1]

                # Extraction des groupes capturés par la regex (convertis en float pour le tableau de debug)
                vitesse_stm32_raw    = float(match.group(1))
                self.distance_us      = float(match.group(2))
                self.tension_batterie = float(match.group(3))
                yaw_raw          = float(match.group(4))
                yaw_rate_raw     = float(match.group(5))

                # calculs
                self.vitesse_stm32 = (vitesse_stm32_raw - 4000) / 1000
                self.yaw = -yaw_raw * YAW_FACTOR
                self.yaw_rate = yaw_rate_raw * GYRO_TO_RADS

                # /stm32_read
                msg_stm32 = Float64MultiArray()
                msg_stm32.data = [
                    float(seconds),         # data[0] -> Timestamp (s)
                    self.vitesse_stm32,     # data[1] -> Vitesse (m/s)
                    self.distance_us,       # data[2] -> Ultrason
                    self.tension_batterie,  # data[3] -> Batterie (mV)
                    self.yaw,               # data[4] -> Yaw (rad)
                    self.yaw_rate,          # data[5] -> Yaw Rate (rad/s)
                    float(nanoseconds)      # data[6] -> Timestamp (ns)
                ]
                self.publisher_debug.publish(msg_stm32)
                
        except Exception as e:
            self.get_logger().warn(f"Échec du décodage de la trame : {trame} | Erreur: {e}")

def main(args=None):
    arret_demande = False

    def demander_arret(_signal, _frame):
        nonlocal arret_demande
        arret_demande = True

    gestionnaire_precedent = signal.signal(signal.SIGTERM, demander_arret)
    noeud = None
    try:
        # Laisser le contexte ROS actif jusqu’à la fin du nettoyage.
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        noeud = NoeudCommande()
        while not arret_demande and rclpy.ok():
            rclpy.spin_once(noeud, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if port_serie.is_open:
            port_serie.close()
        if noeud is not None:
            noeud.destroy_node()
        rclpy.try_shutdown()
        signal.signal(signal.SIGTERM, gestionnaire_precedent)

if __name__ == '__main__':
    main()
