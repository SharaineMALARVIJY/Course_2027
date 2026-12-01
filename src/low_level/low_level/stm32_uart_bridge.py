from ackermann_msgs.msg import AckermannDrive
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
import serial as s
import signal
import math
import re # pour la lecture
from std_msgs.msg import Float64MultiArray  # /stm32_read

# facteurs pour BNO055 (2 configurations possibles pour GYRO_TO_RAD)
YAW_FACTOR = (2.0 * math.pi) / 5760.0
GYRO_TO_RADS = (math.pi / 180.0) / 16.0  # mode DPS : Résolution de 16 LSB/dps -> rad/s
#GYRO_TO_RADS = 1.0 / 900.0  # mode RPS : 1 LSB = 1/900 rad/s

TELEMETRIE_MAX_OCTETS = 64
LECTURE_MAX_OCTETS = 512

port_serie = s.Serial(port='/dev/ttyACM0', baudrate=115200, bytesize=8, parity='N',
                      stopbits=1, timeout=0, write_timeout=0.05,
                      xonxoff=False, rtscts=False, dsrdtr=False)

class NoeudCommande(Node):
    def __init__(self):
        super().__init__('stm32_uart_bridge')
        # écriture
        self._ecriture_interrompue = False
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

        self.get_logger().info('noeud cree')

    def _cmd_ackermann_callback(self, message):
        direction = 90 + math.degrees(message.steering_angle) - 3
        vitesse = 4000 + message.speed * 1000
        if not (0 <= vitesse <= 99999 and 0 <= direction <= 999):
            self.get_logger().warn("Consigne Ackermann impossible à encoder sur l’UART")
            return

        trame = f'v{int(vitesse):05d}d{int(direction):03d}\r'.encode('ascii')
        if self._ecriture_interrompue:
            # Invalider un éventuel fragment avant d'envoyer la nouvelle commande.
            trame = b'!\r' + trame
        try:
            self._ecriture_interrompue = port_serie.write(trame) != len(trame)
        except (s.SerialException, OSError) as exc:
            self._ecriture_interrompue = True
            self.get_logger().error(f"Erreur d'écriture série : {exc}")
        else:
            if self._ecriture_interrompue:
                self.get_logger().error("Écriture série incomplète")

    def _lire_port_serie_callback(self):
        try:
            donnees = port_serie.read(min(port_serie.in_waiting, LECTURE_MAX_OCTETS))
        except (s.SerialException, OSError) as exc:
            self.get_logger().error(f"Erreur de lecture série : {exc}")
            return

        for octet in donnees:
            if octet == ord('\n'):
                if not self._ligne_rx_trop_longue and self._ligne_rx.endswith(b'\r'):
                    self._decoder_trame_stm32(self._ligne_rx[:-1])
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
