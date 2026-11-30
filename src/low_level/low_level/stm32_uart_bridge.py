from ackermann_msgs.msg import AckermannDrive
import rclpy
from rclpy.node import Node
import serial as s
import math
import re # pour la lecture
from std_msgs.msg import Float64MultiArray  # /stm32_read

# facteurs pour BNO055 (2 configurations possibles pour GYRO_TO_RAD)
YAW_FACTOR = (2.0 * math.pi) / 5760.0
GYRO_TO_RADS = (math.pi / 180.0) / 16.0  # mode DPS : Résolution de 16 LSB/dps -> rad/s
#GYRO_TO_RADS = 1.0 / 900.0  # mode RPS : 1 LSB = 1/900 rad/s

port_serie = s.Serial(port='/dev/ttyACM0', baudrate=115200, bytesize=8, parity='N',
                      stopbits=1, timeout=0.05, write_timeout=None,
                      xonxoff=False, rtscts=False, dsrdtr=False)

class NoeudCommande(Node):
    def __init__(self):
        super().__init__('stm32_uart_bridge')
        # écriture
        self._vitesse_m_s = 0.0
        self._direction_degre = 0
        self.create_subscription(AckermannDrive, 'cmd_ackermann', self._cmd_ackermann_callback, 1)
        
        # lecture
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
        self._vitesse_m_s = message.speed
        self._direction_degre = math.degrees(message.steering_angle) - 3
        if self._direction_degre > 25:
            self._direction_degre = 25
        elif self._direction_degre < -25:
            self._direction_degre = -25
        try:
            direction = int(float(90 + self._direction_degre))
        except:
            self.get_logger().warn("Bug direction : {}".format(self._direction_degre))
            direction = 90
        vitesse = int(4000 + self._vitesse_m_s * 1000) #4000 vitesse nulle
        port_serie.write(str.encode('v{:05d}d{:03d}\r'.format(vitesse, direction)))
        self.get_logger().info('v{:05d}d{:03d}'.format(vitesse, direction))

    def _lire_port_serie_callback(self):
        try:
            # S'il y a des octets en attente dans le buffer
            if port_serie.in_waiting > 0:
                # Lecture d'une ligne complète se terminant par \n
                ligne_brute = port_serie.readline().decode('utf-8', errors='ignore').strip()
                
                if ligne_brute and ligne_brute.startswith('v'):
                    self._decoder_trame_stm32(ligne_brute)
        except Exception as e:
            self.get_logger().error(f"Erreur de lecture série : {e}")

    def _decoder_trame_stm32(self, trame):
        """ 
        Décode le format "v%5uu%3ub%4uy%6dw%6d" du STM32
        """
        try:
            # Cette regex cherche l'ordre exact des lettres v, u, b, y, w et capture les nombres (positifs ou négatifs) entre elles
            match = re.match(r'v\s*(-?\d+)u\s*(-?\d+)b\s*(-?\d+)y\s*(-?\d+)w\s*(-?\d+)', trame)
            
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
    rclpy.init(args=args)
    noeud = NoeudCommande()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    finally:
        # Recommandé : Fermer proprement le port si le nœud s'arrête
        if port_serie.is_open:
            port_serie.close()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
