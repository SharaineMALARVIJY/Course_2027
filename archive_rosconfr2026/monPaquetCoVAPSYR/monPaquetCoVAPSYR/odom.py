import rclpy
from rclpy.node import Node
import math
from std_msgs.msg import Float64MultiArray
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDrive
# tf
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

class NoeudOdom(Node):
    def __init__(self):
        super().__init__('odom_node')
        
        # Variables d'état du robot (Position cumulée)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        
        # Mémoire du cycle précédent pour l'intégration trapézoïdale
        self.last_time = None
        self.last_vitesse = 0.0
        self.last_yaw = 0.0
        self.speed_sign = 1

        # Souscription au topic /stm32_read
        self.create_subscription(Float64MultiArray, 'stm32_read', self._stm32_callback, 10)

        #self.create_subscription(AckermannDrive, '/cmd_ackermann', self.cmd_ackermann_callback, 10)
        
        # Publisher /odom
        self.publisher_odom = self.create_publisher(Odometry, 'odom', 10)
        
        # tf
        self.odom_frame = 'odom'
        self.base_frame = 'base_footprint'
        self.tf_broadcaster = TransformBroadcaster(self)
        
        self.get_logger().info('Nœud Odométrie')

    # def cmd_ackermann_callback(self, msg):
    #     if msg.speed < 0.0:
    #         self.speed_sign = -1.0
    #     elif msg.speed > 0.0:
    #         self.speed_sign = 1.0
    #     # Si speed == 0, on garde le dernier signe connu.


    def _stm32_callback(self, msg):
        # Sécurité structurelle pour éviter le crash d'index
        if len(msg.data) < 7:
            return

        # Extraction et reconstruction du temps avec les bonnes variables
        sec = int(msg.data[0])
        ns = int(msg.data[6])
        current_time = rclpy.time.Time(seconds=sec, nanoseconds=ns)

        vitesse = self.speed_sign * msg.data[1]       # en m/s
        yaw_capteur = msg.data[4]    # en rad
        yaw_rate = msg.data[5]       # en rad/s

        # 1. Calcul du Delta T
        if self.last_time is None:
            self.last_time = current_time
            self.last_vitesse = vitesse
            self.last_yaw = yaw_capteur
            return
            
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        # Sécurité temporelle
        if dt <= 0.0 or dt > 0.5:
            return

        # 2. Mise à jour du Yaw actuel
        self.yaw = yaw_capteur

        # 3. Intégration trapézoïdale sécurisée
        vitesse_moyenne = (self.last_vitesse + vitesse) / 2.0
        
        # Sécurité anti-saut de PI à -PI
        diff_yaw = math.atan2(math.sin(yaw_capteur - self.last_yaw), math.cos(yaw_capteur - self.last_yaw))
        yaw_moyen = self.last_yaw + (diff_yaw / 2.0)

        self.x += vitesse_moyenne * math.cos(yaw_moyen) * dt
        self.y += vitesse_moyenne * math.sin(yaw_moyen) * dt

        self.last_vitesse = vitesse
        self.last_yaw = self.yaw
        
        # ... Tout le reste de ton code (quaternions, msg_odom, tf) est parfait !

        # Conversion du temps au format de message ROS 2 pour l'envoi
        ros_stamp = current_time.to_msg()

        # Calcul du Quaternion (réutilisé pour l'Odom et la TF)
        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)

        # 4. Construction du message Odometry pour Nav2
        msg_odom = Odometry()
        msg_odom.header.stamp = ros_stamp
        msg_odom.header.frame_id = self.odom_frame 
        msg_odom.child_frame_id = self.base_frame

        msg_odom.pose.pose.position.x = self.x
        msg_odom.pose.pose.position.y = self.y
        msg_odom.pose.pose.position.z = 0.0

        msg_odom.pose.pose.orientation.x = 0.0
        msg_odom.pose.pose.orientation.y = 0.0
        msg_odom.pose.pose.orientation.z = qz
        msg_odom.pose.pose.orientation.w = qw

        msg_odom.twist.twist.linear.x = vitesse      
        msg_odom.twist.twist.linear.y = 0.0          
        msg_odom.twist.twist.angular.z = yaw_rate    

        self.publisher_odom.publish(msg_odom)

        # 5. tf
        tf = TransformStamped()
        tf.header.stamp = ros_stamp
        tf.header.frame_id = self.odom_frame 
        tf.child_frame_id = self.base_frame
        
        # Traduction (Position X, Y)
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.translation.z = 0.0
        
        # Rotation (Quaternion)
        tf.transform.rotation.x = 0.0
        tf.transform.rotation.y = 0.0
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw

        # Envoi de la transformation sur le topic /tf
        self.tf_broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    noeud = NoeudOdom()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
