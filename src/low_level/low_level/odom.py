#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
from low_level.msg import Stm32Telemetry
from nav_msgs.msg import Odometry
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
        self.create_subscription(Stm32Telemetry, 'stm32', self._stm32_callback, 10)

        # Publisher /odom
        self.publisher_odom = self.create_publisher(Odometry, 'odom', 10)
        
        # tf
        self.odom_frame = 'odom'
        self.base_frame = 'base_footprint'
        self.tf_broadcaster = TransformBroadcaster(self)
        
        self.get_logger().info('Nœud Odométrie')

    def _stm32_callback(self, msg):
        if not msg.imu_valid:
            # La prochaine mesure valide établira une nouvelle référence temporelle.
            self.last_time = None
            return

        current_time = rclpy.time.Time.from_msg(msg.header.stamp)
        vitesse = msg.speed_m_s
        yaw_rate = msg.yaw_rate_rad_s
        # Le quaternion donne le cap plan. Le gyro Z donne la vitesse angulaire.
        q = msg.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        if self.last_time is not None:
            dt = (current_time - self.last_time).nanoseconds / 1e9
            if 0.0 < dt <= 0.5:
                vitesse_moyenne = (self.last_vitesse + vitesse) / 2.0
                # Moyenne angulaire sur l’arc court, y compris au passage de ±pi.
                diff_yaw = self.yaw - self.last_yaw
                yaw_moyen = self.last_yaw + math.atan2(math.sin(diff_yaw), math.cos(diff_yaw)) / 2.0
                self.x += vitesse_moyenne * math.cos(yaw_moyen) * dt
                self.y += vitesse_moyenne * math.sin(yaw_moyen) * dt

        # Mettre à jour la référence même lorsque le pas a été ignoré.
        self.last_time = current_time
        self.last_vitesse = vitesse
        self.last_yaw = self.yaw
        ros_stamp = msg.header.stamp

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
