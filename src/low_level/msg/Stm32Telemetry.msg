# Vitesse signée des roues et mesures IMU exprimées dans base_link.
# Convention du châssis : X vers l’avant, Y vers la gauche, Z vers le haut.
std_msgs/Header header
float64 speed_m_s
# Vrai si le véhicule est arrêté ou si l’IMU a établi le sens de la vitesse.
bool speed_valid
uint32 battery_mv
geometry_msgs/Quaternion orientation
float64 yaw_deg
float64 yaw_rate_rad_s
float64 accel_x_m_s2
float64 accel_y_m_s2
# Validité commune à orientation, yaw_deg, yaw_rate_rad_s et aux accélérations.
bool imu_valid
float64 range_m
bool range_valid
