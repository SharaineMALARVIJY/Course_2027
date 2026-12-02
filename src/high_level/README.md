# Téléopération clavier

`high_level` publie des commandes `ackermann_msgs/msg/AckermannDrive`.
Le topic par défaut est `/cmd_ackermann`, celui du bridge STM32 de
Sorbonne1. Le nœud reprend les commandes clavier de `car_rosconfr`.

## Installation

Depuis la racine du workspace ROS 2 sur la Pi :

```sh
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select high_level
```

## Démarrage

Dans un premier terminal SSH, avec le STM32 connecté à la Pi :

```sh
source ~/ros2_ws/install/setup.bash
ros2 run low_level stm32_uart_bridge
```

Dans un second terminal SSH, avec un terminal interactif (`ssh -t`) :

```sh
source ~/ros2_ws/install/setup.bash
ros2 run high_level car_teleop
```

Le clavier peut aussi tourner sur un autre ordinateur si le paquet y
est installé et que les deux nœuds partagent le même domaine ROS.

## Clavier et réglages

| Touche | Effet |
| --- | --- |
| ↑ / ↓ | Ajouter ou soustraire l’incrément de vitesse |
| ← / → | Ajouter ou soustraire l’incrément de direction |
| `s` | Envoyer zéro en vitesse et en direction |
| `q` ou Ctrl+C | Envoyer le neutre puis quitter |

Les commandes sont envoyées à chaque touche reconnue. Le watchdog du
STM32 prend le relais quand aucune commande n’est reçue.

| Paramètre | Valeur par défaut |
| --- | --- |
| `topic_name` | `/cmd_ackermann` |
| `linear_speed_increment` | `1.0` m/s |
| `steering_angle_increment` | `0.35` rad |

Exemple de démarrage avec des pas plus fins :

```sh
ros2 run high_level car_teleop --ros-args \
  -p topic_name:=/cmd_ackermann \
  -p linear_speed_increment:=0.25 \
  -p steering_angle_increment:=0.10
```
