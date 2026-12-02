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
colcon build --symlink-install --packages-select low_level high_level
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
| `w` / `x` | Augmenter ou diminuer le pas de vitesse de 0,05 m/s |
| `e` / `c` | Augmenter ou diminuer le pas de direction de 0,5° |
| `s` | Envoyer zéro en vitesse et en direction |
| `q` ou Ctrl+C | Envoyer le neutre puis quitter |

Les flèches et `s` envoient une commande. Les touches de réglage des pas
modifient seulement l’incrément utilisé par les prochaines flèches.
Avec Sorbonne1, le watchdog remet l’ESC au neutre après 500 ms sans
commande valide. Une nouvelle flèche republie la vitesse et la
direction mémorisées. Utiliser `s` pour remettre ces deux valeurs à zéro.

La consigne de direction est affichée et réglée en degrés. Le nœud
la convertit en radians au moment de publier le message `AckermannDrive`.
Les pas restent au moins égaux à 0,05 m/s et 0,5°.

| Paramètre | Valeur par défaut |
| --- | --- |
| `topic_name` | `/cmd_ackermann` |
| `linear_speed_increment` | `0.5` m/s |
| `steering_angle_increment_deg` | `20.0`° |

Exemple de démarrage avec des pas plus fins :

```sh
ros2 run high_level car_teleop --ros-args \
  -p topic_name:=/cmd_ackermann \
  -p linear_speed_increment:=0.25 \
  -p steering_angle_increment_deg:=5.0
```
