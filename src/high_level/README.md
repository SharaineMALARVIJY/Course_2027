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
ros2 run low_level bridge_stm32.py
```

Dans un second terminal SSH, avec un terminal interactif (`ssh -t`) :

```sh
source ~/ros2_ws/install/setup.bash
ros2 run high_level teleop
```

Le clavier peut aussi tourner sur un autre ordinateur si le paquet y
est installé et que les deux nœuds partagent le même domaine ROS.

## Clavier et réglages

| Touche | Effet |
| --- | --- |
| ↑ / ↓ | Ajouter ou soustraire l’incrément de vitesse |
| ← / → | Ajouter ou soustraire l’incrément de direction |
| `u` / `i` | Augmenter ou diminuer le pas de vitesse de 0,05 m/s |
| `j` / `k` | Augmenter ou diminuer le pas de direction de 0,5° |
| `s` | Stop. Freiner en marche avant, sinon mettre au neutre et recentrer la direction |
| `r` | Inverser le signe de la consigne de vitesse |
| `q` ou Ctrl+C | Envoyer le neutre puis quitter |

Après une première commande, le nœud répète la consigne ordinaire à
20 Hz. Les touches de réglage des pas changent seulement l’incrément
utilisé par les prochaines flèches. Si ce flux s’interrompt, le watchdog
Sorbonne1 met l’ESC au neutre après 500 ms sans commande valide.

Si la téléopération commande l’avant et que `/stm32` rapporte une
vitesse supérieure à 0,035 m/s, `s` envoie une seule consigne de
−0,01 m/s, puis suspend la répétition. Le nœud envoie le neutre dès que
la vitesse mesurée atteint le seuil ou que la télémétrie manque depuis
150 ms. Une autre commande de conduite annule cette séquence.
Avec le firmware actuel, le risque de recul subsiste si le neutre
arrive trop tard.

La consigne de direction est affichée et réglée en degrés. Le nœud
la borne à **−30° et +30°** avant de la convertir en radians pour
publier le message `AckermannDrive`.
Les pas restent au moins égaux à 0,05 m/s et 0,5°.
Les flèches et l’inversion `r` bornent la consigne de vitesse à
**−4,0 à +20,0 m/s**. Le STM32 applique ensuite les limites de vitesse
du profil actif.

Le nœud `/teleop` affiche à **1 Hz** la vitesse mesurée par le STM32,
la consigne et l’écart signé (vitesse mesurée moins consigne). Une
mesure trop ancienne ou invalide est signalée comme indisponible.
Pour désactiver l’affichage en cours de téléopération :

```sh
ros2 param set /teleop afficher_vitesse false
```

| Paramètre | Valeur par défaut |
| --- | --- |
| `topic_name` | `/cmd_ackermann` |
| `linear_speed_increment` | `0.5` m/s |
| `steering_angle_increment_deg` | `20.0`° |
| `afficher_vitesse` | `true` |

Exemple de démarrage avec des pas plus fins :

```sh
ros2 run high_level teleop --ros-args \
  -p topic_name:=/cmd_ackermann \
  -p linear_speed_increment:=0.25 \
  -p steering_angle_increment_deg:=5.0
```
