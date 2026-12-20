# Téléopération clavier

Le nœud `teleop` commande la voiture depuis un terminal et affiche
la vitesse mesurée par le STM32.

## Démarrer

Installer `high_level` et `low_level` en suivant le
[guide d’installation sur la Pi](../low_level/README.md#installer-sur-la-raspberry-pi).
Avec le [bridge déjà démarré](../low_level/README.md#démarrer-et-vérifier),
ouvrir un second terminal interactif. En SSH, demander un terminal
avec `ssh -t <utilisateur>@<hôte>`.

```sh
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run high_level teleop
```

Le clavier peut aussi tourner sur un autre ordinateur si le paquet
y est installé et si les nœuds partagent le même domaine ROS.
Utiliser une seule source de commandes de conduite à la fois.

## Commandes

| Touche | Effet |
| --- | --- |
| ↑ / ↓ | Augmenter ou diminuer la vitesse demandée. |
| ← / → | Modifier le braquage. |
| `u` / `i` | Augmenter ou diminuer le pas de vitesse de 0,05 m/s. |
| `j` / `k` | Augmenter ou diminuer le pas de braquage de 0,5°. |
| `r` | Inverser le signe de la vitesse demandée. |
| `s` | Demander immédiatement 0 m/s et 0° puis maintenir cette consigne. |
| `q` ou Ctrl+C | Envoyer la même consigne et quitter. |

## Fonctionnement et réglages

Après la première commande, le nœud publie un message `AckermannDrive`
sur `/cmd_ackermann` à 20 Hz. Les limites clavier sont −4 à +20 m/s
et ±30°. Le profil du STM32 calibre le braquage et les PWM de traction.
Il ne plafonne plus la consigne de vitesse.

Avec le [firmware pwm3](../../stm32/README.md), **s** demande l’arrêt dans
les deux sens, même sans télémétrie. Le STM32 choisit le freinage ou la roue
libre. Une consigne négative demande le recul.

Le clavier maintient la dernière consigne même sans nouvelle touche.
Le watchdog du STM32 intervient si les trames de commande cessent
(500 ms sur Sorbonne1). Il impose une vitesse nulle et recentre la direction.

La vitesse mesurée, la consigne et leur écart s’affichent à 1 Hz.
Une mesure indisponible est signalée à l’écran.

| Paramètre | Valeur par défaut |
| --- | --- |
| `topic_name` | `/cmd_ackermann` |
| `linear_speed_increment` | 0,5 m/s |
| `steering_angle_increment_deg` | 20° |
| `afficher_vitesse` | `true` |

Exemple de démarrage avec des pas plus fins :

```sh
ros2 run high_level teleop --ros-args \
  -p linear_speed_increment:=0.25 \
  -p steering_angle_increment_deg:=5.0
```
