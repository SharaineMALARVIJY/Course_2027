# Téléopération clavier

Le nœud `teleop` commande la voiture depuis un terminal et affiche
la vitesse mesurée par le STM32.

## Démarrer

Installer `high_level` et `low_level` en suivant le
[guide d’installation sur la Pi](../low_level/README.md#installer-sur-la-raspberry-pi).
Avec le [bridge déjà démarré](../low_level/README.md#démarrer-et-vérifier),
ouvrir un second terminal interactif. En SSH, demander un terminal
avec `ssh -t sorbonne@sorbonne.local`.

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
| `s` | Arrêter. En marche avant, une mesure récente au-dessus du seuil déclenche d’abord un freinage. |
| `q` ou Ctrl+C | Envoyer le neutre et quitter. |

## Fonctionnement et réglages

Après la première commande, le nœud publie un message `AckermannDrive`
sur `/cmd_ackermann` à 20 Hz. Les limites clavier sont −4 à +20 m/s
et ±30°. Le STM32 applique ensuite les limites du profil actif.
Si les commandes cessent, son watchdog annule la traction et recentre
la direction.

En marche avant au-dessus de 0,035 m/s, **s** envoie une courte demande
de recul pour déclencher le freinage et suspend les répétitions.
Le nœud envoie le neutre lorsque la vitesse atteint le seuil ou lorsque
la télémétrie manque depuis 150 ms. Un recul reste possible si le
neutre arrive trop tard.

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
