# Cartographie, navigation et téléopération

## Cartographier et naviguer

Ouvrir des terminaux ROS sur la Pi. Dans le premier, démarrer les capteurs
et l’odométrie. Le profil de Sorbonne1 laisse les deux caméras éteintes.

```sh
ros2 launch low_level car_bringup.launch.py profil:=Sorbonne1
```

### Créer une carte

Dans un second terminal sur la Pi, lancer SLAM Toolbox puis conduire la
voiture avec la téléopération.

```sh
ros2 launch high_level mapping.launch.py
```

Sur le Mac, ouvrir RViz2 avec le même `ROS_DOMAIN_ID` que la Pi. RViz2 reçoit
la carte par ROS et les fichiers de carte restent sur la Pi.

```sh
ros2 launch high_level rviz.launch.py
```

Pendant que la cartographie tourne, enregistrer les deux formats sur la Pi.

```sh
ros2 run high_level save_map circuit
```

La commande crée `~/ros2_ws/maps/circuit/` avec `circuit.yaml` et
`circuit.pgm` pour AMCL, ainsi que `circuit.posegraph` et `circuit.data`
pour SLAM Toolbox. Utiliser `--type occupancy` ou `--type pose-graph` pour
enregistrer un seul format, et `--maps-dir /chemin/cartes` pour changer
la destination. Si la carte existe déjà, l’erreur indique le chemin et
affiche la commande à relancer avec `--overwrite`.

### Se localiser et naviguer

Sur une carte enregistrée, arrêter le launch de cartographie. Pour faire
rouler la voiture avec Nav2, activer `twist_to_ackermann.enabled: true`
dans le profil matériel et relancer `car_bringup`.

| Usage | Commande sur la Pi |
| --- | --- |
| Naviguer avec AMCL | `ros2 launch high_level navigation.launch.py map:=circuit localizer:=amcl` |
| Naviguer avec le graphe SLAM Toolbox | `ros2 launch high_level navigation.launch.py map:=circuit localizer:=slam_toolbox` |
| Vérifier la localisation seule dans RViz2 | `ros2 launch high_level localization.launch.py map:=circuit localizer:=amcl` |
| Naviguer avec la cartographie ou un autre localiseur déjà démarré | `ros2 launch high_level navigation.launch.py localizer:=external` |

`navigation.launch.py` démarre le localiseur sélectionné avec Nav2.
`localization.launch.py` permet de vérifier où la voiture se situe sur la
carte sans démarrer Nav2. Si ce launch tourne déjà, utiliser
`localizer:=external` pour démarrer ensuite Nav2. Une seule source doit
publier `/map` et `map → odom`.

Utiliser **2D Pose Estimate** dans RViz2 pour donner la pose initiale à AMCL
ou corriger la pose estimée par SLAM Toolbox. Le chargement du graphe SLAM
Toolbox utilise `map_start_pose` dans le YAML de localisation, par défaut
`[0.0, 0.0, 0.0]` en mètres et radians. Vérifier l’alignement du scan avec
la carte avant d’envoyer un objectif avec **2D Goal Pose**. Utiliser une
seule source de commandes de conduite à la fois.

### Configurer la mission

[mission_parameters.yaml](config/mission_parameters.yaml) règle le dossier
des cartes, la carte par défaut, le localiseur et les fichiers de
paramètres. La mission fournie démarre Nav2 en mode `external` lorsqu’on
ne lui donne pas de carte.

| Réglages | Fichier |
| --- | --- |
| Cartographie SLAM Toolbox | [slam_toolbox_mapping.yaml](config/slam_toolbox_mapping.yaml) |
| Localisation SLAM Toolbox | [slam_toolbox_localization.yaml](config/slam_toolbox_localization.yaml) |
| Localisation AMCL | [amcl.yaml](config/amcl.yaml) |
| Planification et conduite Nav2 | [nav2_ackermann.yaml](config/nav2_ackermann.yaml) |

Les launches de cartographie, de localisation et de navigation acceptent
`mission:=/chemin/mission_parameters.yaml`. Pour enregistrer une carte
avec la même mission, passer `--mission /chemin/mission_parameters.yaml`
à `save_map`. Les chemins relatifs écrits dans le YAML sont résolus depuis
le dossier de la mission. Les chemins relatifs passés en ligne de commande
sont résolus depuis le terminal.

`map:=` accepte un nom de carte dans `maps_dir`, un YAML pour AMCL ou un
chemin de graphe pour SLAM Toolbox. `map:=/chemin/carte.yaml` sélectionne
AMCL si la mission est en mode `external` et que `localizer:=` est omis.
`params_file:=` remplace les réglages de cartographie dans
`mapping.launch.py` ou ceux de Nav2 dans `navigation.launch.py`.
`rviz.launch.py` accepte `config:=/chemin/vue.rviz`. Pour voir uniquement
le lidar et l’odométrie, sélectionner `odom` comme **Fixed Frame** et
décocher l’affichage **Carte**.

## Téléopération clavier

Le nœud `teleop` commande la voiture depuis un terminal et affiche
la vitesse mesurée par le STM32.

### Démarrer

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

### Commandes

| Touche | Effet |
| --- | --- |
| ↑ / ↓ | Augmenter ou diminuer la vitesse demandée. |
| ← / → | Modifier le braquage. |
| `u` / `i` | Augmenter ou diminuer le pas de vitesse de 0,05 m/s. |
| `j` / `k` | Augmenter ou diminuer le pas de braquage de 0,5°. |
| `r` | Inverser le signe de la vitesse demandée. |
| `s` | Demander immédiatement 0 m/s et 0° puis maintenir cette consigne. |
| `q` ou Ctrl+C | Envoyer la même consigne et quitter. |

### Fonctionnement et réglages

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
