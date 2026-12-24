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

Sur le Mac avec ROS 2 Jazzy installé via Homebrew et Python 3.11,
installer `lark` pour `ros2 launch` et `click` pour la téléopération clavier.
Le dossier utilisateur rend ces modules accessibles au Python Homebrew
utilisé par ROS, même si le workspace a aussi son propre venv.

```sh
pip3.11 install --target "$(python3.11 -m site --user-site)" lark click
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

`navigation.launch.py` démarre le localiseur sélectionné et attend sans limite
que la transformation `map → base_link` soit disponible avant de lancer les
serveurs Nav2. Avec AMCL, donner la pose initiale dans RViz2 pendant cette attente.
Si les repères sont personnalisés, régler `global_frame` et `robot_base_frame`
dans la section `wait_for_localization.ros__parameters` du YAML Nav2.
`localization.launch.py` permet de vérifier où la voiture se situe sur la
carte sans démarrer Nav2. Si ce launch tourne déjà, utiliser
`localizer:=external` pour démarrer ensuite Nav2. Une seule source doit
publier `/map` et `map → odom`.

Utiliser **2D Pose Estimate** dans RViz2 pour donner la pose initiale à AMCL
ou corriger la pose estimée par SLAM Toolbox. Le chargement du graphe SLAM
Toolbox utilise `map_start_pose` dans le YAML de localisation, par défaut
`[0.0, 0.0, 0.0]` en mètres et radians. Vérifier l’alignement du scan avec
la carte avant d’envoyer un objectif avec **2D Goal Pose**. Utiliser une
seule source de commandes de conduite à la fois. Nav2 vérifie la trajectoire
à 1 Hz et la recalcule si elle devient invalide ou si l'objectif change.
Si le Collision Monitor ramène une consigne de mouvement à zéro, Nav2
garde la trajectoire et laisse une seconde à l’obstacle pour se déplacer.
Passé ce délai, il interrompt le suivi. Il essaie un nouveau plan si
la trajectoire a été invalidée, puis le dégagement si la planification
ne peut pas résoudre le blocage. En dehors de ce cas, le contrôleur
signale un manque de progrès après 4 s avec moins de 10 cm parcourus.
Le dégagement demande un recul en ligne droite de 15 cm à
0,10 m/s, avec un délai de 3 s. Le comportement BackUp conserve ses
vérifications de la costmap locale. Les trajectoires Reeds–Shepp peuvent
aussi inclure des reculs avec braquage. Elles passent par le Collision
Monitor et son lidar, puis par le contrôle du sonar pour les consignes
de recul. Le nœud `sonar_backup_guard` limite les deux types de recul à
0,10 m/s et les autorise si `/range` publie depuis `sonar_link` une
distance valide de plus de 30 cm, horodatée depuis moins de 250 ms.
Sinon la consigne est nulle. Les seuils sont dans `nav2_ackermann.yaml`.

Les distances du sonar restent celles du STM32. Le seuil s’applique aux
mesures valides reçues. Une absence d’écho rejetée par le firmware ne
permet pas le recul. Avant d’utiliser le dégagement sur piste, contrôler
la mesure et l'arrêt face à un obstacle arrière, y compris aux coins,
ainsi que la perte du topic `/range`.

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

## Enregistrer un essai Nav2

Sur le Mac, lancer l’enregistrement dans un terminal ROS sur le même domaine
que la Pi avant l’essai.

```sh
ros2 launch high_level record_navigation.launch.py
```

Le bag est créé sous `~/ros2_ws/bags/` avec un nom daté automatiquement.
Utiliser `output:=/chemin/essai` pour choisir un autre dossier. Arrêter avec **Ctrl+C** pour finaliser le bag.
L’enregistrement inclut `/plan`, les commandes avant et après le Collision
Monitor, les deux costmaps et leurs mises à jour, les empreintes, les TF,
l’odométrie et les mesures lidar, sonar et STM32. Le bag inclut aussi
`/collision_monitor_state` et `/cpu_usage`.

Pour enregistrer la charge CPU de la Pi, lancer sur celle-ci
`ros2 run low_level cpu_monitor.py`. Le nœud publie à 1 Hz l’utilisation
CPU totale et par cœur, avec l’horodatage de la Pi. Le bag peut être lancé
sur le Mac. Les topics des nœuds
lancés après le début de l’enregistrement sont découverts automatiquement.

## Téléopération clavier

Avec le [bridge démarré](../low_level/README.md#démarrer-et-vérifier),
lancer la téléopération dans un terminal ROS interactif. En SSH, utiliser
`ssh -t <utilisateur>@<hôte>`. Un poste distant doit partager le domaine ROS.

```sh
ros2 run high_level teleop
```

| Touche | Effet |
| --- | --- |
| ↑ / ↓ | Augmenter ou diminuer la vitesse demandée. |
| ← / → | Modifier le braquage. |
| `u` / `i` | Augmenter ou diminuer le pas de vitesse de 0,05 m/s. |
| `j` / `k` | Augmenter ou diminuer le pas de braquage de 0,5°. |
| `r` | Inverser le signe de la vitesse demandée. |
| `s` | Demander immédiatement 0 m/s et 0° puis maintenir cette consigne. |
| `q` ou Ctrl+C | Envoyer la même consigne et quitter. |

La dernière consigne est maintenue à 20 Hz sur `/cmd_ackermann`.
Si les trames cessent, le watchdog du STM32 demande l’arrêt et recentre
la direction après 500 ms sur Sorbonne1. Le terminal affiche la consigne,
la vitesse mesurée et leur écart à 1 Hz.

| Paramètre | Valeur par défaut |
| --- | --- |
| `topic_name` | `/cmd_ackermann` |
| `linear_speed_increment` | 0,5 m/s |
| `steering_angle_increment_deg` | 20° |
| `afficher_vitesse` | `true` |

Pour des pas plus fins, lancer la commande suivante.

```sh
ros2 run high_level teleop --ros-args \
  -p linear_speed_increment:=0.25 \
  -p steering_angle_increment_deg:=5.0
```
