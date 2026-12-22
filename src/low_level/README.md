# Interface ROS 2 de la voiture réelle

`low_level` relie ROS 2 au STM32 par USB série, calcule l’odométrie
et fournit les outils de calibration. Le lancement complet démarre
les capteurs et les adaptateurs sélectionnés dans le profil du véhicule.

## Installer sur la Raspberry Pi

La voiture utilise ROS 2 Jazzy et le workspace `~/ros2_ws`.
Connecter le poste au réseau de la voiture, puis ouvrir une session avec
`ssh <utilisateur>@<hôte>` en utilisant les identifiants fournis par l’équipe.

Sur une Pi où Jazzy, Git, `vcs`, `colcon` et un `rosdep` initialisé sont
disponibles, cloner le dépôt dans `~/ros2_ws` s’il n’y est pas déjà.

```sh
git clone --branch stm32-and-low-level https://github.com/SharaineMALARVIJY/Course_2027.git ~/ros2_ws
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
vcs import --skip-existing src < dependencies.repos
rosdep install --from-paths src/low_level src/high_level src/rplidar_ros --ignore-src -y
colcon build --symlink-install --packages-up-to low_level high_level
source install/setup.bash
```

Dans chaque nouveau terminal, charger Jazzy puis
`source ~/ros2_ws/install/setup.bash`. Pour déployer une mise à jour,
vérifier la branche et les modifications locales avec `git status -sb`,
récupérer les commits avec `git pull --ff-only`, puis relancer le build
et les nœuds. Reporter dans le dépôt tout réglage de calibration à conserver
avant de mettre à jour le profil local. Si un type de message change,
reconstruire aussi ses consommateurs. Le [flash du STM32](../../stm32/README.md#compiler-et-flasher)
se fait séparément.

## Démarrer et vérifier

Brancher le STM32 à la Pi. Le bridge ouvre `/dev/ttyACM0` à
115200 bauds, en 8N1. Pour lancer le véhicule avec la configuration du profil :

```sh
ros2 launch low_level car_bringup.launch.py profil:=Sorbonne1
```

Le lancement historique avec le lidar et l’odométrie est disponible sous
`ros2 launch low_level lidar_bringup.launch.py`.

Pour démarrer uniquement le bridge, par exemple lors d’un diagnostic
série, utiliser cette commande à la place du lancement complet :

```sh
ros2 run low_level bridge_stm32.py --ros-args -p profil:=Sorbonne1
```

Dans un autre terminal :

```sh
ros2 topic hz /stm32
ros2 topic echo --once --qos-durability transient_local /bridge_stm32/profil_applique
```

Avec le réglage standard, `/stm32` publie autour de 40 Hz.
Une fois le profil confirmé, utiliser la [téléopération clavier](../high_level/README.md)
ou un autre producteur de commandes Ackermann.

## Configurer le profil matériel

`car_bringup.launch.py` lit le profil du véhicule. Le STM32 reçoit le bloc
`bridge_stm32.ros__parameters`. Les autres blocs règlent les nœuds ROS de la Pi.

| Clé | Rôle |
| --- | --- |
| `geometrie.empattement_m` | Empattement commun à la conversion et à la calibration du braquage, soit 0,257 m sur Sorbonne1. |
| `odom.enabled` | Démarre l’odométrie STM32. Activée par défaut. |
| `twist_to_ackermann.enabled` | Démarre le convertisseur de commandes Twist → Ackermann. Désactivé par défaut. |
| `twist_to_ackermann.input_topic`, `twist_to_ackermann.output_topic` | Topics d’entrée et de sortie du convertisseur. Par défaut `/cmd_vel` et `/cmd_ackermann`. |
| `sonar.publish_range` | Publie `/range` depuis la télémétrie STM32. Activer aussi `bridge_stm32.ros__parameters.sonar_actif` pour obtenir les mesures. |
| `imu.publish_imu` | Publie l’orientation STM32 valide sous `/imu`. L’odométrie lit le cap directement dans `/stm32`. |
| `lidar.enabled`, `camera_pi.enabled`, `realsense.enabled` | Démarrent les pilotes des capteurs. Chaque bloc `parameters` comporte les réglages du pilote. |

Pour utiliser une odométrie ou un scan produit par un autre nœud, régler
respectivement `odom.enabled: false` ou `lidar.enabled: false` et fournir
`/odom` ou `/scan` ainsi que leurs TF depuis cette autre source.
Le lancement publie `base_footprint → base_link`.

Les poses des capteurs et la calibration de la caméra se règlent avec
[les mesures de montage et de calibration](#mesurer-les-poses-et-calibrer-les-capteurs).

Les anciens profils restent utilisables pour les capteurs, l’odométrie,
l’empattement et le convertisseur. Après avoir démarré `car_bringup` sur la
Pi, utiliser `mapping.launch.py` pour cartographier ou
`navigation.launch.py` pour naviguer. Pour Nav2, activer aussi
`twist_to_ackermann.enabled` dans le profil matériel. Le choix de la carte et
du localiseur se fait dans la mission `high_level`. RViz2 se lance sur le Mac.
Voir les [commandes et réglages de high_level](../high_level/README.md#cartographier-et-naviguer).

Le module Pi utilise `camera_ros`, importé dans `src/camera_ros` par
`vcs import`. Sur la Pi Sorbonne1, le module IMX708 utilise la libcamera
Raspberry Pi déjà installée sous `/usr/local`. Pour compiler le pilote dans
le workspace avec cette bibliothèque, depuis `~/ros2_ws` :

```sh
source /opt/ros/jazzy/setup.bash
PKG_CONFIG_PATH="/usr/local/lib/aarch64-linux-gnu/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}" \
  colcon build --symlink-install --packages-select camera_ros --allow-overriding camera_ros
source install/setup.bash
```

La RealSense utilise `realsense2_camera`. Les pilotes caméra sont
nécessaires seulement si le capteur correspondant est activé. Vérifier
la résolution et les flux disponibles sur le modèle monté. Pour le sonar
SRF10, `/range` reprend la plage de
[covariances_capteurs.yaml](config/covariances_capteurs.yaml) et exclut
les trames invalides ou hors plage.

### Mesurer les poses et calibrer les capteurs

Chaque pose de montage est écrite `[x, y, z, roll, pitch, yaw]` en mètres et
radians à partir de `base_link`. Mesurer avec le repère du véhicule
(X vers l’avant, Y vers la gauche, Z vers le haut) et garder une origine
commune à tous les capteurs. Dans le [modèle TT-02](../webots_sim/resource/TT02_jaune_cam.urdf),
le milieu de l’essieu arrière définit cette origine. Pour vérifier
l’empattement réel, mesurer de centre de roue à centre de roue sur les deux
côtés, roues droites. Le [TT-02 standard](https://www.tamiya.com/english/products/57986/index.html),
Webots et l’archive utilisent 257 mm.

| Capteur | Référence disponible et mesure à reporter |
| --- | --- |
| Lidar | [Le lancement de 2026](../../archive_rosconfr2026/monPaquetCoVAPSYR/launch/car_bringup.launch.py) utilisait `[0.10, 0, 0.10, 0, 0, π]`, repris dans Sorbonne1. |
| Sonar SRF10 | Sorbonne1 reprend la position du sonar arrière commenté dans [Webots](../webots_sim/protos/TT02_2025a_camera.proto), à `[-0.20, 0, 0.05]`. Le yaw de π oriente l’axe X de `sonar_link` vers l’arrière avec Z vers le haut. Vérifier la position au milieu des deux transducteurs et l’orientation du faisceau sur la voiture. |
| Caméra Pi | Sorbonne1 reprend la pose mécanique `[0.245, 0, 0.105, 0, 0, 0]` de [l’URDF simulé](../webots_sim/resource/TT02_jaune_cam.urdf). Vérifier que le centre de l’objectif et la direction de visée correspondent au montage réel. Le lancement de la [caméra réelle en 2026](../../archive_rosconfr2026/monPaquetCoVAPSYR/launch/camera.launch.py) réglait la sortie à 800 × 600. |
| RealSense | Le pilote fournit les intrinsics dans `camera_info` et les TF internes de la caméra. Mesurer la pose de montage du repère racine du pilote, `camera_link` par défaut. Si le pilote renomme son repère, faire correspondre `realsense.frame_id`. [Repères RealSense ROS](https://github.com/realsenseai/realsense-ros) |

Dans Sorbonne1, `camera_pi.pose` décrit la pose du support
`pi_camera_link`, avec X dans la direction de visée et Z vers le haut
pour un montage horizontal. Quand la caméra est activée, le launch ajoute la
rotation standard vers `pi_camera_optical_frame`, utilisé dans les images.
Avec `pose: null`, une TF externe peut relier `base_link` au support.
Les anciens profils sans `mount_frame_id` continuent à décrire directement
la pose du repère optique. [Convention ROS REP 103](https://www.ros.org/reps/rep-0103.html)

Pour vérifier le sonar, activer `sonar.publish_range` et `sonar_actif`,
puis comparer `/range` à plusieurs distances connues face à une cible
plane et perpendiculaire au faisceau. Sans série de mesures, la variance
reste inconnue. La portée et l’ouverture nominales viennent de
[covariances_capteurs.yaml](config/covariances_capteurs.yaml).

**Calibration intrinsèque de la caméra Pi.** Fixer la résolution de sortie
et, si nécessaire, le mode capteur avec `rpicam-hello --list-cameras` sur
la Pi lorsqu’il est installé. Activer `camera_pi.enabled` pour la
calibration, puis repérer les noms réels des interfaces.

```sh
ros2 topic list | rg '/camera_pi/.*/image_raw$'
ros2 service list | rg '/camera_pi/.*/set_camera_info$'
```

Depuis un poste avec `camera_calibration` et le même domaine ROS, utiliser
les chemins trouvés ci-dessus. L’exemple suppose un damier de 8 × 6
intersections intérieures et des cases de 25 mm.

```sh
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 --ros-args \
  -r image:=/camera_pi/camera/image_raw \
  -r camera/set_camera_info:=/camera_pi/camera/set_camera_info
```

Présenter le damier à plusieurs distances et angles, y compris vers les
bords de l’image, puis choisir **Calibrate** et **Save**. Récupérer
`ost.yaml` dans `/tmp/calibrationdata.tar.gz` sur le poste qui exécute
l’outil. Copier ce fichier sur la Pi, renseigner son URL `file:///`
dans `camera_pi.parameters.camera_info_url` et relancer le pilote.
Vérifier la résolution et la matrice `k` du topic `camera_info`. Si le mode
capteur ou la résolution change, vérifier la calibration pour le nouveau
flux. [Tutoriel camera_calibration](https://index.ros.org/p/camera_calibration/)

### Comparer les capteurs avec le lidar

Voiture immobile sur un sol plat, viser un mur vertical et mat, large et
sans obstacle dans le secteur observé. La commande ajuste la droite du
mur à partir de vingt scans. Donner avec `--distance` la distance
approximative depuis le lidar, en mètres. Le résidu affiché mesure la
cohérence de l’ajustement. Slamtec annonce une exactitude de ±30 mm pour
le C1 dans ses conditions d’essai.
[Spécifications du C1](https://www.slamtec.com/en/c1/spec)

Pour le sonar arrière, activer `sonar_actif` et `sonar.publish_range`.
Placer la voiture dos à un mur assez large pour rester visible dans le
scan de part et d’autre du châssis. Refaire la mesure à deux ou trois
distances et garder la voiture à l’arrêt pendant chaque acquisition.

```sh
ros2 run low_level mesure_mur_lidar.py --cote arriere --distance 0.9 --sonar
```

La commande compare la médiane de `/range` à la distance attendue sur
l’axe de `sonar_link`. Un écart constant peut venir à la fois de la pose
du sonar et de son biais de mesure. Une cote approximative depuis les
transducteurs suffit pour aider à les distinguer.

Pour la caméra Pi, calibrer d’abord le flux avec la mire et vérifier
`camera_info`. Fixer ensuite un damier à plat sur un mur mat devant la
voiture, à la hauteur visible par la caméra. Le lidar doit voir ce même
mur. Utiliser une mire papier plaquée sur la surface pour cette mesure.
Garder le damier immobile, visible en entier et à environ 0,7 à 1,2 m.
Indiquer la taille réelle d’une case et les coins intérieurs.

```sh
ros2 run low_level mesure_mur_lidar.py --distance 0.9 --camera 0.025 --damier 8 6
```

L’outil estime `camera_pi.pose[0]` et affiche son recul par rapport au
lidar. Il utilise l’orientation et le décalage latéral déjà déclarés
dans les TF, donc vérifier d’abord que la caméra regarde bien vers le
mur avec le roulis et le tangage du montage renseignés. Refaire la
mesure à une autre distance avant de reporter la valeur. Si le montage
est centré, `y = 0` est le point de départ commun. Mesurer au mètre la
hauteur relative des capteurs et l’empattement, que le scan horizontal
du mur ne détermine pas. L’outil affiche les résultats et ne modifie
pas le profil.

## Fonctionnement du bridge STM32

Le bridge convertit les consignes Ackermann en trames série, reconstitue
les lignes de télémétrie et publie le dernier échantillon frais.
Le STM32 émet à 40 Hz. Le paramètre ROS `publication_hz` règle la
publication du bridge entre 20 et 40 Hz.

| Interface | Rôle |
| --- | --- |
| `/cmd_ackermann` | Entrée `AckermannDrive`. Vitesse en m/s, braquage en radians. |
| `/stm32` | [Télémétrie typée](msg/Stm32Telemetry.msg) dans `base_link`. Vitesse signée, batterie, orientation, accélérations, rotation autour de Z et distance sonar. |
| `/stm32_debug` | [Diagnostic de propulsion](msg/Stm32Debug.msg), activé par `telemetrie_debug`. |
| `/bridge_stm32/profil_applique` | Dernier profil acquitté par le STM32, disponible pour les abonnés tardifs. |
| `/odom` | Odométrie calculée à partir de la vitesse signée et du cap. Le nœud publie aussi la transformation `odom → base_footprint`. |

`imu_valid` et `range_valid` qualifient les mesures IMU et sonar, qui
peuvent conserver des valeurs antérieures. L’odométrie suspend son
intégration quand l’IMU est invalide. `speed_sign_confirmed` indique un
sens confirmé par la mesure ou un arrêt confirmé. En mouvement, la
vitesse peut être signée d’après l’ESC avec cet indicateur à faux.
Les [conversions des capteurs](../../stm32/README.md#conversion-des-mesures)
et l’[inventaire des covariances](config/covariances_capteurs.yaml)
précisent les unités et les données de bruit disponibles.

## Choisir et régler un profil

Le nœud charge [Sorbonne1](config/sorbonne1.yaml) par défaut. Le
paramètre `profil` sélectionne au démarrage un YAML du paquet dont le
nom correspond au profil en minuscules. Les paramètres sont rangés sous
`bridge_stm32.ros__parameters`.

Au démarrage, le bridge envoie le profil après la première télémétrie.
Le STM32 l’applique en RAM si la sortie PWM est au neutre et la consigne
de vitesse est nulle ou inactive, dans l’état `ESC_NEUTRE` ou
`ESC_INITIALISATION`. Au Neutre, le profil est accepté même si la roue
tourne. Le profil définit notamment les seuils PWM, les offsets et les
butées de direction, les gains de propulsion et le délai du watchdog.
Sur Sorbonne1, le watchdog vaut 500 ms et le sonar est désactivé.

Le format UART `pwm3` exige des versions compatibles du firmware et du bridge. Le watchdog demande un arrêt régulé. Le démarrage et le désarmement explicite incluent une poussée avant de 40 ms. Les profils UART antérieurs à `pwm3` sont refusés. Voir les [essais ESC](../../stm32/machine-etats-esc.md) avant roulage. Le bloc UART
`pwm3,min_av,max_av,min_ar,max_ar,seuil_armement_ar` remplace les deux plafonds de vitesse
après le filtre de fourche. Les anciens YAML sans seuils reçoivent les
valeurs par défaut. Les anciennes clés de vitesse ne limitent plus les
consignes. La plage encodable reste de −4,000 à +95,999 m/s.
Les seuils sont des entiers en µs et doivent respecter
`1000 ≤ max_ar < min_ar < 1480 < min_av < max_av ≤ 2000`.

À l’arrêt, on peut par exemple demander l’activation du sonar sur un
véhicule équipé ou afficher le diagnostic de propulsion :

```sh
ros2 param set /bridge_stm32 sonar_actif true
ros2 param set /bridge_stm32 telemetrie_debug true
ros2 topic echo --once /stm32_debug
```

Vérifier l’acquittement du STM32 dans le terminal ou sur
`/bridge_stm32/profil_applique`. Pour conserver un réglage au prochain
démarrage, modifier le YAML. À l’arrêt normal, le bridge demande 0 m/s et 0° puis le retour au [profil embarqué](config/default_stm32.yaml)
une fois que la télémétrie indique une vitesse nulle et que `speed_sign_confirmed`
vaut `true`. Si les commandes cessent brutalement, le watchdog du STM32 prend le relais.

### Arrêt et perte de commandes

Chaque message `/cmd_ackermann` produit une seule trame. Le bridge ne répète
pas la dernière vitesse. Pour arrêter dans les deux sens, publier `speed = 0.0`.
Le STM32 gère le freinage, la roue libre et le désarmement. Une vitesse
négative demande le recul. Le watchdog embarqué applique une consigne nulle
si les trames valides cessent.

Les calibrations publient zéro pendant le suivi de l’arrêt et attendent une
vitesse nulle confirmée pendant 350 ms avant de poursuivre. La calibration
du braquage maximal conserve l’angle du passage pendant cette phase.
Le bridge demande 0 m/s et 0° si l’éditeur du profil temporaire disparaît
ou perd son exclusivité, puis tente de restaurer le profil initial.

### Paramètres de profil

Les valeurs ci-dessous correspondent au
[profil Sorbonne1](config/sorbonne1.yaml). Les plages sont celles
acceptées par le bridge.

| Paramètre | Sorbonne1 | Effet et valeurs acceptées |
| --- | --- | --- |
| `nom_affiche` | `-Sorbonne1 2027-` | Nom sur l’écran. 1 à 16 caractères ASCII imprimables, virgule exclue. |
| `angle_max_gauche_deg`, `angle_max_droite_deg` | +25° / −25° | Angles véhicule initiaux, à mesurer. Gauche positive, droite négative, jusqu’à 90° en valeur absolue, résolution 0,1°. Deux champs signés en dixièmes après Ti arrière. |
| `direction_centre_deg` | 0° | Angle de référence et de retour lorsque la commande expire. Entier strictement entre les butées. |
| `direction_offset_avant_deg`, `direction_offset_arriere_deg` | −2,5° / −8,1° | Corrections de braquage selon le signe de la consigne. De −25° à +25°, par pas de 0,1°. Une consigne de vitesse nulle utilise l’offset avant tant que la commande reste active. |
| `direction_gauche_deg`, `direction_droite_deg` | +28° / −21° | Positions servo aux angles maximaux. Entiers avec `−30 ≤ droite < centre < gauche ≤ 30`. |
| `pwm_min_av_us`, `pwm_max_av_us` | 1545 / 1850 µs | Début et pleine puissance avant. Le minimum sert aussi au réarmement. |
| `pwm_min_ar_us`, `pwm_max_ar_us` | 1370 / 1065 µs | Début et pleine puissance arrière. La largeur diminue quand l’effort augmente. |
| `watchdog_ms` | 500 ms | Délai sans consigne valide avant consigne de vitesse nulle et recentrage. Entier de 100 à 10 000 ms. |
| `fourche_filtre_us` | 20 µs | Durée minimale à l’état bas d’une impulsion de la fourche. Entier de 1 à 100 µs. À augmenter progressivement si la vitesse fluctue à l’arrêt. Voir le [réglage du filtre](../../stm32/README.md#régler-le-filtre-de-la-fourche-optique). |
| `kp_avant`, `kp_arriere` | 0,050 / 0,050 | Gains proportionnels du PI, de 0 à 1. |
| `ti_avant`, `ti_arriere` | 0,480 / 0,200 s | Temps d’intégration du PI, de 0,05 à 10 s. À Kp fixe, un Ti plus court accélère la correction intégrale. |
| `integrale_max_avant`, `integrale_max_arriere` | 1,00 / 0,30 | Bornes en valeur absolue de la contribution intégrale, de 0 à 1. |
| `anticipation_facteur` | 0,128 par m/s | Commande ajoutée par m/s de vitesse cible, commune aux deux sens. De 0 à 99,999999. |
| `anticipation_max` | 0,048 | Plafond de cette anticipation, de 0 à 1 en commande normalisée. |
| `pwm_seuil_armement_ar_us` | 1425 µs | PWM maximal de préparation du recul. Entier entre `pwm_min_ar_us` et 1429 inclus. Les corrections plus faibles donnent le neutre, sauf demande de recul. |
| `frein` | 1,0 | Coefficient global k du PI en freinage, de 0,000001 à 5. Les profils avec frein négatif doivent être migrés. |
| `sonar_actif` | `false` | Active la lecture du SRF10. Booléen. |
| `telemetrie_debug` | `false` | Ajoute les données de propulsion publiées sur `/stm32_debug`. Booléen. |

`profil` sélectionne le fichier au démarrage et `publication_hz` règle la
cadence ROS du bridge. Ces deux paramètres pilotent le nœud ROS.

## Calibrer les angles maximaux de direction

Suivre le [guide de calibration des angles maximaux](README_calibration_direction_max.md)
pour préparer la voiture, lancer les allers-retours automatiques et vérifier
les quatre valeurs enregistrées dans le profil.

Avant le premier départ, mesurer l’empattement, vérifier les limites du
servo et arrêter les autres sources de commandes Ackermann. **Entrée**
lance la série ou demande une pause. Après les deux balayages, **q**
valide les résultats. **Ctrl+C** permet de quitter avant validation.

Calibrer ensuite les offsets de ligne droite avec le nœud ci-dessous.

## Calibrer les offsets de direction

Démarrer le bridge, arrêter les autres sources de `/cmd_ackermann` et
placer le véhicule en ligne droite, avec 3,5 m libres par défaut,
arrêt compris.

```sh
ros2 run low_level calibration_direction2.py --ros-args -p profil:=Sorbonne1
```

**Entrée** lance, suspend ou reprend après immobilisation et repositionnement.
Le nœud commence par la référence du YAML de chaque sens (à défaut, le profil
actif), puis compare les voisins et affine par pas de 0,2°. Si la dérive dépasse
encore la tolérance et diminue au bord de la plage testée, le nœud peut
explorer 1° plus loin sur un trajet court. Chaque nouveau candidat compte
dans le budget d’affinage et reste dans la plage autorisée de ±25°. Chaque offset
différent de la valeur active est temporaire. Le bridge rétablit le profil
précédent entre les passages et après interruption. Attendre son acquittement.

Les comparaisons et affinages utilisent au plus 1,5 m par branche
(`distance_comparaison_m`), arrêt compris. Les vérifications finales passent
automatiquement à 3,5 m (`distance_max_m`) après les deux recherches.
Prévoir la piste entière avant le premier départ.

À la limite de cap (25°), la voiture s’arrête. Le candidat est exclu des
répétitions et de l’enregistrement. À partir de 0,35 m de mesure utile,
le signe de sa dérive aide à choisir le prochain pas. Replacer la voiture
puis appuyer sur **Entrée**. Une perte de télémétrie ou une pause manuelle
ne pénalise pas le candidat. Si tous les offsets d’un sens sont écartés,
vérifier le montage et les références avant une nouvelle série.

**q** arrête le véhicule et
enregistre dans le YAML les meilleurs offsets mesurés après
acquittement, y compris les résultats provisoires en cas de sortie
anticipée. **Ctrl+C** quitte sans écrire le YAML.

Pour comparer uniquement les offsets arrière, lancer le nœud avec `-p sens:=arriere`.
Les candidats par défaut sont −4,7°, −4,3° et −3,9°, configurables avec
`candidats_arriere_deg`. Les branches avant servent au transit avec
l’offset avant du YAML. Seul l’offset arrière peut être enregistré.
Le bridge doit avoir chargé ce YAML avant le départ.

## Calibrer la propulsion

Après la direction, sur une zone dégagée avec le bridge actif, lancer
une étape à la fois :

```sh
ros2 run low_level calibration_propulsion1.py --ros-args -p profil:=Sorbonne1 -p distance_max_m:=4.0
ros2 run low_level calibration_propulsion2.py --ros-args -p profil:=Sorbonne1 -p distance_max_m:=4.0
ros2 run low_level validation_propulsion.py --ros-args -p profil:=Sorbonne1 -p distance_max_m:=4.0
```

| Étape | Travail effectué |
| --- | --- |
| 1 | Mesurer le suivi de vitesse et comparer les gains PI en avant et en arrière. Facultative si le PI du profil actif sert de référence. |
| 2 | Comparer les réglages de l’anticipation et les bornes d’intégrale. |
| 3 | Répéter les paliers avec le profil actif pour contrôler les résultats. |

**Entrée** lance ou reprend la campagne. Si la distance manque, le nœud
s’arrête et attend que l’opérateur repositionne la voiture. Après une
étape 1 ou 2 terminée, **q** applique puis sauvegarde les réglages retenus
après acquittement. Une étape incomplète rétablit les réglages de départ.
L’étape 3 affiche le bilan. Les calibrateurs s’appuient sur le STM32 et
la zone dégagée par l’opérateur. Le lidar et le sonar ne servent pas à
la détection d’obstacles pendant ces essais.
