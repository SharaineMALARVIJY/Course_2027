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
| `geometrie.empattement_m` | Empattement commun à la conversion et à la calibration du braquage, soit 0,2615 m sur Sorbonne1. |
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

Pour cartographier, naviguer ou ouvrir RViz2, suivre le
[guide high_level](../high_level/README.md#cartographier-et-naviguer).

La caméra Pi utilise `camera_ros`, importé par `vcs import`. Sur Sorbonne1,
compiler ce pilote avec la libcamera Raspberry Pi installée sous `/usr/local`.

```sh
PKG_CONFIG_PATH="/usr/local/lib/aarch64-linux-gnu/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}" \
  colcon build --symlink-install --packages-select camera_ros --allow-overriding camera_ros
source install/setup.bash
```

La RealSense utilise `realsense2_camera`. Chaque pilote est requis si le
capteur correspondant est activé.

### Mesurer les poses et calibrer les capteurs

Le milieu de l’essieu arrière, à la hauteur de son axe, est l’origine de
`base_link`. Mesurer les positions en mètres avec X vers l’avant, Y vers
la gauche et Z vers le haut. Les poses dans le profil suivent l’ordre
`[x, y, z, roll, pitch, yaw]`, avec les angles en radians.

Les poses du lidar, du sonar arrière et de la caméra dans
[Sorbonne1](config/sorbonne1.yaml) sont des estimations du montage réel.
La caméra est à 9 cm derrière le lidar. Sa hauteur relative de 6 cm reste
à vérifier. Le launch ajoute la rotation standard du support
`pi_camera_link` vers `pi_camera_optical_frame`. Pour une pose fournie
par un autre nœud TF, utiliser `pose: null`.

Pour vérifier le sonar, activer `sonar.publish_range` et `sonar_actif`,
puis comparer `/range` à plusieurs distances connues face à une cible
plane et perpendiculaire au faisceau. La portée et l’ouverture nominales
sont décrites dans [covariances_capteurs.yaml](config/covariances_capteurs.yaml).

**Calibration intrinsèque de la caméra Pi.** Quand `camera_pi.enabled`
vaut `true`, le pilote charge le
[YAML IMX708 à 640 × 480](config/sorbonne1_imx708_640x480.yaml) et publie
les matrices dans `/camera_pi/camera/camera_info` (`sensor_msgs/msg/CameraInfo`).
L’image brute est publiée sur `/camera_pi/camera/image_raw`.

Pour refaire la calibration, afficher ou imprimer le
[damier PNG](config/mire-9x7-cases-8x6-coins.png). Mesurer la largeur des neuf
cases hors bordure, conserver la résolution et démarrer le pilote avec
une URL de fichier accessible en écriture ou avec son URL par défaut dans
`~/.ros/camera_info`. Depuis un poste avec `camera_calibration` sur le même
domaine ROS, remplacer `180` par la largeur mesurée en millimètres.

```sh
ros2 run low_level calibration_camera.py --cases 9 7 --largeur-mm 180
```

Présenter le damier à plusieurs distances et inclinaisons en couvrant
différentes zones de l’image. Cliquer sur **Calibrate**, puis **Commit**
pour transmettre le résultat au pilote. Vérifier `camera_info` puis
copier le YAML validé dans `config/` pour le conserver dans le dépôt.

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

Le bridge et le firmware doivent tous deux utiliser le format UART `pwm3`.
Le démarrage et le désarmement explicite incluent une poussée avant de 40 ms.
Consulter les [essais ESC](../../stm32/machine-etats-esc.md) avant roulage.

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

Les valeurs actives figurent dans [sorbonne1.yaml](config/sorbonne1.yaml).
Les plages ci-dessous sont celles acceptées par le bridge.

| Paramètres | Effet et valeurs acceptées |
| --- | --- |
| `nom_affiche` | Nom sur l’écran. 1 à 16 caractères ASCII imprimables, virgule exclue. |
| `angle_max_gauche_deg`, `angle_max_droite_deg` | Angles véhicule initiaux, à mesurer. Gauche positive, droite négative, jusqu’à 90° en valeur absolue, résolution 0,1°. Deux champs signés en dixièmes après Ti arrière. |
| `direction_centre_deg` | Angle de référence et de retour lorsque la commande expire. Entier strictement entre les butées. |
| `direction_offset_avant_deg`, `direction_offset_arriere_deg` | Corrections de braquage selon le signe de la consigne. De −25° à +25°, par pas de 0,1°. Une consigne de vitesse nulle utilise l’offset avant tant que la commande reste active. |
| `direction_gauche_deg`, `direction_droite_deg` | Positions servo aux angles maximaux. Entiers avec `−30 ≤ droite < centre < gauche ≤ 30`. |
| `pwm_min_av_us`, `pwm_max_av_us` | Début et pleine puissance avant. Le minimum sert aussi au réarmement. |
| `pwm_min_ar_us`, `pwm_max_ar_us` | Début et pleine puissance arrière. La largeur diminue quand l’effort augmente. |
| `watchdog_ms` | Délai sans consigne valide avant consigne de vitesse nulle et recentrage. Entier de 100 à 10 000 ms. |
| `fourche_filtre_us` | Durée minimale à l’état bas d’une impulsion de la fourche. Entier de 1 à 100 µs. À augmenter progressivement si la vitesse fluctue à l’arrêt. Voir le [réglage du filtre](../../stm32/README.md#régler-le-filtre-de-la-fourche-optique). |
| `kp_avant`, `kp_arriere` | Gains proportionnels du PI, de 0 à 1. |
| `ti_avant`, `ti_arriere` | Temps d’intégration du PI, de 0,05 à 10 s. À Kp fixe, un Ti plus court accélère la correction intégrale. |
| `integrale_max_avant`, `integrale_max_arriere` | Bornes en valeur absolue de la contribution intégrale, de 0 à 1. |
| `anticipation_facteur` | Commande ajoutée par m/s de vitesse cible, commune aux deux sens. De 0 à 99,999999. |
| `anticipation_max` | Plafond de cette anticipation, de 0 à 1 en commande normalisée. |
| `pwm_seuil_armement_ar_us` | PWM maximal de préparation du recul. Entier entre `pwm_min_ar_us` et 1429 inclus. Les corrections plus faibles donnent le neutre, sauf demande de recul. |
| `frein` | Coefficient global k du PI en freinage, de 0,000001 à 5. |
| `sonar_actif` | Active la lecture du SRF10. Booléen. |
| `telemetrie_debug` | Ajoute les données de propulsion publiées sur `/stm32_debug`. Booléen. |

## Portée minimale du RPLIDAR C1 de Sorbonne1

Le [correctif du pilote](../../docs/rplidar-c1-range-min-8cm.patch) règle
`/scan.range_min` à 0,08 m sur la révision `24cc9b6` de `rplidar_ros`.
Depuis le workspace de la Pi, après avoir chargé ROS Jazzy, appliquer le
correctif si nécessaire puis reconstruire le pilote et `high_level`.

```sh
patch_file="$PWD/docs/rplidar-c1-range-min-8cm.patch"
if ! git -C src/rplidar_ros apply --reverse --check "$patch_file" 2>/dev/null; then
  git -C src/rplidar_ros apply "$patch_file"
fi
colcon build --symlink-install --packages-select rplidar_ros high_level
```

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
