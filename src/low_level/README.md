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

## Configurer le lancement et la navigation

Dans le YAML du véhicule, `navigation` et `launch` sont des sections à
côté de `bridge_stm32`. Elles sont lues sur la Pi. Le STM32 reçoit les
paramètres du bloc `bridge_stm32.ros__parameters`.

| Clé | Rôle |
| --- | --- |
| `navigation.empattement_m` | Empattement commun à la conversion et à la calibration des angles. Sorbonne1 utilise 0,257 m. |
| `navigation.cmd_vel_topic` | Entrée de l’adaptateur Twist, `cmd_vel` par défaut. |
| `navigation.odom_source` et `navigation.scan_source` | `local` par défaut, ou `external` si une autre source fournit le topic et ses TF. |
| `launch.odom` | Lance l’odométrie STM32. Activée par défaut. |
| `launch.nav2` | Lance uniquement le convertisseur Twist → Ackermann. |
| `launch.slam` | Lance SLAM Toolbox pour publier `/map` et la TF `map → odom`. Activé dans Sorbonne1. |
| `launch.rviz2` | Publie `/range` depuis la télémétrie STM32. Le sonar doit être activé dans le profil STM32 pour obtenir des mesures. |
| `launch.imu` | Publie le quaternion sous `/imu` quand l’orientation STM32 est valide. Désactivé par défaut. Les vecteurs gyro et accélération sont signalés indisponibles. |
| `launch.lidar.enabled`, `launch.camera_pi.enabled`, `launch.realsense.enabled` | Activent les pilotes installés correspondants. Chaque bloc `parameters` comporte les réglages du pilote. |

Le lancement vérifie que les sources locales choisies pour Nav2 ou le SLAM sont
activées et que les sources déclarées externes ne sont pas démarrées
en double. Avec une source externe, vérifier `/odom` ou `/scan` et
leurs TF avant de lancer Nav2. Le launch publie `base_footprint → base_link`.
Pour le sonar et les caméras, renseigner la pose mesurée
`[x, y, z, roll, pitch, yaw]` en mètres et radians, ou fournir la TF
depuis un autre nœud. La pose du module Pi est celle du repère optique.
Le champ `launch.sonar.frame_id` désigne le repère du cône sonar, dont
l’axe X pointe dans la direction de mesure.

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

### Cartographier avec le lidar et afficher dans RViz2 sur le Mac

Sur la Pi, installer SLAM Toolbox si la dépendance n'a pas déjà été
installée par `rosdep` (`sudo apt install ros-jazzy-slam-toolbox`).
Après la mise à jour du package, démarrer `car_bringup.launch.py profil:=Sorbonne1`.
Le profil active `launch.slam`, l'odométrie et le lidar. Les deux caméras
sont désactivées. SLAM Toolbox calcule la carte à partir de `/scan` et
des TF du véhicule. L'odométrie STM32 doit recevoir une orientation valide.

Dans un terminal ROS 2 sur le Mac, avec le même `ROS_DOMAIN_ID` que la Pi,
ouvrir la configuration RViz2 fournie par le package mis à jour.

```sh
ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix --share low_level)/config/sorbonne1.rviz"
```

La vue affiche la carte, le lidar, l'odométrie et les TF dans le repère
`map`. Vérifier la réception de la carte et la chaîne TF depuis le Mac.

```sh
ros2 topic echo --once --qos-durability transient_local /map --field info
ros2 run tf2_ros tf2_echo map laser
```

Pour afficher le lidar et l'odométrie seuls, choisir `odom` dans
**Global Options → Fixed Frame** et désactiver l'affichage **Carte**.
Activer **Sonar** dans RViz2 uniquement lorsque `/range` publie des mesures
et que la TF du sonar est disponible. La publication du sonar demande
`launch.rviz2: true` et `sonar_actif: true` dans le profil.

### Démarrer Nav2 sur une carte existante

Configurer `launch.slam: false` et `launch.nav2: true` dans le profil,
puis démarrer `car_bringup.launch.py`. AMCL fournira la TF `map → odom`.
Dans un autre terminal, charger le workspace et ouvrir la pile Nav2 avec
une carte du lieu de l’essai :

```sh
ros2 launch low_level nav2_sorbonne1.launch.py map:=/chemin/vers/carte.yaml
```

La configuration reprend l’empreinte et le rayon de braquage de 0,9 m
essayés dans [l’archive 2026](../../archive_rosconfr2026/race_path_follower/params/nav2_params.yaml).
Elle utilise Smac Hybrid-A* et Regulated Pure Pursuit, en marche avant.
Initialiser la pose AMCL dans RViz2 et vérifier `map → odom` ainsi
que la présence du scan dans les costmaps avant un essai en mouvement.
L’argument `map` peut rester vide si SLAM Toolbox publie déjà la carte
et la TF `map → odom`.
Pour une calibration, couper l’adaptateur Nav2 et les autres éditeurs
de `/cmd_ackermann`.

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
