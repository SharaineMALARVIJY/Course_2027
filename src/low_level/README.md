# Interface ROS 2 de la voiture réelle

`low_level` relie ROS 2 au STM32 par USB série, calcule l’odométrie
et fournit les outils de calibration. Le lancement complet démarre
aussi le lidar RPLIDAR C1 et les transformations fixes du véhicule.

## Installer sur la Raspberry Pi

La voiture utilise ROS 2 Jazzy et le workspace `~/ros2_ws`.
Connecter le poste au Wi-Fi `rosconfr-5G` avec le mot de passe
`rosconfr2026`, puis ouvrir une session avec
`ssh sorbonne@sorbonne.local`. Le mot de passe SSH est `sorbonne`.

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
115200 bauds, en 8N1. Pour lancer le lidar, le bridge et l’odométrie :

```sh
ros2 launch low_level car_bringup.launch.py
```

Pour démarrer uniquement le bridge, par exemple lors d’un diagnostic
série, utiliser cette commande à la place du lancement complet :

```sh
ros2 run low_level bridge_stm32.py --ros-args -p profil:=Sorbonne1
```

Dans un autre terminal :

```sh
ros2 topic hz /stm32
ros2 topic echo --once /bridge_stm32/profil_applique
```

Avec le réglage standard, `/stm32` publie autour de 40 Hz.
Une fois le profil confirmé, utiliser la [téléopération clavier](../high_level/README.md)
ou un autre producteur de commandes Ackermann.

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

Le STM32 applique le profil en RAM après réception de la télémétrie,
lorsque le véhicule est immobile et le variateur au neutre. Le profil
définit notamment les limites de vitesse, les offsets et les butées de
direction, les gains de propulsion et le délai du watchdog. Sur
Sorbonne1, les limites sont −2 à +4 m/s, le watchdog vaut 500 ms et le
sonar est désactivé.

À l’arrêt, on peut par exemple demander l’activation du sonar sur un
véhicule équipé ou afficher le diagnostic de propulsion :

```sh
ros2 param set /bridge_stm32 sonar_actif true
ros2 param set /bridge_stm32 telemetrie_debug true
ros2 topic echo --once /stm32_debug
```

Vérifier l’acquittement du STM32 dans le terminal ou sur
`/bridge_stm32/profil_applique`. Pour conserver un réglage au prochain
démarrage, modifier le YAML. À l’arrêt normal, le bridge demande le
neutre puis le retour au [profil embarqué](config/default_stm32.yaml)
une fois l’immobilité confirmée. Si les commandes cessent brutalement,
le watchdog du STM32 prend le relais.

### Paramètres de profil

Les valeurs ci-dessous correspondent au
[profil Sorbonne1](config/sorbonne1.yaml). Les plages sont celles
acceptées par le bridge.

| Paramètre | Sorbonne1 | Effet et valeurs acceptées |
| --- | --- | --- |
| `nom_affiche` | `-Sorbonne1 2027-` | Nom sur l’écran. 1 à 16 caractères ASCII imprimables, virgule exclue. |
| `direction_centre_deg` | 0° | Angle de référence et de retour lorsque la commande expire. Entier strictement entre les butées. |
| `direction_offset_avant_deg`, `direction_offset_arriere_deg` | −2,5° / −8,1° | Corrections de braquage selon le signe de la consigne. De −25° à +25°, par pas de 0,1°. Une consigne de vitesse nulle utilise l’offset avant tant que la commande reste active. |
| `direction_gauche_deg`, `direction_droite_deg` | +28° / −21° | Butées appliquées à l’angle corrigé. Entiers avec `−30 ≤ droite < centre < gauche ≤ 30`. |
| `vitesse_max_avant_m_s`, `vitesse_max_arriere_m_s` | 4,0 / 2,0 m/s | Magnitudes maximales des consignes. Plages d’encodage de 0,001 à 95,999 m/s en avant et de 0,001 à 4,000 m/s en arrière. |
| `watchdog_ms` | 500 ms | Délai sans consigne valide avant annulation de la traction et recentrage. Entier de 100 à 10 000 ms. |
| `fourche_filtre_us` | 20 µs | Durée minimale à l’état bas d’une impulsion de la fourche. Entier de 1 à 100 µs. À augmenter progressivement si la vitesse fluctue à l’arrêt. Voir le [réglage du filtre](../../stm32/README.md#régler-le-filtre-de-la-fourche-optique). |
| `kp_avant`, `kp_arriere` | 0,050 / 0,050 | Gains proportionnels du PI, de 0 à 1. |
| `ti_avant`, `ti_arriere` | 0,480 / 0,200 s | Temps d’intégration du PI, de 0,05 à 10 s. À Kp fixe, un Ti plus court accélère la correction intégrale. |
| `integrale_max_avant`, `integrale_max_arriere` | 1,00 / 0,30 | Bornes en valeur absolue de la contribution intégrale, de 0 à 1. |
| `anticipation_facteur` | 0,128 par m/s | Commande ajoutée par m/s de vitesse cible, commune aux deux sens. De 0 à 99,999999. |
| `anticipation_max` | 0,048 | Plafond de cette anticipation, de 0 à 1 en commande normalisée. |
| `frein` | −1,0 | Commande appliquée quand l’ESC est en état de freinage. De −1 à 0, soit 1 000 à 1 480 µs avec les constantes PWM actuelles. |
| `sonar_actif` | `false` | Active la lecture du SRF10. Booléen. |
| `telemetrie_debug` | `false` | Ajoute les données de propulsion publiées sur `/stm32_debug`. Booléen. |

`profil` sélectionne le fichier au démarrage et `publication_hz` règle la
cadence ROS du bridge. Ces deux paramètres pilotent le nœud ROS.

## Calibrer la direction

Démarrer le bridge, arrêter les autres sources de `/cmd_ackermann` et
placer le véhicule en ligne droite, avec 3,5 m libres par défaut,
arrêt compris.

```sh
ros2 run low_level calibration_direction.py --ros-args -p profil:=Sorbonne1
```

**Entrée** lance, met en pause ou reprend l’essai après repositionnement
et immobilisation. Le nœud combine les mesures de la fourche et du
gyroscope pour comparer les offsets avant et arrière. Par défaut, il
affine les candidats par pas de 0,2°. **q** arrête le véhicule et
enregistre dans le YAML les meilleurs offsets mesurés après
acquittement, y compris les résultats provisoires en cas de sortie
anticipée. **Ctrl+C** quitte sans écrire le YAML.

## Calibrer la propulsion

Après la direction, sur une zone dégagée avec le bridge actif, lancer
une étape à la fois :

```sh
ros2 run low_level calibration_propulsion1.py --ros-args -p profil:=Sorbonne1 -p distance_max_m:=4.0
ros2 run low_level calibration_propulsion2.py --ros-args -p profil:=Sorbonne1 -p distance_max_m:=4.0
ros2 run low_level calibration_propulsion3.py --ros-args -p profil:=Sorbonne1 -p distance_max_m:=4.0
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
