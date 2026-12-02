# low_level

Paquet ROS 2 de la voiture réelle. Le firmware est dans `stm32/`.

## Connexion à la voiture

Elle se connecte en Client sur : 

    SSID: rosconfr-5G
    password: rosconfr2026

ssh :

    ssh sorbonne@sorbonne.local
    password: sorbonne

Depuis un poste connecté au réseau de la voiture, ouvrir une session avec
`ssh sorbonne@sorbonne.local`. Dans VS Code, installer **Remote - SSH**,
se connecter à cet hôte, puis ouvrir le dossier
`~/ros2_ws` sur la Pi. Le terminal intégré et Git
s’exécutent alors sur la Pi.

## Installation sur la Pi

Sur la Pi, le dépôt Git `Course_2027` est cloné sous le nom local
`~/ros2_ws` pour conserver les chemins utilisés dans `~/.bashrc` et les
alias. **Le workspace actif est `~/ros2_ws`**. ROS 2 Jazzy est chargé
depuis `/opt/ros/jazzy` et les paquets du projet depuis
`~/ros2_ws/install`. Les sources du projet et les pilotes importés se
trouvent ensemble dans `~/ros2_ws/src`.

Sur Ubuntu 24.04 avec Jazzy installé via APT, pour une installation neuve :

```sh
cd ~
git clone --branch stm32-and-low-level https://github.com/SharaineMALARVIJY/Course_2027.git ros2_ws
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
vcs import --skip-existing src < dependencies.repos
rosdep install --from-paths src/low_level src/rplidar_ros --ignore-src -y
colcon build --symlink-install --packages-up-to low_level
source install/setup.bash
```

Cette procédure requiert `git`, `vcs`, `rosdep` initialisé et `colcon`.
Si le dépôt est privé, configurer l’accès GitHub sur la Pi. Le pilote
RealSense est importé, et sa compilation nécessite une version compatible
de `librealsense2`. Consulter le [README du pilote](https://github.com/realsenseai/realsense-ros/tree/ros2-master).

### Charger le workspace actif

Après le premier build, utiliser ces lignes dans `~/.bashrc`, dans cet ordre :

```bash
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
    source "$HOME/ros2_ws/install/setup.bash"
fi
```

Dans un nouveau terminal, `ros2 pkg prefix low_level` doit renvoyer
`/home/sorbonne/ros2_ws/install/low_level`.

Si le dépôt a déjà été cloné sous un autre nom et compilé avant le
renommage, mettre ses dossiers générés `build/`, `install/` et `log/` de
côté, puis reconstruire depuis `~/ros2_ws` dans un shell qui charge
seulement `/opt/ros/jazzy`. Le cache CMake peut contenir l’ancien chemin
absolu.

## Mise à jour du code sur la voiture

Dans un terminal distant, vérifier que le clone est propre, puis récupérer
les commits de la branche avant de relancer les nœuds.

```sh
cd ~/ros2_ws
git status -sb
git branch --show-current
git pull --ff-only
git log -1 --oneline
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Reconstruire `low_level` après une modification du bridge ou de
l’odométrie. CMake installe les exécutables Python renommés sous forme
de copies sur la Pi, même avec `--symlink-install`. Reconstruire aussi
après une modification de `Stm32Telemetry.msg` ou l’ajout d’un nouveau
fichier à installer.

```sh
colcon build --symlink-install --packages-select low_level
source install/setup.bash
```

Si le dépôt contient des modifications locales ou si la branche diffère,
les examiner avant le pull. Pour actualiser un pilote déjà importé,
vérifier sa branche dans son dossier et effectuer son propre
`git pull --ff-only`, puis reconstruire. Le flash STM32 est une opération
distincte du pull Git et du build ROS 2.

### Migration vers le message typé `/stm32`

Le point 4 fait passer `low_level` de `ament_python` à `ament_cmake` pour
générer son message tout en conservant les exécutables Python. Après le
pull, si cette version remplace une ancienne installation du paquet,
mettre de côté les anciens dossiers `build/low_level` et
`install/low_level`, puis reconstruire dans un terminal qui charge ROS
Jazzy avant le workspace.

```sh
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to low_level
source install/setup.bash
ros2 interface show low_level/msg/Stm32Telemetry
```

Le firmware du point 4 doit être flashé avant de lancer ce bridge.
Les consommateurs de `/stm32_read` doivent passer au nouveau sujet typé
`/stm32`, dont l’odométrie fournie dans ce paquet.

## Lancement

```sh
ros2 launch low_level car_bringup.launch.py
```

Le lancement démarre le lidar C1, le bridge STM32 et l’odométrie.
Pour lancer uniquement le bridge, charger l’environnement ROS du workspace,
puis utiliser l’une de ces commandes.

```sh
ros2 run low_level stm32_uart_bridge
ros2 run low_level stm32_uart_bridge --ros-args -p profil:=Sorbonne1
```

Le paramètre de lancement `profil` vaut `Sorbonne1` par défaut. Le bridge
charge [`config/sorbonne1.yaml`](config/sorbonne1.yaml) depuis le répertoire
partagé du paquet ROS. Le nom du fichier est dérivé du nom de profil en
minuscules. Pour observer la télémétrie depuis un autre terminal :

```sh
ros2 topic echo /stm32
ros2 topic hz /stm32
```

## Fonctionnement du bridge STM32

- UART sur `/dev/ttyACM0` à 115200 bauds, 8N1. La lecture conserve les
  fragments jusqu’à la fin de ligne et l’écriture est bornée à 50 ms.
  Le STM32 émet la télémétrie par interruption pour pouvoir rafraîchir
  l’écran pendant la transmission.
- Le bridge souscrit à `cmd_ackermann` (`ackermann_msgs/msg/AckermannDrive`).
  Il transmet une commande par message reçu. La trame fixe `v04250d090\r`
  encode ici 0,25 m/s et 0° avant calibration STM32. Les cinq chiffres
  de vitesse représentent les mm/s avec un offset de 4000 et les trois
  chiffres de direction représentent les degrés avec un offset de 90.
  Les valeurs hors capacité de ces champs sont ignorées et signalées.
- Le STM32 acquiert et émet à 40 Hz, soit une trame toutes les 25 ms. Le bridge publie `/stm32` avec le type
  `low_level/msg/Stm32Telemetry` et le repère `base_link`. Un seul timer
  lit l’UART et publie le dernier échantillon frais. Le paramètre entier
  `publication_hz` vaut 40 Hz par défaut et accepte 20 à 40 Hz. À 40 Hz,
  le timer peut attendre au plus 4 ms quand aucune trame complète n’est
  prête. Un passage transitoire à `imu_valid=false` est transmis même si
  la lecture contient déjà un échantillon valide plus récent.

```sh
ros2 param set /stm32_uart_bridge publication_hz 20
ros2 param set /stm32_uart_bridge publication_hz 40
```

Le réglage peut être modifié pendant que le bridge tourne. Le STM32
continue à émettre à 40 Hz lorsque le bridge publie à 20 Hz. Si aucune
nouvelle mesure n’est disponible, le bridge attend le prochain passage
du timer.

La télémétrie UART utilise des entiers séparés par des virgules.

```text
t,vitesse_mm_s,batterie_mv,qx_q14,qy_q14,qz_q14,qw_q14,gyro_z_brut,ax_brut,ay_brut,imu_valide,distance_mm,distance_valide\r\n
```

Le quaternion UART utilise le format signé Q14, avec un point égal à
2⁻¹⁴. Le gyro Z conserve 16 points par degré/s et les accélérations
100 points par m/s². Le bridge normalise le quaternion, en dérive le yaw
et convertit les unités du message. Le STM32 calcule le yaw et convertit
le gyro pour l’écran seulement, à la cadence de rafraîchissement de
l’écran.
Sur Sorbonne1, le firmware applique le montage mesuré du BNO055. L’axe X
du châssis correspond à Y capteur et l’axe Y du châssis à −X capteur.
La même rotation est appliquée au quaternion.

| Champ ROS | Unité ou type |
| --- | --- |
| `header` | Horodatage à la réception et repère du châssis |
| `speed_m_s` | Vitesse en m/s. La fourche fournit la magnitude et l’IMU estime le signe, avec repli sur l’ESC. |
| `battery_mv` | mV |
| `orientation` | Quaternion X, Y, Z, W |
| `yaw_deg` | Degrés, calculé à partir du quaternion |
| `yaw_rate_rad_s` | rad/s autour de Z |
| `accel_x_m_s2`, `accel_y_m_s2` | m/s², X vers l’avant et Y vers la gauche |
| `imu_valid` | Booléen partagé par le quaternion, le yaw, le gyro et les accélérations |
| `range_m`, `range_valid` | Distance en mètres et validité. Un sonar désactivé, sans écho ou en panne I²C publie `0.0` et `false`. |

Le STM32 continue à publier si l’IMU est invalide. Les valeurs IMU
précédentes restent disponibles et les lignes Yaw et Gz de l’écran
portent un `x` au bord droit. L’odométrie suspend l’intégration pendant
la coupure et reprend à partir du premier horodatage valide.
Le firmware et les nœuds ROS doivent utiliser la même version du protocole.

Le watchdog est exécuté par TIM6. À l’expiration, le STM32 met l’ESC au
neutre et commande le centre de direction. Seule une commande valide
réarme le watchdog.

## Profil véhicule

Le bridge envoie le profil complet dès réception de la première trame
de télémétrie. Le STM32 l’applique en bloc si la vitesse mesurée est nulle
et si la propulsion est au neutre. Les plages ci-dessous sont contrôlées
par le bridge. Le firmware contrôle le format UART, exige `Ti > 0` et
un délai de watchdog non négatif, puis vérifie la condition d’arrêt.
Une trame de profil est refusée si elle attend 700 ms ou plus dans la file
de réception du STM32.

| Paramètre ROS | Valeur Sorbonne1 | Valeurs acceptées par le bridge |
| --- | --- | --- |
| `nom_affiche` | `Sorbonne1 2027` | 1 à 16 caractères ASCII imprimables, virgule exclue |
| `kp` | 0,050 | Décimal de 0 à 1 inclus |
| `ti` | 0,4 s | Décimal de 0,05 à 10 s inclus |
| `direction_centre_deg` | 0° | Entier, strictement entre les deux butées |
| `direction_offset_deg` | −3° | Entier de −25° à +25° inclus |
| `direction_gauche_deg` | +30° | Entier avec `centre < gauche ≤ +30°` |
| `direction_droite_deg` | −30° | Entier avec `−30° ≤ droite < centre` |
| `watchdog_ms` | 2000 ms | Entier de 100 à 10 000 ms inclus |
| `sonar_actif` | `true` | Booléen `true` ou `false` |

Pour le servo Herkulex, `direction_centre_deg` fixe la position de
référence entre les butées et la position de retour en l’absence de
commande active. `direction_offset_deg` corrige l’angle demandé pendant
qu’une commande est active. Sur Sorbonne1, une consigne active de 0°
devient −3° avant conversion vers la position du servo. Après expiration
de la commande, le servo revient au centre configuré à 0°.

À l’arrêt, on peut modifier un champ à la demande :

```sh
ros2 param set /stm32_uart_bridge kp 0.060
ros2 param set /stm32_uart_bridge sonar_actif true
ros2 param set /stm32_uart_bridge sonar_actif false
```

Le bridge renvoie le profil entier. La mise à jour du paramètre ROS est
validée après confirmation du STM32. Le terminal affiche en `INFO` si
le profil a été appliqué, refusé ou est resté sans réponse après une
seconde. Le réglage reste en mémoire. Pour le retrouver au prochain
lancement, modifier le YAML.

### Sonar SRF10

Au démarrage, le SRF10 est désactivé. Il reste désactivé si le profil
chargé omet `sonar_actif`. Une trame de profil peut porter le champ final
`0` ou `1` après le nom du véhicule. Les trames de télémétrie conservent
le même format.

Une fois le sonar activé, le STM32 déclenche une mesure toutes les
100 ms et lit le résultat après au moins 65 ms. La boucle principale
continue de servir l’IMU, l’écran et la télémétrie pendant la conversion.
L’état interne `sonar_etat`, lisible via SWD avec les symboles de l’ELF,
distingue `SONAR_HORS_PORTEE` de `SONAR_PANNE_I2C`. Les deux états ont
la même représentation dans `/stm32`.

Pour déployer la prise en charge du SRF10, flasher le firmware
correspondant et reconstruire le bridge installé avec
`colcon build --symlink-install --packages-select low_level`.


## Écran embarqué

L’écran démarre sur la page principale. BP1 (Haut) remonte d’une page
et BP2 (Bas) descend d’une page. La navigation boucle dans les deux sens.
Un appui détecté sur les deux boutons simultanément garde la page
courante. Les boutons servent uniquement à la navigation.

| Page | Contenu |
| --- | --- |
| Principale | Nom du profil, vitesse, tension de batterie, cap Yaw et vitesse de rotation Gz |
| Sonar | Distance en mètres, `disabled` lorsque le sonar est désactivé, `no_echo` en l’absence d’écho, `I2C error` en cas de panne I²C |
| Asservissement | Kp, Ti et délai du watchdog du profil chargé |
| Direction | Centre, offset et butées du profil chargé |

Un `x` en bord droit signale une mesure invalide. Sur la page principale,
il apparaît sur les lignes IMU Yaw et Gz. Sur la page Sonar, il accompagne
`no_echo` et les erreurs I²C. Un sonar désactivé affiche `disabled` seul.
Le firmware prépare uniquement le contenu de la page active et
répartit les transferts de l’écran sur plusieurs créneaux de télémétrie.

## Inversion de marche et asservissement

TIM6 pilote l’ESC à un pas nominal de 20 ms. Pour inverser le sens,
le firmware attend le premier zéro de vitesse de la fourche puis un
cycle supplémentaire de 20 ms sans nouveau front valide.

- **Avant → arrière**. Le premier signal négatif sert au freinage, pour
  200 ms au maximum. Si le véhicule roule encore, le firmware attend
  l’arrêt au neutre. Il maintient ensuite le neutre 200 ms avant
  d’engager la marche arrière. Tout nouveau front pendant l’armement
  impose de confirmer de nouveau l’arrêt et de recommencer l’armement.
- **Arrière → avant**. Le firmware coupe la traction et attend l’arrêt
  au neutre avant d’engager la marche avant.
- Une consigne nulle ou une expiration du watchdog annule la transition
  et remet l’ESC au neutre.

Le PI agit sur la vitesse en valeur absolue. L’intégrale est remise à
zéro en quittant la traction, lors d’un changement d’état et à
l’application d’un profil. Le firmware bloque l’accumulation vers la
saturation et borne la commande par sens. L’anticipation est limitée
à 0,040 en commande normalisée dans les deux sens. Le gain intégral
arrière vaut deux fois celui de l’avant. La page Asservissement affiche
l’intégrale et sa borne, 1,000 en avant et 0,300 en arrière.

Sur les deux derniers paliers en charge de trois secondes à ±0,250 m/s,
la médiane de la dernière seconde était de +0,268 à +0,300 m/s en avant
et de −0,201 et −0,183 m/s en arrière. Le recul a été détecté à 856 et
880 ms après la demande d’inversion. Les essais ont confirmé le retour
à vitesse mesurée nulle avec une consigne de neutre et, sans renvoi de
consigne, 2,29 s après l’envoi initial avec le watchdog réglé à 2 s.
Le suivi de la consigne à ±0,250 m/s varie encore d’un passage à l’autre.
La pointe arrière de −0,342 m/s relevée lors d’un passage précédent
ne s’est pas reproduite pendant ces deux paliers. La télémétrie contient
la vitesse estimée, et les intervalles bruts de la fourche seraient
nécessaires pour attribuer cette pointe.

## Signe de la vitesse

La fourche optique fournit la valeur absolue de la vitesse. Au départ,
le STM32 estime le sens en intégrant brièvement l’accélération
longitudinale de l’IMU, corrigée de son biais, pendant que la fourche
détecte le mouvement. Une fois établi, ce sens est conservé jusqu’au
prochain arrêt confirmé. Chaque arrêt confirmé remet l’intégration à
zéro. Le biais est ensuite ajusté à l’arrêt à partir des mesures stables.

Pendant une transition ESC, l’IMU conserve un sens déjà établi et
attend la fin de la transition pour en acquérir un nouveau. Si le
sens IMU est indéterminé, le signe publié suit le dernier sens de
traction de l’ESC. Le freinage avant conserve le signe positif et
la décélération arrière conserve le signe négatif. Si aucun sens
n’est disponible, le firmware publie la magnitude positive mesurée
par la fourche.

Sur la page principale, un `x` à droite de la vitesse indique que
le signe IMU est indéterminé, y compris lorsque le repli ESC
fournit le signe publié. La trame UART et le message ROS conservent
leurs champs existants. Le `x` couvre les deux cas, repli ESC
et magnitude seule.

Au banc, les poussées manuelles ont confirmé les deux signes. L’essai
final au sol à ±0,250 m/s a confirmé le passage par zéro avant chaque
changement de signe, avec une première vitesse arrière à 706 ms et
une première vitesse avant à 378 ms après les demandes respectives.
L’IMU est restée valide pendant l’essai, le `x` a été observé sur
l’écran et la vitesse mesurée est revenue à zéro au neutre.
