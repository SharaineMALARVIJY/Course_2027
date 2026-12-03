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

Préparer et committer les changements sur l’ordinateur de développement,
puis publier la branche. Sur la Pi, vérifier que le clone est propre et
récupérer les commits avant de reconstruire et de relancer les nœuds.
Si une calibration met à jour le profil sur la Pi, reporter la valeur
validée dans le profil source sur l’ordinateur et la publier avant la
prochaine mise à jour.

```sh
cd ~/ros2_ws
git status -sb
git branch --show-current
git pull --ff-only
git log -1 --oneline
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Reconstruire `low_level` après une modification du bridge, de
l’odométrie ou de la calibration. Ajouter `tests` à la sélection si le
paquet d’essai change. Les exécutables Python de `low_level` gardent leur
nom de fichier, extension `.py` comprise. Reconstruire aussi après une
modification de `Stm32Telemetry.msg` ou l’ajout d’un fichier à installer.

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
ros2 run low_level bridge_stm32.py
ros2 run low_level bridge_stm32.py --ros-args -p profil:=Sorbonne1
```

L’exécutable s’appelle `bridge_stm32.py`. Le nom du nœud ROS est
`bridge_stm32`. Les paramètres sont accessibles sous `/bridge_stm32`
et le profil STM32 confirmé est publié sur `/bridge_stm32/profil_applique`,
y compris pour les abonnés qui démarrent plus tard. Les profils YAML
utilisent la clé de premier niveau `bridge_stm32`.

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
ros2 param set /bridge_stm32 publication_hz 20
ros2 param set /bridge_stm32 publication_hz 40
```

Le réglage peut être modifié pendant que le bridge tourne. Le STM32
continue à émettre à 40 Hz lorsque le bridge publie à 20 Hz. Si aucune
nouvelle mesure n’est disponible, le bridge attend le prochain passage
du timer.

La télémétrie UART utilise des entiers séparés par des virgules.

```text
t,vitesse_mm_s,batterie_mv,qx_q14,qy_q14,qz_q14,qw_q14,gyro_z_brut,ax_brut,ay_brut,imu_valide,distance_mm,distance_valide,signe_vitesse_confirme\r\n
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
| `speed_sign_confirmed` | Booléen. Vrai à l’arrêt confirmé par la fourche ou lorsque l’IMU a établi le sens du mouvement. |
| `battery_mv` | mV |
| `orientation` | Quaternion X, Y, Z, W |
| `yaw_deg` | Degrés, calculé à partir du quaternion |
| `yaw_rate_rad_s` | rad/s autour de Z |
| `accel_x_m_s2`, `accel_y_m_s2` | m/s², X vers l’avant et Y vers la gauche |
| `imu_valid` | Booléen partagé par le quaternion, le yaw, le gyro et les accélérations |
| `range_m`, `range_valid` | Lecture du sonar en mètres et validité. La valeur reste publiée lorsque le booléen est faux. |

Les trois indicateurs de validité accompagnent les valeurs. Lorsque
l’IMU ne répond plus, la télémétrie conserve ses dernières mesures.
L’odométrie suspend l’intégration si `imu_valid=false` et reprend à
partir du premier horodatage valide. Les abonnés choisissent comment
interpréter chaque indicateur.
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

Lors d’un arrêt normal (Ctrl+C, SIGTERM ou arrêt du lancement ROS), le
bridge cesse de relayer les commandes ROS et envoie une consigne de vitesse
nulle. Il attend une mesure fraîche confirmant l’immobilité avant d’envoyer
[`default_stm32`](config/default_stm32.yaml), le profil de démarrage
embarqué affiché `--Startup 2026--`. Le STM32 vérifie aussi que l’ESC
est au neutre. Le bridge dispose de trois secondes pour confirmer
l’immobilité et obtenir l’acquittement, avec au plus une seconde par envoi
du profil. Il journalise le résultat puis ferme le port série.

Après un arrêt forcé (SIGKILL, coupure du bridge ou perte USB), le watchdog
du profil actif sur le STM32 assure la mise au neutre tant que le STM32
reste alimenté.

Les gains avant et arrière sont réglables séparément dans le YAML ou par
les paramètres ROS. Déployer le bridge et le firmware ensemble pour
utiliser les quatre gains. La trame conserve les emplacements historiques
de Kp et Ti pour l’avant. Après les offsets en dixièmes, elle ajoute
`telemetrie_debug`, `kp_arriere` en millionièmes et `ti_arriere` en
microsecondes. Le firmware continue à lire les anciennes trames.

Pour une calibration, activer `telemetrie_debug` dans le profil ou avec
`ros2 param set /bridge_stm32 telemetrie_debug true` à l’arrêt. Le STM32
ajoute l’état ESC, la commande normalisée et l’intégrale du PI à la
télémétrie UART. Le bridge publie ces champs sur `/stm32_debug` avec le
même horodatage que `/stm32`. L’option est désactivée par défaut.

Pour vérifier le diagnostic, laisser la voiture à l’arrêt et observer les
deux topics depuis un autre terminal pendant que le bridge tourne.

```sh
ros2 param set /bridge_stm32 telemetrie_debug true
ros2 topic echo --once /stm32_debug
ros2 param set /bridge_stm32 telemetrie_debug false
```

Le message [`Stm32Debug`](msg/Stm32Debug.msg) définit les valeurs de
`etat_esc`. `commande` et `integrale` sont des valeurs normalisées,
transmises en millièmes sur l’UART. Une fois l’option désactivée,
`/stm32_debug` cesse de recevoir des messages et `/stm32` continue à
publier. Le type ROS de `/stm32` reste identique.

| Paramètre ROS | Valeur Sorbonne1 | Valeurs acceptées par le bridge |
| --- | --- | --- |
| `nom_affiche` | `-Sorbonne1 2027-` | 1 à 16 caractères ASCII imprimables, virgule exclue |
| `kp_avant`, `kp_arriere` | 0,050 / 0,050 | Décimaux de 0 à 1 inclus |
| `ti_avant`, `ti_arriere` | 0,480 / 0,200 s | Décimaux de 0,05 à 10 s inclus |
| `direction_centre_deg` | 0° | Entier, strictement entre les deux butées |
| `direction_offset_avant_deg`, `direction_offset_arriere_deg` | −3,5° / −7,5° | Deux nombres de −25° à +25° inclus, au dixième de degré |
| `direction_gauche_deg` | +28° | Entier avec `centre < gauche ≤ +30°` |
| `direction_droite_deg` | −21° | Entier avec `−30° ≤ droite < centre` |
| `watchdog_ms` | 500 ms | Entier de 100 à 10 000 ms inclus |
| `fourche_filtre_us` | 20 µs | Durée basse minimale acceptée par la fourche, entier de 1 à 100 µs |
| `sonar_actif` | `false` | Booléen `true` ou `false` |
| `telemetrie_debug` | `false` | Booléen `true` ou `false` |
| `anticipation_max` | 0,040 | Commande normalisée de 0 à 1, commune aux deux sens |
| `anticipation_facteur` | 0,16 par m/s | De 0 à 99,999999, commun aux deux sens |
| `integrale_max_avant`, `integrale_max_arriere` | 1,000 / 0,300 | Magnitude maximale de l’intégrale, de 0 à 1 |
| `vitesse_max_avant_m_s`, `vitesse_max_arriere_m_s` | 4,0 / 2,0 m/s | Magnitudes de 0,001 à 95,999 m/s en avant et de 0,001 à 4,000 m/s en arrière |
| `frein` | −1,000 | Commande normalisée de −1 à 0, soit 1 000 à 1 480 µs sur Sorbonne1 |

Le STM32 borne la consigne de vitesse à l'intervalle
`[-vitesse_max_arriere_m_s, +vitesse_max_avant_m_s]` avant l'asservissement.
Par défaut, cela donne −2,0 à +4,0 m/s. La commande normalisée `cmd`
est bornée à −1,00 / +1,00. Les bornes d'intégrale et la commande de
freinage restent configurables séparément.

Pour le servo Herkulex, `direction_centre_deg` fixe la position de
référence entre les butées et la position de retour en l’absence de
commande active. Pour chaque commande active, le signe de la vitesse
demandée choisit l’offset. Une vitesse demandée négative utilise
l’offset arrière. Une vitesse demandée positive ou nulle utilise
l’offset avant. L’angle corrigé est borné avant la conversion vers le
servo. Les deux offsets de Sorbonne1 sont initialisés à −3°.
Après expiration de la commande, le servo revient au centre configuré à 0°.

Dans un ancien YAML, `direction_offset_deg` sert de valeur par défaut
pour chaque offset absent. Un ancien bridge envoie un offset commun que
le nouveau firmware applique aux deux sens. La nouvelle trame de profil
transmet après le frein l’offset arrière, le seuil du filtre de la fourche
et les deux limites de vitesse en mm/s, avant puis arrière. Pour un
offset décimal, le bridge ajoute les deux offsets en dixièmes de degré
à la fin de la trame. Flasher le firmware à jour avant d’utiliser un
offset décimal. La télémétrie UART et le type
de `/stm32` restent identiques.

À l’arrêt, on peut modifier un champ à la demande :

```sh
ros2 param set /bridge_stm32 kp_avant 0.060
ros2 param set /bridge_stm32 fourche_filtre_us 20
ros2 param set /bridge_stm32 sonar_actif true
ros2 param set /bridge_stm32 sonar_actif false
```

Le bridge renvoie le profil entier. La mise à jour du paramètre ROS est
validée après confirmation du STM32. Le terminal affiche en `INFO` si
le profil a été appliqué, refusé ou est resté sans réponse après une
seconde. Le réglage reste en mémoire. Pour le retrouver au prochain
lancement, modifier le YAML.

### Sonar SRF10

Au démarrage, le SRF10 est désactivé. Il reste désactivé si le profil
chargé omet `sonar_actif`. Le profil Sorbonne1 le laisse désactivé.

Une fois le sonar activé, le STM32 déclenche une mesure toutes les
100 ms et lit le résultat après au moins 65 ms. La boucle principale
continue de servir l’IMU, l’écran et la télémétrie pendant la conversion.
L’état interne `sonar_etat`, lisible via SWD avec les symboles de l’ELF,
distingue `SONAR_HORS_PORTEE` de `SONAR_PANNE_I2C`. Ces deux états
donnent `range_valid=false`. Une réponse sans écho est publiée telle
qu’elle est lue, par exemple 11,29 m pour le code 1129 cm. En cas
d’échec I²C ou de désactivation, la dernière lecture reste publiée,
avec zéro comme valeur initiale.


## Calibrer la direction

Régler la direction avant les gains de propulsion. Choisir une zone
dégagée et reproductible où la voiture peut rouler deux mètres dans
le sens testé, avec une marge supplémentaire après l'arrêt. Le lidar
surveille l'avant et le sonar l'arrière. Garder la téléopération et les
autres sources de commandes arrêtées pendant la calibration.

```sh
colcon build --symlink-install --packages-select low_level
source install/setup.bash
ros2 launch low_level car_bringup.launch.py
```

Dans un autre terminal avec le même environnement ROS :

```sh
ros2 run low_level calibration_direction.py --ros-args -p profil:=Sorbonne1 -p sens:=avant -p distance_max_m:=3.5 -p pas_fin_deg:=0.2
```

Replacer la voiture au point de départ avant **chaque** armement. Le nœud
applique l'offset du passage à l'arrêt, attend l'acquittement du STM32 et
mesure le biais du gyroscope pendant deux secondes. Laisser la voiture
immobile pendant cette phase. Le passage démarre ensuite automatiquement
avec un braquage commandé à zéro.

```sh
ros2 service call /calibration_direction/armer std_srvs/srv/Trigger '{}'
ros2 service call /calibration_direction/arreter std_srvs/srv/Trigger '{}'
```

- `sens` accepte `avant`, `arriere` ou `deux` (avant puis arrière).
  Le sonar doit être activé pour un passage arrière.
- `variations_deg` vaut `[-1, 0, 1]` par défaut, par rapport à l'offset
  actif au début de la calibration du sens. Avec une référence de
  −3°, les candidats sont −4°, −3° et −2°.
- Le nœud affine ensuite sur une grille de `pas_fin_deg` **0,2°** autour
  de la référence, avec au plus cinq candidats supplémentaires
  (`raffinements`). Le pas désigne la résolution de recherche.
- `repetitions` et `verifications` valent deux par défaut. Le nœud
  retient le candidat ayant la médiane des rotations absolues par
  mètre la plus faible. Chaque passage de vérification doit respecter
  `tolerance_deg_par_m` (3°/m par défaut).
- `distance_max_m` est le budget total **par passage**, arrêt compris.
  Il vaut **3,5 m** par défaut et s’affiche au lancement.
  Le nœud réserve la distance d'arrêt, écarte les 12 premiers cm de
  mouvement et exige au moins 35 cm de mesures pour calculer le score.
  `vitesse` est une magnitude de 0,4 à 0,6 m/s.

Le terminal présente le résultat des passages. Le signe du mouvement
peut provenir du repli ESC. La confirmation
d'immobilité reste requise avant d'appliquer un offset et de mesurer le
biais. Une perte de l'IMU, un obstacle ou une mesure indisponible
interrompt le passage.

Après la réussite de toutes les vérifications demandées, le nœud écrit
en une fois les offsets dans le profil fourni par le paquet `low_level`.
Avec `--symlink-install`, le lien est résolu vers
`src/low_level/config/<profil>.yaml` quel que soit le répertoire courant.
Pour une installation par copie, `fichier_profil` permet de viser
explicitement le YAML source.
Si la calibration s'interrompt ou échoue, le YAML garde ses valeurs
initiales et le dernier offset d'essai acquitté reste actif sur le
STM32 jusqu'au prochain chargement du profil.

### Calibration alternée avant et arrière

`calibration_direction2` utilise le même gyroscope et compare les deux
sens au cours d'une seule campagne. Placer la voiture orientée dans la
direction du parcours, avec la distance indiquée libre devant elle et
la place nécessaire à l'arrêt. Démarrer le bringup, puis lancer dans un
terminal interactif avec le même environnement ROS :

```sh
ros2 run low_level calibration_direction2.py --ros-args \
  -p profil:=Sorbonne1 -p distance_max_m:=3.5 -p pas_fin_deg:=0.2
```

- **Entrée** lance la campagne, demande le repositionnement pendant la
  campagne, puis reprend l’essai après confirmation de l’immobilité.
  La voiture reste immobile pendant la mesure du biais de l’IMU. Les
  mesures terminées restent disponibles après repositionnement.
- **q** arrête la voiture, applique les meilleurs offsets mesurés et
  les enregistre dans le YAML après acquittement du STM32. Les sens
  encore sans mesure conservent leur offset. Un arrêt anticipé peut
  enregistrer des valeurs provisoires avant la fin des vérifications.
  **Ctrl+C** quitte sans écrire le YAML.

Le budget `distance_max_m` (3,5 m par défaut) délimite la zone le long du
cap initial, arrêt compris. Le nœud estime la position à partir de la
fourche et du gyro, alterne les sens et attend l'arrêt avant de changer
d'offset ou de sens. Les actions ROS `~/armer`, `~/arreter` et
`~/enregistrer` correspondent au démarrage, à la pause et à l’enregistrement.

Les candidats initiaux sont relatifs à l'offset de chaque sens
(`variations_deg`, par défaut `[-1, 0, 1]`). Ensuite le nœud teste un
point intermédiaire lorsque deux angles donnent des rotations de
signes opposés de façon répétable. Sinon il teste un voisin du meilleur
angle. La grille de raffinement `pas_fin_deg` vaut 0,2° par défaut et
`raffinements` vaut cinq nouveaux angles au maximum par sens. Chaque
angle est réessayé avant de classer les résultats par médiane de la
rotation absolue. Un pas de 0,1° est possible. Le servo peut appliquer
le même cran à deux consignes très proches.

Le nœud affiche un résumé par passage avec l'offset, la rotation en
°/m, l'écart latéral estimé et les meilleures valeurs des deux sens.
Après les comparaisons et les vérifications, la voiture reste à l'arrêt
jusqu'à **q**.

Par défaut, ce mode utilise la zone déclarée par l'opérateur sans arrêt
sur lidar ou sonar. `detection_obstacles:=true` réactive les arrêts
sur distance (et exige le sonar actif pour le recul). Les limites de
distance, de durée et de cap (`cap_max_deg`, 25° par défaut) et l'arrêt
sur perte de la télémétrie ou de l'IMU restent actifs.

### Calibration de l’asservissement en vitesse

Sur une piste rectiligne dégagée, démarrer le bridge puis lancer
l’étape voulue dans un terminal interactif. Au départ, orienter la
voiture le long de la piste, avec la distance indiquée libre devant elle.
Chaque outil affiche sa valeur de `distance_max_m` au lancement.

```sh
# Étape 1, facultative si le PI du profil actif sert de référence.
ros2 run low_level calibration_propulsion.py --ros-args \
  -p profil:=Sorbonne1 -p distance_max_m:=4.0

# Étape 2, anticipation et bornes d’intégrale.
ros2 run low_level calibration_anticipation.py --ros-args \
  -p profil:=Sorbonne1 -p distance_max_m:=4.0

# Étape 3, contrôle du profil candidat à réglages fixes.
ros2 run low_level validation_propulsion.py --ros-args \
  -p profil:=Sorbonne1 -p distance_max_m:=4.0
```

- **Entrée** lance la campagne ou demande une pause pendant un passage.
  Le nœud se met aussi en pause si la distance restante est insuffisante.
  Après une pause et confirmation de l’immobilité,
  replacer la voiture avec la distance libre devant, puis appuyer sur
  **Entrée**. Le premier mouvement est en avant. Si seuls des essais
  arrière restent à faire, le nœud fait d’abord un trajet de
  repositionnement en avant, exclu des mesures de calibration.
- **q** arrête le passage en cours. Après une étape 1 ou 2 terminée, il
  applique les réglages retenus au STM32 et les écrit directement dans
  le YAML après acquittement. Une étape incomplète rétablit les réglages
  présents au démarrage. À l’étape 3, **q** quitte après la remise du
  diagnostic à son état initial.

**Pour sauter le PI, démarrer directement l’étape 2.** Chaque étape
part du profil actif. Noter les valeurs initiales avant de remplacer
les réglages dans le YAML pour pouvoir les remettre si la validation
échoue. Une installation `--symlink-install` permet de viser le YAML
source. Sinon, indiquer son chemin avec `fichier_profil`.

Les trois étapes ont des objectifs distincts :

1. **Référence et PI.** Mesurer les huit consignes (**+0,3, +0,9, +1,5,
   +2,1 m/s** et **−0,3, −0,6, −0,9, −1,2 m/s**). Comparer Kp sur +0,9
   et −0,6 m/s en gardant Kp/Ti constant, puis Ti sur ±0,3 m/s à Kp fixe.
2. **Anticipation et intégrale.** Comparer le plafond d’anticipation
   aux paliers intermédiaires, puis le facteur aux paliers bas et
   intermédiaires. Le nœud élimine les candidats que le plafond rend
   équivalents et peut déplacer le début de la saturation vers 0,45 m/s
   pour mesurer l’effet du facteur à basse vitesse. Il examine ensuite
   les bornes d’intégrale de chaque sens. Une borne supérieure est
   essayée si elle limite le suivi avec de la marge à l’ESC. Une borne
   réduite est essayée si une pointe d’intégrale accompagne un
   dépassement et qu’il reste de la marge en régime établi.
3. **Validation.** Rejouer trois fois chaque consigne avec le profil
   actif. Le terminal indique les consignes validées dans chaque sens.
   Une nouvelle borne d’intégrale se vérifie notamment au palier le
   plus rapide du sens concerné.

`repetitions` vaut 2 pour le PI, `repetitions_auxiliaires` vaut 1 pour
la comparaison préliminaire de l’anticipation et des bornes, et
`validations` vaut 3 pour le contrôle final. Les variations initiales
du PI et de l’anticipation sont de ±20 %. Le nœud applique les
candidats à l’arrêt et active le diagnostic du STM32. Arrêter la
téléopération et les autres sources de `/cmd_ackermann` avant l’essai.

Si un passage de référence de la campagne a déjà utilisé la même
consigne et les mêmes gains, ses mesures comptent comme une des
répétitions de comparaison. À 0,3 m/s, le nœud peut terminer après
trois secondes d’observation et une seconde stable, si la branche
suivante reste possible. Si seuls des essais arrière restent à faire,
il utilise la place libre devant pour se replacer en avant quand la
distance estimée le permet.

La distance couvre chaque branche, arrêt compris. Le nœud réutilise
l’impulsion de freinage avant de la téléopération et apprend la distance
d’arrêt observée à mesure que la vitesse augmente. La valeur de `frein`
du profil est conservée. Le parcours repose sur la zone dégagée par
l’opérateur. Une perte de télémétrie, de diagnostic ou un écart de cap
interrompt l’essai.

Une mesure de survitesse déclenche immédiatement l’arrêt. Si son signe
est non confirmé dans les 200 premières millisecondes après l’engagement
de l’ESC, et qu’aucune survitesse confirmée ne suit pendant l’arrêt, le
nœud attend **Entrée** après immobilité pour refaire le passage. Une
survitesse confirmée, ou détectée hors de cette fenêtre, termine la
campagne.

Pour analyser un essai à partir du terminal, transmettre les lignes
`CAMPAGNE_PROPULSION`, `PASSAGE_PROPULSION`,
`DISTANCE_INSUFFISANTE_PROPULSION`, `PAUSE_PROPULSION`,
`TRANSIT_PROPULSION`, `CANDIDATS_AUXILIAIRES`, `DIAGNOSTIC_INTEGRALE`,
`REGLAGES_CANDIDATS`, `VALIDATION_PROPULSION` et
`ENREGISTREMENT_PROPULSION`. Inclure aussi `ECHEC_PROPULSION` si la
campagne échoue. Les données comprennent les gains, le temps et
la distance pour atteindre 90 % de la consigne, l’erreur de suivi, le
dépassement, la distance d’arrêt et la tension batterie. Chaque point de
`trace` contient le temps, la distance, la vitesse, l’état ESC, la
commande et l’intégrale. Les outils de calibration affichent les
résultats dans le terminal.

### Récupération du bus I²C

L’IMU, le sonar et l’écran utilisent le même bus. Si les lignes ou le
contrôleur I²C restent occupés pendant 25 ms, le STM32 tente de libérer
le bus avec jusqu’à neuf impulsions d’horloge, puis réinitialise le
contrôleur. Il espace les nouveaux essais de 250 ms tant que le bus
reste bloqué. Après récupération, il reconfigure l’IMU et l’écran et
reprend les mesures sonar. Le flux UART continue de signaler les
mesures indisponibles avec les indicateurs `imu_valid` et `range_valid`.

## Écran embarqué

L’écran démarre sur la page principale. BP1 (Haut) remonte d’une page
et BP2 (Bas) descend d’une page. La navigation boucle dans les deux sens.
Un appui détecté sur les deux boutons simultanément garde la page
courante. Les boutons servent uniquement à la navigation.

| Page | Contenu |
| --- | --- |
| Conduite | Profil, vitesse mesurée, consigne, batterie et état ESC |
| Capteurs | Débit de télémétrie UART en Hz, sonar, cap Yaw, vitesse de rotation Gz et accélération longitudinale Ax |
| Asservissement | État ESC, commande normalisée avec PWM en µs, écart de vitesse, intégrale avec sa borne |
| Gains | Kp et Ti affichés en colonnes AV et AR, maximum et facteur d’anticipation |
| ESC / Sécurité | Watchdog, commande de frein, durée minimale du freinage et seuil du filtre de la fourche |
| Direction | Offsets avant et arrière, butées gauche et droite du profil chargé |

Le `x` à droite de la vitesse correspond toujours à
`speed_sign_confirmed=false`. Sur
la page Capteurs, le `x` du sonar correspond à `range_valid=false` et
les trois marques IMU à `imu_valid=false`. Quand le sonar est désactivé,
la ligne affiche `disabled` avec le `x`. Le firmware prépare uniquement
le contenu de la page active et répartit les transferts de l’écran
sur plusieurs créneaux de télémétrie. La page Capteurs compte les
émissions UART et actualise la fréquence une fois par seconde. Elle
indique la cadence du STM32, distincte de la cadence ROS de la Pi.
Hors traction, l’écart et
l’intégrale restent affichés avec `PI inactif`. Les deux valeurs de
`Ti` restent visibles sur la page Réglages PI, même au neutre.

## Inversion de marche et asservissement

TIM6 pilote l’ESC à un pas nominal de 20 ms. Pour inverser le sens,
le firmware attend le premier zéro de vitesse de la fourche puis un
cycle supplémentaire de 20 ms sans nouveau front valide.

- **Avant → arrière**. Le premier signal négatif sert au freinage. Le
  firmware applique le frein pendant au moins 40 ms et le maintient
  jusqu’à l’arrêt confirmé tant que la consigne arrière reste active.
  Il tient ensuite le neutre 200 ms pour armer la marche arrière.
  Les nouvelles consignes ne raccourcissent pas cette phase. Tout
  nouveau front impose de confirmer de nouveau l’arrêt au neutre
  et de recommencer les 200 ms.
- **Arrière → avant**. Le firmware coupe la traction et attend l’arrêt
  au neutre avant d’engager la marche avant.
- Une consigne nulle ou une expiration du watchdog coupe la traction.
  Si l’arrière est armée, le STM32 attend l’arrêt optique au neutre,
  applique 1 545 µs pendant 40 ms sur Sorbonne1 pour réarmer l’avant,
  puis retourne à l’état Neutre. La même séquence s’applique si Stop
  interrompt un freinage déjà émis. Depuis la marche avant, une
  consigne nulle sans freinage préalable laisse la voiture en roue libre.

Le PI agit sur la vitesse en valeur absolue. L’intégrale est remise à
zéro en quittant la traction, lors d’un changement d’état et à
l’application d’un profil. Le firmware bloque l’accumulation vers la
saturation et borne séparément l’intégrale et la commande pour chaque
sens. L’anticipation est commune aux deux sens. Sorbonne1 utilise un
`Kp` de 0,050 dans les deux sens et des `Ti` de 0,480 s en avant et
0,200 s en arrière. Pour un ancien YAML, le bridge reprend `kp` dans les
deux sens, `ti` en avant et `ti / Gain_Ki_Reverse` en arrière. Le
réglage `frein=-1.0` rétablit l’impulsion
historique de 1 000 µs.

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

La fourche optique fournit la valeur absolue de la vitesse. Le STM32
valide un front descendant si le niveau bas dure au moins
`fourche_filtre_us`. Il calcule la vitesse à partir de l’intervalle entre
les fronts descendants validés. Une impulsion rejetée ne compte ni pour
la vitesse ni pour la détection d’arrêt.

Le seuil de 20 µs rejette les impulsions de 3 à 7 µs observées à l’arrêt.
À ce réglage, la lecture est restée continue jusqu’à 4,09 m/s roues
libres, sans tachymètre de référence. Au sol, le Stop suivi d’un recul
et la reprise arrière après expiration du watchdog ont été vérifiés à
±0,25 m/s de consigne. Les 168 trames qui ont suivi l’arrêt final ont
toutes indiqué 0 m/s.

Au départ,
le STM32 estime le sens avec une intégration courte de l’accélération
longitudinale corrigée de son biais et avec la cohérence entre cette
accélération et les variations des intervalles de la fourche. L’estimation
dispose de 900 ms après le début du mouvement. Pendant une poussée lente,
le signe et la télémétrie utilisent un seuil de 220 ms sans front pour
confirmer l’arrêt. La magnitude issue de la dernière paire de fronts
est alors limitée par le temps écoulé depuis le dernier front.

L’intégration est remise à zéro à l’arrêt et entre les sens de
traction. Le biais est ajusté à l’arrêt à partir des mesures stables.
Le critère d’arrêt et la mesure de vitesse utilisés par la boucle
d’asservissement ESC conservent leurs temporisations propres.

Pendant une transition ESC, l’IMU conserve un sens déjà établi et
attend la fin de la transition pour en acquérir un nouveau. Après
un changement de sens de traction, deux nouveaux fronts sont requis
pour calculer la première magnitude dans le nouveau sens. Si le
sens IMU est indéterminé, le signe publié suit le dernier sens de
traction de l’ESC. Lorsqu’un sens ESC est disponible, un signe IMU
nouvellement estimé doit lui être cohérent et l’accélération nette
du châssis doit corroborer la montée de vitesse de la fourche.
Cela écarte les oscillations dues à la rotation des roues hors sol.
Au neutre, les départs manuels sans sens ESC conservent leurs
critères IMU et fourche. Le freinage avant conserve le signe positif
et la décélération arrière conserve le signe négatif. Si aucun sens
n’est disponible, le firmware publie la magnitude positive mesurée
par la fourche.

Sur la page principale, un `x` à droite de la vitesse indique que
le signe IMU est indéterminé, y compris lorsque le repli ESC
fournit le signe publié. Le `x` couvre les deux cas, repli ESC
et magnitude seule, avec `speed_sign_confirmed=false` dans les deux cas.
Un arrêt confirmé donne zéro avec `speed_sign_confirmed=true`.
Pendant une inversion, un zéro faute de nouvelle paire de fronts
garde `speed_sign_confirmed=false` jusqu’à une mesure exploitable
ou à la confirmation de l’arrêt.

Avant la révision 1, les poussées manuelles ont confirmé les deux
signes. L’essai au sol à ±0,250 m/s a confirmé le passage par zéro avant chaque
changement de signe, avec une première vitesse arrière à 706 ms et
une première vitesse avant à 378 ms après les demandes respectives.
L’IMU est restée valide pendant l’essai, le `x` a été observé sur
l’écran et la vitesse mesurée est revenue à zéro au neutre.

## Déploiement de la révision 1

La trame de télémétrie ajoute `speed_valid` après `range_valid`. Après
le nom du véhicule et `sonar_actif`, la trame de profil transmet huit
entiers en millionièmes, dans cet ordre : `Gain_Ki_Reverse`,
`anticipation_max`, `anticipation_facteur`, `integrale_max_avant`,
`integrale_max_arriere`, deux champs réservés, puis `frein`. Le bridge
envoie `1000000` dans les deux champs réservés, auparavant consacrés aux
limites de traction. Le firmware accepte aussi les anciens profils. Les
limites de vitesse absentes de la trame prennent les valeurs embarquées
de 4,0 m/s en avant et 2,0 m/s en arrière.

Flasher le firmware et reconstruire le paquet avec
`colcon build --symlink-install --packages-select low_level`. Les
abonnés compilés qui utilisent `Stm32Telemetry` doivent être
reconstruits avec l’interface mise à jour. Relancer le bridge et les
abonnés avec l’environnement ROS correspondant.

### Validation de la révision 1

Le paquet a été reconstruit dans un workspace de test séparé sur la Pi.
Avec le STM32 réel sur USB, `/stm32` a été mesuré entre 39,98 et 40,00 Hz.
Les profils invalides ont été refusés. La désactivation du sonar a
conservé la dernière distance avec `range_valid=false`, et le repli ESC
a publié une vitesse négative avec `speed_valid=false`.

Les deux essais roues hors sol à ±0,250 m/s ont confirmé les inversions
et le retour au neutre à vitesse nulle. Le premier recul a été mesuré
entre 425 et 450 ms, la reprise avant entre 200 et 225 ms. Des pointes
arrière ont atteint −0,650 m/s sur une trame. Les intervalles bruts de
la fourche n’ont pas été capturés et la cause reste indéterminée.

Les six pages et la navigation Haut/Bas ont été vérifiées visuellement
à l’arrêt sur Sorbonne1.

## Révision 2

Le freinage avant → arrière reste actif tant que la consigne arrière
reste valide et que l’arrêt n’est pas confirmé. Le minimum de 40 ms et
le neutre d’armement de 200 ms sont conservés. Le profil, la trame UART
et le type ROS de la révision 1 restent compatibles.

Le test logiciel a maintenu le frein à 1 000 µs pendant 660 ms jusqu’à
l’arrêt simulé, puis a vérifié le neutre de 200 ms et les libellés selon
l’état de l’ESC. Roues hors sol à ±0,250 m/s, le recul a été détecté
après 403 ms et la reprise avant après 180 ms. Une consigne unique
sans renvoi a donné un retour à vitesse nulle après 2,112 s, avec
un watchdog réglé à 2 s. L’UART a été mesuré à 39,87 Hz.

Les libellés des pages Asservissement, Réglages PI et ESC / Sécurité
ont été confirmés lisibles sur l’écran de Sorbonne1.


## Révision 3

Le dernier champ de la trame conserve sa position. En ROS, il s’appelle
désormais `speed_sign_confirmed`. Reconstruire `low_level` et les abonnés
compilés qui utilisent cette interface. La valeur `speed_m_s` continue
d’être publiée indépendamment de ce champ. Le repli ESC permet de
signer la vitesse des roues quand elles tournent hors sol.

Sur le jeu de quatre poussées manuelles utilisé pour comparer les
estimateurs, les quatre sens attendus ont été retrouvés. Le nombre de
trames sans signe entre le premier et le dernier front des poussées
est passé de 41 à 35. Cette comparaison a été faite par rejeu des
mêmes captures.

La validation sur Sorbonne1 a ensuite confirmé les deux signes IMU
pendant des poussées lentes au sol. Un départ sans preuve suffisante
reste indécis. Lors d’un essai motorisé à ±0,250 m/s, le premier
recul a été publié après 781 ms et le retour avant après 405 ms.
La vitesse est passée par zéro dans les deux transitions et au
neutre final. La trame UART normale a été vérifiée à 39,88 Hz
après retrait du firmware de diagnostic.

La validation de `speed_sign_confirmed` a confirmé 265 trames dans le
bon sens pendant deux poussées manuelles au neutre, avec six trames
initiales laissées indécises. Après filtrage des vibrations, deux
cycles roues en l’air à ±0,250 m/s ont publié les deux signes de
repli ESC sans confirmation IMU pendant le mouvement. Au neutre
final, la vitesse était nulle et le booléen vrai.

Sous propulsion au sol, les changements brusques de consigne et les
inversions avant → arrière → avant à ±0,250 m/s ont conservé un signe
cohérent avec le déplacement observé, quelle que soit la valeur du
booléen. Une demande de recul annulée après 120 ms a conservé une
vitesse positive pendant le freinage et la reprise avant. L’arrêt
final a été publié à 0 m/s avec `speed_sign_confirmed=true`.
