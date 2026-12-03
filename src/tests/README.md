# Essais de propulsion

Le nœud `propulsion` exécute un palier rectiligne de vitesse signée. Il attend un
armement explicite et se termine après le suivi de l'arrêt. Relancer le nœud
pour chaque passage. À l'armement, le véhicule doit être immobile, le bridge
doit avoir confirmé le profil via `/bridge_stm32/profil_applique` et
aucun autre nœud (téléopération comprise) ne doit publier sur `/cmd_ackermann`.

Calibrer les offsets de direction avant les gains de propulsion.
Voir [la calibration de la direction](../low_level/README.md#calibrer-la-direction).
Pour régler les gains avant et arrière, l’anticipation et les bornes
d’intégrale sur plusieurs paliers, voir les
[trois étapes de calibration](../low_level/README.md#calibration-de-lasservissement-en-vitesse).

## Lancer un passage

Sur la Pi, après avoir chargé l'environnement ROS 2 Jazzy, reconstruire le
bridge et le paquet d'essai, puis démarrer le bringup matériel habituel.

```sh
colcon build --symlink-install --packages-select low_level tests
source install/setup.bash
ros2 run low_level bridge_stm32.py
```

Le dernier appel est suffisant pour un essai arrière. En avant, démarrer
aussi le lidar, ou utiliser le bringup `ros2 launch low_level car_bringup.launch.py`
qui démarre déjà les deux. Vérifier le sens de l'axe du lidar et le secteur
surveillé, et laisser le parcours dégagé avec un opérateur prêt à couper
la propulsion. Placer une cible large pour les premiers essais de distance.

```sh
ros2 run tests propulsion --ros-args -p vitesse:=-0.4 -p csv:=recul-04-01.csv
# Depuis un autre terminal
ros2 service call /essai_propulsion/armer std_srvs/srv/Trigger '{}'
ros2 service call /essai_propulsion/arreter std_srvs/srv/Trigger '{}'
```

La commande d'arrêt est à appeler pour interrompre le passage. Ctrl-C en
cours d'essai déclenche également l'arrêt et conserve le suivi de vitesse.
Le fichier CSV doit avoir un nom neuf à chaque passage. À défaut, le nom
est généré dans le répertoire courant.

## Seuil et limites

- En avant, `topic_scan` vaut `/scan`. `cap_lidar_deg` désigne le cap avant
  dans le repère du scan (180° avec le montage de `car_bringup`). Le nœud cherche le retour de plus
  faible distance longitudinale dans un couloir défini par `demi_largeur_m`
  (0,30 m de chaque côté par défaut). Mesurer ce paramètre sur la voiture
  et vérifier que le scan couvre le couloir devant elle.
- En arrière, seuls les échos valides dans les 0,60 m comptent comme
  obstacles. L'absence d'écho permet de poursuivre le palier. Le profil
  acquitté doit activer le sonar. La perte de télémétrie arrête le passage.
- Le seuil vaut `marge_m + v × latence_s + v² / (2 × deceleration_m_s2)`.
  La vitesse utilisée est le maximum des valeurs absolues de la consigne
  et de la vitesse mesurée. Les latences et décélérations sont distinctes
  (`latence_avant_s`, `latence_arriere_s`, `deceleration_avant_m_s2`,
  `deceleration_arriere_m_s2`). La marge inclut le décalage entre le
  capteur et le bord du véhicule. Les valeurs initiales restent à valider
  au sol, en mesurant la roue libre à l'arrière et le freinage à l'avant.
- La plage utilisée est de 0,4 à 2,0 m/s en avant. En arrière,
  `plafond_arriere` vaut 0,8 m/s et peut être réglé jusqu'à 1,2 m/s.
  Un seuil arrière qui atteint la portée du sonar empêche l'armement ou
  termine le palier. Avec les valeurs initiales, 0,8 m/s en arrière
  demande déjà un seuil supérieur à 0,60 m.
- `duree_max_s` (5 s) et `distance_max_m` (3 m estimés par la fourche)
  limitent le palier. La distance d'arrêt s'y ajoute. La marche avant
  utilise une demande de freinage unique suivie du neutre, tandis que
  la marche arrière utilise le neutre dès la demande d'arrêt.

## Traces et progression

Partir de 0,4 m/s dans les deux sens. En avant, monter par paliers à 0,8,
1,2, 1,6 et 2,0 m/s si le dégagement et les distances observées le
permettent. En arrière, mesurer à 0,4 puis 0,6 m/s avant de choisir le
palier suivant. Répéter les passages à 1,2 m/s en avant pour régler la
vitesse de croisière.

Le CSV enregistre la commande publiée, la vitesse, les validités, les
distances, le profil acquitté, les paramètres d'essai et le motif d'arrêt.
La trace continue au neutre jusqu'à confirmation de l'immobilité ou
expiration du suivi. L'écart entre la distance intégrée à la demande
d'arrêt et en fin d'essai donne une estimation de la distance d'arrêt.
Le palier permet aussi de mesurer le temps de montée, le dépassement
et l'erreur en régime établi. Pour conserver également les scans bruts
et les messages ROS, lancer avant le passage :

```sh
ros2 bag record /cmd_ackermann /stm32 /scan /bridge_stm32/profil_applique
```
