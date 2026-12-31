# Diagnostic de la caméra RGB-D

Le nœud `test_pointcloud` lit un nuage `sensor_msgs/msg/PointCloud2` et affiche
une distance en mètres devant la caméra. Le paramètre `cloud_topic` sélectionne
le flux. Le même nœud fonctionne sous ROS 2 Jazzy avec Webots et la D435i.

## Dans Webots

Depuis la racine du workspace, compiler les paquets puis lancer la simulation.

```sh
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to webots_sim rgbd_perception
source install/setup.bash
ros2 launch webots_sim webots_sim_rgbd.launch.py
```

Dans un deuxième terminal à la racine du workspace, lancer le diagnostic.

```sh
source install/setup.bash
ros2 run rgbd_perception test_pointcloud --ros-args -p use_sim_time:=true
```

Le monde RGB-D attend un contrôleur ROS pour la voiture jaune uniquement.
Garder les réglages par défaut `use_yellow:=true` et `use_blue:=false`.
Webots publie les images couleur
et profondeur sous `/yellow_car/camera/color/image_raw` et
`/yellow_car/camera/depth/image_raw`. Le diagnostic écoute par défaut
`/yellow_car/camera/colored_points`. Pour visualiser ce nuage dans RViz,
choisir `camera_link` comme repère fixe et ajouter un affichage PointCloud2.

## Avec la RealSense D435i

Suivre le [guide du pilote et du démarrage](../low_level/README.md#caméra-3d-optionnelle).
Lancer la caméra seule avec `ros2 launch low_level realsense_debug.launch.py`
ou activer `enable_rgbd:=true` au démarrage du véhicule.

Dans un deuxième terminal à la racine du workspace, lancer

```sh
source install/setup.bash
ros2 run rgbd_perception test_pointcloud --ros-args \
    -p cloud_topic:=/camera/camera/depth/color/points
```

Placer un objet dans l'axe de la caméra et vérifier que la distance affichée
diminue quand l'objet se rapproche.

## Interpréter la mesure

Le diagnostic lit un point sur huit et élimine les coordonnées non finies.
Il utilise le repère indiqué dans le message et TF pour exprimer les points
dans `camera_link` (X vers l'avant, Y vers la gauche, Z vers le haut).
Le pilote RealSense fournit les transformations depuis ses repères optiques.
Si la transformation manque, le nœud signale une erreur TF et attend un nouveau nuage.

La zone de mesure s'étend de 0,20 à 4 m devant la caméra, à moins de 25 cm
de son axe latéral et entre −3 et +30 cm en hauteur. Le nœud affiche au plus
une fois par seconde le dixième percentile des distances longitudinales.
Cette estimation limite l'influence des points isolés. Elle dépend aussi de la
surface occupée par chaque obstacle dans le nuage.
