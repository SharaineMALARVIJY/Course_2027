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

Dans un terminal distant, vérifier que le clone est propre, récupérer
les commits de la branche et reconstruire avant de relancer les nœuds.

```sh
cd ~/ros2_ws
git status -sb
git branch --show-current
git pull --ff-only
git log -1 --oneline
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to low_level
source install/setup.bash
```

Si le dépôt contient des modifications locales ou si la branche diffère,
les examiner avant le pull. Pour actualiser un pilote déjà importé,
vérifier sa branche dans son dossier et effectuer son propre
`git pull --ff-only`, puis reconstruire. Le flash STM32 est une opération
distincte du pull Git et du build ROS 2.

## Lancement

```sh
ros2 launch low_level car_bringup.launch.py
```

Le lancement démarre le lidar C1, le pont STM32 et l’odométrie. Pour vérifier
le STM32 seul sur la voiture, utiliser `ros2 run low_level stm32_uart_bridge`,
puis `ros2 topic echo /stm32_read` dans un autre terminal.
Le pont utilise le port historique `/dev/ttyACM0` à 115200 bauds,
souscrit à `cmd_ackermann` et publie `stm32_read`. Le lancement historique
du filtre laser dépendait d'un YAML absent de la copie récupérée.
