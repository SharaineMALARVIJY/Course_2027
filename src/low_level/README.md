# low_level

Paquet ROS 2 de la voiture réelle. Le firmware est dans `stm32/`.

## Connection à la voiture réelle

Elle se connecte en Client sur : 

    SSID: rosconfr-5G
    password: rosconfr2026

ssh :

    ssh sorbonne@sorbonne.local
    password: sorbonne

## Installation

Depuis la racine du workspace ROS 2, avec `Course_2027` cloné dans `src/` :

```sh
vcs import src < src/Course_2027/dependencies.repos
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to low_level
source install/setup.bash
```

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
