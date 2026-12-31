# Course 2027

## Simulation

### Changer les perfs

Dans le fichier worlds/Piste_CoVAPSy_2025a.wbt il faut changer 

```
WorldInfo {
  basicTimeStep 8 # Reduced from 32 ms to improve vehicle dynamics at higher speeds
  FPS 30 # Rendering at ~30 FPS may be needed on slower machines
}
```

### Activer et désactiver les voitures

Dans le fichier worlds/Piste_CoVAPSy_2025a.wbt (à la toute fin) il faut décommenté les voitures 

Et en plus pour la voiture jaune et bleu il faut décommenté `webots_bridge` et `state_publisher` dans webots_sim.launch.py

### Comment lancer les controller ros2 de la voiture bleu

Lancer la simulation (sans ou avec camera)
```bash
ros2 launch webots_sim webots_sim.launch.py
ros2 launch webots_sim webots_sim_cam.launch.py
```

Téléoperation
```bash
ros2 launch car_rosconfr teleop_ps4.launch.py

ros2 run car_rosconfr teleop_ackermann
```

Algorithme réactif:
```bash
ros2 run car_rosconfr follow_gap_blue
ros2 run car_rosconfr dial_nav_blue
ros2 run car_rosconfr simple_reactive_with_recovery_node
```

### Caméra 3D de la voiture jaune

Lancer `ros2 launch webots_sim webots_sim_rgbd.launch.py` pour obtenir la couleur,
la profondeur et le nuage de points. Le [diagnostic RGB-D](src/rgbd_perception/README.md)
permet de vérifier la distance devant la caméra.

## Voiture réelle

| Besoin | Guide |
| --- | --- |
| Installer les paquets sur la Raspberry Pi, démarrer le lidar et le bridge, vérifier la télémétrie ou calibrer le véhicule | [Interface ROS 2 · low_level](src/low_level/README.md) |
| Démarrer la RealSense D435i seule ou avec le véhicule | [Caméra 3D optionnelle](src/low_level/README.md#caméra-3d-optionnelle) |
| Piloter au clavier | [Téléopération · high_level](src/high_level/README.md) |
| Compiler ou flasher la carte, comprendre l’asservissement et les conversions des capteurs | [Firmware STM32](stm32/README.md) |
| Identifier une référence matérielle | [Composants des voitures](docs/car%20components.md) |

Un nœud de conduite doit envoier les consignes sur `/cmd_ackermann`.
Le bridge les transmet au STM32, qui pilote la direction et la propulsion. 

Les données du stm32 (dont la vitesse mesurée) sont publiées dans `/stm32`. Le type s'obtient avec cet import : `from low_level.msg import Stm32Telemetry`.

La [synthèse fonctionnelle](docs/evolutions-fonctionnelles-stm32-et-bridge.md) documente les évolutions fonctionelles du firmware du stm32 depuis celui de la rosconf_fr_2026.

# Divers

Les programmes de la ROSCon FR 2026 sont dans
[`archive_rosconfr2026/`](archive_rosconfr2026/README.md).

Pour installer ROS 2 Jazzy et Webots en natif sur Mac Apple Silicon,
voir le [guide d’installation macOS](https://github.com/floriantholin/ros2-jazzy-webots-macos).
