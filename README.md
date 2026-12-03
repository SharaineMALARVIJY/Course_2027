# Course 2027

### Voiture réelle

Le [guide du paquet low_level](src/low_level/README.md) couvre le lancement
sur la Pi, le profil Sorbonne1, la télémétrie typée `/stm32` et l’odométrie.
Il décrit aussi la [calibration alternée de la direction](src/low_level/README.md#calibration-alternée-avant-et-arrière)
et la [calibration de l’asservissement](src/low_level/README.md#calibration-de-lasservissement-en-vitesse).

### Installation sur macOS en natif

Pour installer **ROS 2 Jazzy** et **Webots** en natif sur Mac Apple Silicon (sans VM ni Docker), suivez les scripts et guides (installation automatisée) sur ce dépôt :
👉 [floriantholin/ros2-jazzy-webots-macos](https://github.com/floriantholin/ros2-jazzy-webots-macos)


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


