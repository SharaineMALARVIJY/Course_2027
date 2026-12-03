# Évolutions fonctionnelles du STM32 et du bridge ROS 2

Référence de départ : `bdf2873`, premier commit propre à la branche `stm32-and-low-level`. Le firmware pilotait déjà la direction et la propulsion et émettait une télémétrie série élémentaire. Le nœud ROS d’origine relayait les consignes Ackermann vers le STM32.

## Firmware STM32

- **Propulsion.** L’asservissement PI fonctionne dans les deux sens, avec des gains et des bornes d’intégrale propres à chaque sens et une anticipation réglable. La machine à états de l’ESC maintient le freinage jusqu’à l’arrêt confirmé avant d’armer le recul, attend l’arrêt pour repartir en avant et réarme l’avant après un retour au neutre en marche arrière.
- **Sécurité et direction.** Le watchdog coupe la traction et recentre la direction en l’absence de consignes valides. Le firmware applique les limites de vitesse du profil et gère le centre, les offsets de direction avant et arrière et les butées gauche et droite.
- **Vitesse mesurée.** La fourche optique filtre les impulsions parasites. L’IMU et les fronts de la fourche servent à confirmer le sens du mouvement. Le dernier sens de traction de l’ESC sert de repli et la télémétrie indique si le signe est confirmé.
- **Capteurs.** La télémétrie ajoute le quaternion et les accélérations longitudinales et latérales du BNO055 dans le repère du véhicule. Elle inclut aussi le sonar SRF10, activable par profil, et signale la validité des mesures IMU et sonar. Le firmware tente de rétablir le bus I²C en cas de blocage.
- **UART et profils.** Le STM32 démarre avec un profil embarqué. Il peut appliquer en RAM un profil nommé reçu sur l’UART, véhicule immobilisé et ESC au neutre, puis acquitter la demande. Les trames reçues sont mises en file et validées. La cadence d’émission de la télémétrie passe d’environ 4 Hz à 40 Hz. À 2,0 m/s, la distance parcourue entre deux trames passe d’environ 50 cm à 5 cm, ce qui permet de rafraîchir plus souvent l’odométrie utilisée par la navigation, notamment si Nav2 est utilisé. Des données supplémentaires sont émises sur demande pour la calibration.
- **Écran embarqué.** Les deux boutons parcourent six pages consacrées à la conduite, aux capteurs, à l’asservissement, aux gains, à l’ESC et à la direction. L’écran indique notamment le profil actif, l’état de l’ESC et la validité des mesures.

## Bridge ROS 2

- **Commandes et liaison série.** Le nœud `bridge_stm32` reçoit les commandes `AckermannDrive` sur `/cmd_ackermann`, contrôle leur encodage et les transmet au STM32. Les réglages de direction s’appliquent désormais sur la carte. Le bridge resynchronise la liaison au démarrage, conserve les fragments de trame et borne les attentes de lecture et d’écriture.
- **Télémétrie ROS.** Le bridge publie les mesures et leurs indicateurs de validité sur `/stm32` avec le type `Stm32Telemetry`, à une cadence réglable de 20 à 40 Hz. Le topic optionnel `/stm32_debug` expose les données de l’asservissement. L’odométrie consomme la télémétrie typée et suspend l’intégration pendant une indisponibilité de l’IMU.
- **Gestion des profils.** Le bridge charge un profil YAML par nom, `Sorbonne1` par défaut, et l’envoie à réception de la première télémétrie. Les réglages peuvent être modifiés via les paramètres ROS et le profil acquitté est publié sur `/bridge_stm32/profil_applique`. À l’arrêt normal, le bridge envoie le neutre et demande le retour au profil embarqué une fois l’immobilité confirmée.

## Outils de mise au point

- **Calibration sur véhicule.** Les outils règlent la direction en marche avant et arrière, puis la propulsion par étapes (gains PI, anticipation et bornes d’intégrale, validation). Les réglages retenus s’enregistrent dans le profil YAML. Le profil Sorbonne1 intègre les réglages issus des essais.
- **Téléopération clavier.** Le nœud `teleop` répète les consignes à 20 Hz, permet de freiner, de revenir au neutre et d’inverser le sens demandé. Il borne les consignes et affiche le suivi de vitesse à partir de `/stm32`.

[Guide du bridge et des calibrations](../src/low_level/README.md) · [Guide de la téléopération](../src/high_level/README.md)
