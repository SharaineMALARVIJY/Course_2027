# Évolutions fonctionnelles du STM32 et du bridge ROS 2

**Périmètre :** évolutions de la branche `stm32-and-low-level`, du commit `bdf2873` à la révision `94f485f`.

Les références PBI (Product Backlog Items) renvoient aux fonctionnalités et aux critères d’acceptation du backlog. Les PBI-01 à PBI-18 ainsi que le PBI-21 correspondent au travail réalisé ; les PBI-19, PBI-20 et PBI-22 restent à réaliser.

## 1. Contexte et objectif du travail

La couche bas-niveau assure l'interface entre les logiciels de navigation et les composants physiques du véhicule. Elle repose sur deux éléments :

- Le **STM32**, microcontrôleur chargé de piloter la propulsion et la direction, de récupérer les mesures des capteurs et de gérer le comportement du véhicule.
- Le **bridge ROS 2**, passerelle logicielle qui transmet les consignes de conduite au STM32 et met les mesures du véhicule à disposition des autres logiciels, notamment ceux de localisation et de navigation.

Le code d'origine permettait déjà de commander la vitesse et la direction du véhicule et de remonter une télémétrie série élémentaire. Le travail réalisé consiste à enrichir et fiabiliser cette base afin de mieux maîtriser le comportement du véhicule, d'améliorer les informations disponibles pour la navigation et de faciliter les réglages et les essais sur piste.

## 2. Amélioration du pilotage du véhicule

### Asservissement de la vitesse en marche avant et arrière — PBI-01

L'asservissement de la propulsion a été étendu aux deux sens de déplacement. Il repose sur un correcteur PI, qui ajuste la commande du moteur en fonction de l'écart entre la vitesse demandée et la vitesse mesurée.

Les paramètres de correction, les limites du terme intégral et l'anticipation de la commande sont réglables séparément pour la marche avant et la marche arrière. Cette distinction permet d'adapter la régulation aux différences de comportement du véhicule selon son sens de déplacement. Le terme intégral est limité pour éviter son accumulation en saturation et réinitialisé lors des transitions du variateur, au neutre et à l’application d’un profil.

### Gestion des changements de sens — PBI-02

Une machine à états gère les différentes phases de fonctionnement du variateur électronique du moteur (ESC) : traction, freinage, neutre et transitions entre marche avant et marche arrière.

Lorsqu'une demande de recul est maintenue pendant la marche avant, le système freine jusqu'à l'arrêt confirmé, puis passe au neutre pour armer le recul. Le passage du recul à la marche avant attend également l'arrêt. Un retour au neutre après le recul permet de réarmer la marche avant. Le freinage actif lors d'une simple réduction de vitesse en marche avant reste à développer (PBI-19).

Cette évolution permet de maîtriser les transitions entre les deux sens de déplacement sans laisser au logiciel de navigation la responsabilité de gérer les particularités du variateur.

### Réglage de la direction — PBI-04

Les corrections de direction sont désormais appliquées directement sur le STM32. Le centre de la direction, les corrections propres à la marche avant et arrière ainsi que les butées gauche et droite sont configurables.

Des limites de vitesse distinctes sont également définies pour la marche avant et arrière.

Ces réglages permettent de compenser les imperfections mécaniques du véhicule et d'adapter les commandes de braquage à ses caractéristiques physiques.

### Sécurité en cas de perte de communication — PBI-03

Un mécanisme de surveillance des consignes (watchdog) coupe la traction et recentre la direction lorsque le STM32 ne reçoit plus de commandes valides pendant un délai défini. Les limites de vitesse du profil actif (PBI-04) sont également appliquées directement par le microcontrôleur.

Ces protections permettent au véhicule de réagir localement à une interruption de communication, indépendamment du logiciel de navigation. La coupure de traction ne constitue toutefois pas à elle seule une garantie d'arrêt immédiat.

## 3. Amélioration des mesures et de leur transmission

### Mesure de la vitesse et du sens de déplacement — PBI-05

La mesure de vitesse repose sur une fourche optique qui détecte le passage de repères sur un élément en rotation. Un filtrage des impulsions parasites a été ajouté afin de fiabiliser cette mesure.

La fourche ne permettant pas à elle seule de déterminer le sens du déplacement, ses informations sont combinées avec celles de la centrale inertielle (IMU). Lorsque le sens ne peut pas être confirmé, le dernier sens de traction du variateur est utilisé comme solution de repli.

Le système transmet ainsi une vitesse signée, accompagnée d'un indicateur précisant si son signe a été confirmé. Cette information permet notamment à l'odométrie de distinguer les déplacements vers l'avant et vers l'arrière.

### Enrichissement des données capteurs — PBI-06, PBI-07, PBI-08

La télémétrie a été enrichie avec les données suivantes :

- L'orientation du véhicule, représentée par un quaternion fourni par l'IMU BNO055, ainsi que le cap et la vitesse de rotation autour de l'axe vertical (PBI-06).
- Les accélérations longitudinales et latérales, exprimées dans le repère du véhicule.
- La distance mesurée par le sonar SRF10, activable selon l'équipement du véhicule et désactivé par défaut dans les profils livrés (PBI-07).
- Des indicateurs de validité des mesures de l'IMU, du sonar et du signe de la vitesse.

Ces indicateurs permettent aux logiciels qui exploitent les mesures de distinguer les données valides des informations indisponibles ou incertaines. Un mécanisme de récupération du bus de communication I²C a également été ajouté pour tenter de rétablir les échanges avec les périphériques en cas de blocage (PBI-08).

### Caractérisation des capteurs et de leurs incertitudes — PBI-21

Les caractéristiques physiques du sonar SRF10 (portées minimale et maximale, angle d'ouverture et type de radiation) ainsi que les matrices de covariance des mesures du BNO055 (orientation, vitesse angulaire et accélération linéaire) ont été renseignées à partir des données constructeur. Ces données sont centralisées dans un fichier YAML dédié, organisé par référence de capteur. Les véhicules étant équipés des mêmes capteurs, ces données sont communes à l’ensemble du parc et ne nécessitent pas de configuration individuelle.

Les covariances représentent les incertitudes associées aux mesures et permettent aux algorithmes de fusion de capteurs et de localisation de mieux pondérer les informations reçues. La mise à disposition des interfaces ROS 2 standards par un nœud d'adaptation dédié reste à réaliser (PBI-20).

### Augmentation de la fréquence de télémétrie — PBI-11

La fréquence de transmission des mesures du STM32 est passée d'environ **4 Hz à 40 Hz**, soit une fréquence dix fois supérieure.

| | Code d'origine | Code modifié |
| --- | ---: | ---: |
| Fréquence d'émission | ~4 Hz | 40 Hz |
| Intervalle entre deux trames | ~250 ms | 25 ms |
| Distance parcourue entre deux trames à 2 m/s | ~50 cm | 5 cm |

Cette évolution permet aux logiciels de localisation et de navigation, notamment Nav2 lorsqu'il est utilisé, de disposer d'informations plus régulièrement actualisées. Elle réduit le déplacement effectué entre deux remontées de mesures, sans pour autant garantir à elle seule une amélioration de la précision de localisation.

## 4. Évolution du bridge ROS 2

### Fiabilisation des échanges avec le STM32 — PBI-10

Le bridge conserve son rôle initial de transmission des consignes de vitesse et de braquage, reçues sur `/cmd_ackermann`. La communication série a été renforcée par la validation des trames, la resynchronisation au démarrage, la conservation des fragments de messages reçus et la limitation des temps d'attente en lecture et en écriture. Côté STM32, les trames reçues sont mises en file et validées avant traitement.

Ces modifications visent à limiter les erreurs de communication et les blocages liés aux échanges entre les deux systèmes.

### Mise à disposition des mesures pour la navigation — PBI-11, PBI-13

Les données du STM32 sont désormais publiées sur le topic ROS 2 `/stm32` au moyen d'un message structuré (`Stm32Telemetry`), à une fréquence configurable de 20 à 40 Hz.

Les autres nœuds peuvent ainsi accéder directement aux mesures et à leurs indicateurs de validité. Un topic de diagnostic optionnel, `/stm32_debug`, fournit des informations supplémentaires sur le fonctionnement interne de l'asservissement.

Le nœud d'odométrie a également été adapté à cette nouvelle télémétrie. Il suspend l'intégration lorsque les données de l'IMU sont indisponibles, afin de ne pas poursuivre le calcul à partir de mesures invalides.

## 5. Configuration et adaptation aux différents véhicules — PBI-12

Un système de profils permet de regrouper les réglages propres à chaque véhicule dans des fichiers YAML : paramètres d'asservissement, corrections de direction, limites de vitesse, activation des équipements, notamment. Les caractéristiques des capteurs sont définies séparément dans un fichier YAML commun, par référence de capteur (PBI-21).

Le STM32 démarre avec un profil embarqué. Au démarrage du bridge, le profil sélectionné (`Sorbonne1` par défaut) est transmis au microcontrôleur après réception de la première télémétrie. Le firmware applique le profil à l’état `ESC_NEUTRE` ou `ESC_INITIALISATION`, avec une sortie PWM au neutre et une consigne de vitesse nulle ou inactive. Au Neutre, le profil est accepté même si la roue tourne.

Les réglages peuvent être modifiés via les paramètres ROS 2, sans recompilation du firmware. Le profil est appliqué en mémoire vive et son application est confirmée par le STM32. Le bridge publie le nom du profil acquitté sur `/bridge_stm32/profil_applique`.

Lors d'un arrêt normal du bridge, celui-ci envoie une commande de neutre et demande le retour au profil embarqué (`default_stm32`) une fois l'immobilité confirmée.

Cette fonctionnalité facilite l'utilisation d'un même firmware sur plusieurs véhicules et permet de modifier les réglages au cours des campagnes d'essais sans reflasher le microcontrôleur.

## 6. Outils de calibration, de diagnostic et d'essai

### Calibration sur véhicule — PBI-15, PBI-16

Des outils de calibration permettent de déterminer les réglages adaptés au comportement réel du véhicule. La procédure couvre les corrections de direction en marche avant et arrière, puis les paramètres de propulsion : gains PI, anticipation, limites d'intégrale et validation des réglages.

Les valeurs retenues sont enregistrées dans le profil YAML du véhicule. Le profil `Sorbonne1` intègre ainsi les réglages issus des essais réalisés.

### Diagnostic directement sur le véhicule — PBI-09

L'affichage embarqué a été enrichi de six pages accessibles à l'aide des deux boutons physiques : conduite, capteurs, asservissement, gains, ESC et direction.

Il permet de consulter directement sur le véhicule les mesures, le profil actif, l'état du variateur, les paramètres de régulation et la validité des capteurs, sans avoir systématiquement recours à un ordinateur.

### Téléopération au clavier — PBI-14

Le nœud `teleop` permet de piloter manuellement le véhicule en envoyant des consignes à 20 Hz. Il permet de modifier la vitesse et la direction, de demander un arrêt avec freinage en marche avant lorsque les conditions sont réunies, de revenir au neutre et de demander une inversion du sens de déplacement. Les consignes sont bornées côté clavier, puis soumises aux limites du profil actif sur le STM32.

L'affichage de la vitesse demandée et de la vitesse mesurée facilite l'observation du comportement du véhicule et les essais de l'asservissement indépendamment du logiciel de navigation autonome.

## 7. Intégration et validation sur véhicule

### Installation et remise en service — PBI-17

Le projet firmware STM32CubeIDE conserve les sources et la configuration nécessaires à la compilation, ainsi qu'un fichier ELF de référence. Les fichiers intermédiaires de compilation ont été retirés du suivi Git.

Le paquet ROS 2 `low_level` installe le bridge, les messages, les profils et les outils de calibration. Le lancement du véhicule a été adapté au bridge renommé. La documentation décrit la mise à jour sur la Raspberry Pi, la reconstruction des interfaces ROS 2 et la vérification de la télémétrie.

Ce travail facilite la reprise du projet par un autre développeur et la remise en service du véhicule à partir du dépôt.

### Essais et limites observées sur Sorbonne1 — PBI-18

Les essais ont porté sur la cadence de communication UART et ROS 2, les pages de l'écran embarqué, les inversions de marche, le retour au neutre et l'estimation du sens de déplacement.

Les observations distinguent plusieurs conditions d'essai : roues levées, véhicule poussé au sol et déplacement sous propulsion. Deux limites sont notamment identifiées : la confirmation du signe de la vitesse peut être différée et le suivi de consigne reste variable à très basse vitesse.

Ces observations permettent de distinguer les fonctionnalités implémentées des comportements effectivement observés sur le véhicule, sans assimiler les essais à une validation exhaustive de toutes les situations de conduite.

## 8. Bilan des évolutions

| Domaine | Fonctionnalités apportées ou améliorées | PBI associés |
| --- | --- | --- |
| Conduite | Régulation de vitesse dans les deux sens, gestion des inversions et corrections de direction. | PBI-01, PBI-02, PBI-04 |
| Sécurité | Surveillance des consignes, limitation de vitesse et gestion locale des transitions de propulsion. | PBI-02, PBI-03, PBI-04 |
| Capteurs | Vitesse signée, filtrage des impulsions, données inertielles dans le repère véhicule, sonar et indicateurs de validité. | PBI-05, PBI-06, PBI-07, PBI-08 |
| Caractérisation des capteurs | Caractéristiques physiques du sonar et covariances des mesures inertielles centralisées par référence de capteur dans un YAML commun. | PBI-21 |
| Communication | Télémétrie STM32 dix fois plus fréquente et échanges série renforcés. | PBI-10, PBI-11 |
| Intégration ROS 2 | Télémétrie structurée, diagnostic de l'asservissement et adaptation de l'odométrie. | PBI-11, PBI-13 |
| Configuration | Profils véhicules modifiables sans recompilation du firmware. | PBI-12 |
| Mise au point | Outils de calibration, affichage embarqué et téléopération avec retour de vitesse. | PBI-09, PBI-14, PBI-15, PBI-16 |
| Installation et transmission | Installation du système, documentation et résultats des essais sur Sorbonne1. | PBI-17, PBI-18 |

Le travail réalisé étend donc la couche bas-niveau initiale au-delà de la simple transmission des commandes et des mesures. Elle prend désormais en charge davantage de contraintes liées au comportement physique du véhicule, à la sécurité, à la qualité des mesures et à la configuration du matériel, tout en fournissant une interface plus complète aux logiciels de navigation.

## 9. Perspectives d'amélioration (non réalisées)

Le backlog identifie trois fonctionnalités restant à développer :

- **PBI-19 — Freinage actif en marche avant :** ralentir le véhicule lorsque la vitesse demandée diminue, sans enclencher le recul.
- **PBI-20 — Interfaces ROS 2 standards :** ajouter un nœud d'adaptation pour les commandes `/cmd_vel` et les mesures `/imu` et `/range`, afin de faciliter l'intégration avec Nav2 et RViz2.
- **PBI-22 — Calibration du freinage actif :** développer un outil permettant de comparer les réglages de freinage, la décélération et la distance d'arrêt.

Ces éléments ne font pas partie du bilan des fonctionnalités livrées à la révision `94f485f`.

---

**Documentation complémentaire :** [Guide du bridge et des calibrations](../src/low_level/README.md) · [Guide de la téléopération](../src/high_level/README.md)
