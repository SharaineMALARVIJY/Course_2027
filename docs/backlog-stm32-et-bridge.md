# PBI réalisés sur le STM32 et son bridge ROS 2

Ce backlog couvre le travail de la branche `stm32-and-low-level` entre le code de départ (`bdf2873`) et la révision `94f485f`. Chaque PBI décrit un résultat livré et les critères permettant de le vérifier. La [synthèse fonctionnelle](evolutions-fonctionnelles-stm32-et-bridge.md) donne une vue d’ensemble.

## Pilotage et sécurité embarqués

### PBI-01 · Asservir la vitesse en marche avant et arrière

**En tant que** pilote, **je veux** que le STM32 asservisse la vitesse dans les deux sens, **afin de** suivre la consigne avec des réglages adaptés à chaque sens de marche.

**Critères d’acceptation**

- La boucle PI utilise des gains et des bornes d’intégrale propres à chaque sens, ainsi qu’une anticipation réglable.
- L’intégrale cesse de croître vers la saturation et se réinitialise lors des transitions de l’ESC, au neutre et à l’application d’un profil.

### PBI-02 · Gérer le freinage et les inversions de marche

**En tant que** pilote, **je veux** que le STM32 séquence les changements de sens du variateur, **afin de** maîtriser l’arrêt et la reprise de traction.

**Critères d’acceptation**

- Une demande de recul maintenue pendant la marche avant déclenche un freinage jusqu’à l’arrêt confirmé, puis un passage au neutre pour armer le recul.
- Une demande de marche avant pendant le recul attend l’arrêt avant d’engager la traction avant.
- Un retour au neutre après le recul déclenche le réarmement de l’avant une fois la fourche au repos.

### PBI-03 · Mettre le véhicule en sécurité en cas de perte des consignes

**En tant que** pilote, **je veux** que le STM32 réagisse à l’interruption des commandes, **afin de** limiter les effets d’une déconnexion du bridge ou d’un arrêt de la téléopération.

**Critères d’acceptation**

- Le délai du watchdog est défini par le profil et seules les consignes valides le réarment.
- À expiration, le STM32 annule la consigne de traction, recentre la direction et engage le retour au neutre selon l’état de l’ESC.

### PBI-04 · Appliquer les limites de conduite propres au véhicule

**En tant que** responsable de la calibration, **je veux** définir les limites de vitesse et les réglages de direction par véhicule, **afin de** respecter les limites mécaniques et d’ajuster le roulage dans les deux sens.

**Critères d’acceptation**

- Le STM32 applique des vitesses maximales distinctes en marche avant et arrière.
- Le centre de direction, les offsets avant et arrière et les butées gauche et droite viennent du profil actif. Les offsets acceptent une précision au dixième de degré.

## Capteurs et affichage embarqué

### PBI-05 · Mesurer une vitesse signée et qualifier son signe

**En tant que** développeur ROS 2, **je veux** recevoir une vitesse signée assortie d’un indicateur de confirmation, **afin de** distinguer la marche avant, la marche arrière et les mesures dont le sens reste incertain.

**Critères d’acceptation**

- La fourche optique fournit la valeur absolue de la vitesse. Le STM32 rejette les impulsions dont le niveau bas dure moins de `fourche_filtre_us` (20 µs sur Sorbonne1), afin d’écarter les faux fronts à l’arrêt lorsque le faisceau est à cheval sur le bord d’un trou du disque.
- Si la vitesse fluctue alors que le véhicule est immobile, augmenter progressivement ce seuil et vérifier que les fronts réels restent détectés en roulage. Voir le [réglage du filtre de la fourche](../stm32/README.md#régler-le-filtre-de-la-fourche-optique).
- Le STM32 combine l’IMU et les fronts de la fourche pour confirmer le sens. Si le signe repose sur l’ESC, il est publié avec `speed_sign_confirmed=false`.
- À l’arrêt confirmé, la vitesse publiée vaut zéro et `speed_sign_confirmed=true`.

### PBI-06 · Publier les mesures IMU dans le repère du véhicule

**En tant que** développeur de l’odométrie, **je veux** disposer de l’orientation et des mesures inertielles dans le repère du châssis, **afin de** les exploiter avec les bons axes et identifier une mesure indisponible.

**Critères d’acceptation**

- La télémétrie fournit le quaternion, le cap, la vitesse de rotation autour de l’axe vertical ainsi que les accélérations longitudinale et latérale.
- L’orientation et les accélérations tiennent compte du montage du BNO055. Si l’IMU devient indisponible, les dernières valeurs sont accompagnées de `imu_valid=false`.

### PBI-07 · Activer le sonar selon l’équipement du véhicule

**En tant que** intégrateur, **je veux** activer le SRF10 depuis le profil du véhicule, **afin de** publier une distance sur les voitures équipées.

**Critères d’acceptation**

- L’activation du sonar dépend du profil. Le réglage est désactivé par défaut dans les profils livrés.
- Le bridge expose la distance en mètres et un indicateur `range_valid`, qui devient faux lorsque le sonar est désactivé ou que la mesure est indisponible.

### PBI-08 · Récupérer le bus I²C après un blocage

**En tant que** responsable des essais, **je veux** que le STM32 tente de rétablir le bus I²C, **afin de** retrouver les mesures et l’affichage après un blocage récupérable.

**Critères d’acceptation**

- Lorsqu’un blocage persiste, le firmware tente de libérer le bus et réinitialise le contrôleur I²C.
- Après récupération, il reconfigure l’IMU et l’écran et reprend la mesure du sonar si celui-ci est activé.

### PBI-09 · Consulter l’état du véhicule sur l’écran embarqué

**En tant que** technicien, **je veux** parcourir les données de conduite et de diagnostic avec les boutons de la carte, **afin de** consulter l’état du véhicule sur place.

**Critères d’acceptation**

- BP1 et BP2 parcourent dans les deux sens les six pages Conduite, Capteurs, Asservissement, Gains, ESC / Sécurité et Direction.
- L’écran indique le profil actif, l’état de l’ESC et les mesures indisponibles ou dont le signe reste incertain. La page Gains présente ensemble les paramètres avant et arrière.

## Bridge ROS 2 et profils

### PBI-10 · Fiabiliser les échanges de commandes sur l’UART

**En tant que** développeur ROS 2, **je veux** que le bridge et le STM32 traitent correctement les commandes et les fragments reçus, **afin de** retrouver une liaison exploitable après un redémarrage ou une trame incomplète.

**Critères d’acceptation**

- `bridge_stm32` traduit les messages `AckermannDrive` reçus sur `/cmd_ackermann` en trames UART. Les valeurs hors capacité d’encodage sont écartées.
- Le bridge resynchronise l’émission au démarrage, conserve les fragments reçus et borne les attentes de lecture et d’écriture.
- Le STM32 met les trames complètes en file, valide leur format et limite leur copie à la longueur utile.

### PBI-11 · Passer de 4 à 40 Hz et publier une télémétrie ROS 2 typée

**En tant que** développeur de la navigation du véhicule, **je veux** recevoir une télémétrie structurée et horodatée jusqu’à 40 Hz, **afin de** disposer d’une odométrie plus fréquemment rafraîchie à 2,0 m/s, notamment si Nav2 est utilisé.

À 2,0 m/s, le véhicule parcourt environ **50 cm entre deux émissions à 4 Hz**, contre **5 cm à 40 Hz**. L’intervalle entre deux émissions passe de 250 à 25 ms.

**Critères d’acceptation**

- Le firmware cadence ses émissions UART à 40 Hz, soit dix fois la cadence de départ d’environ 4 Hz. Le bridge publie les échantillons frais sur `/stm32` avec le type `Stm32Telemetry` et une cadence réglable de 20 à 40 Hz.
- Le message rassemble la vitesse, la tension batterie, les mesures IMU et sonar et leurs indicateurs. L’odométrie consomme ce message et suspend l’intégration tant que l’IMU est invalide.

### PBI-12 · Sélectionner, appliquer et restaurer un profil véhicule

**En tant que** intégrateur, **je veux** sélectionner un profil par nom et connaître celui qui a été appliqué, **afin de** retrouver les réglages du véhicule au démarrage et le profil de référence après l’arrêt du bridge.

**Critères d’acceptation**

- Au démarrage, le STM32 utilise son profil embarqué. Le bridge charge le YAML sélectionné, `Sorbonne1` par défaut, puis le transmet après réception de la télémétrie.
- Le STM32 applique le profil en RAM lorsque la vitesse mesurée est nulle et l’ESC au neutre. Le bridge publie le profil acquitté sur `/bridge_stm32/profil_applique`. Les réglages sont modifiables via les paramètres ROS.
- Lors d’un arrêt normal, le bridge envoie le neutre, attend une mesure fraîche confirmant l’immobilité et demande l’application de `default_stm32`.

Voir la [référence des paramètres de profil](../src/low_level/README.md#paramètres-de-profil).

### PBI-13 · Observer la boucle de propulsion pendant les calibrations

**En tant que** responsable des essais, **je veux** observer l’état du variateur et les grandeurs internes de l’asservissement, **afin de** expliquer les écarts et comparer les réglages.

**Critères d’acceptation**

- Le mode `telemetrie_debug` ajoute notamment l’état de l’ESC, la commande normalisée et l’intégrale du PI.
- Le bridge publie ces données sur `/stm32_debug` avec le même horodatage que la télémétrie principale. Le diagnostic est désactivé par défaut.

## Téléopération et calibration

### PBI-14 · Piloter et suivre la vitesse depuis le clavier

**En tant que** pilote d’essai, **je veux** commander le véhicule au clavier et suivre sa vitesse mesurée, **afin de** réaliser des essais manuels reproductibles.

**Critères d’acceptation**

- `teleop` ajuste la vitesse et le braquage, répète la consigne à 20 Hz, inverse le sens demandé et fournit une commande d’arrêt avec freinage en marche avant lorsque les conditions sont réunies.
- Les consignes clavier sont bornées de −4 à +20 m/s et de −30° à +30°. Le STM32 applique ensuite les limites du profil actif.
- L’affichage présente à 1 Hz la consigne, la vitesse mesurée et leur écart. La sortie envoie le neutre.

### PBI-15 · Calibrer la direction sur une piste courte

**En tant que** responsable de la calibration, **je veux** mesurer la dérive en ligne droite dans les deux sens, **afin de** régler séparément les offsets avant et arrière.

**Critères d’acceptation**

- L’outil compare les offsets d’après les mesures de la fourche et du gyroscope, avec un budget de 3,5 m et un pas de raffinement de 0,2° par défaut.
- L’opérateur peut arrêter et repositionner le véhicule, puis reprendre la campagne après immobilisation.
- Les offsets retenus sont sauvegardés dans le YAML après acquittement du STM32. Le profil Sorbonne1 contient les valeurs issues de la campagne.

### PBI-16 · Régler et valider l’asservissement de propulsion

**En tant que** responsable de la calibration, **je veux** comparer les réglages de propulsion sur plusieurs paliers dans les deux sens, **afin de** retenir un compromis mesuré entre suivi de consigne et dépassement.

**Critères d’acceptation**

- Trois outils permettent respectivement de comparer les gains PI, de régler l’anticipation et les bornes d’intégrale, puis de valider le profil actif à réglages fixes.
- Une distance insuffisante déclenche une pause. La campagne reprend après repositionnement et immobilisation. Un pic initial dont le signe reste incertain peut donner lieu à un nouvel essai après arrêt.
- Les réglages retenus à l’issue des étapes de réglage sont écrits dans le YAML après acquittement. Une étape incomplète restaure ses réglages de départ. Le profil Sorbonne1 intègre l’anticipation réglée en essai.

## Intégration et transmission

### PBI-17 · Installer et relancer l’ensemble sur le véhicule

**En tant que** mainteneur, **je veux** retrouver le projet firmware et installer les nœuds, messages et profils ROS 2 depuis le dépôt, **afin de** remettre le système en service sur la Raspberry Pi et la carte STM32.

**Critères d’acceptation**

- Le projet STM32CubeIDE conserve les sources et la configuration de compilation. Les fichiers de compilation intermédiaires sont retirés du suivi Git et un ELF de référence est conservé.
- Le paquet `low_level` installe le bridge, les outils de calibration, les messages et les profils. Le lancement du véhicule utilise le bridge renommé et les outils résolvent le profil depuis le paquet installé.
- Le guide décrit la mise à jour sur la Pi, la reconstruction des interfaces et la vérification de la télémétrie.

### PBI-18 · Transmettre les résultats des essais sur Sorbonne1

**En tant que** responsable de l’encadrement, **je veux** retrouver les conditions et les résultats des essais, **afin de** juger quels comportements ont été observés sur le véhicule.

**Critères d’acceptation**

- Les essais ont couvert les vérifications de cadence UART/ROS, des pages de l’écran, des inversions, du retour au neutre et de l’estimation du signe.
- Les essais distinguent les conditions d’observation, selon que les roues sont levées, que la voiture est poussée au sol ou qu’elle roule sous propulsion. Les limites observées, notamment la confirmation parfois différée du signe et la variabilité du suivi à très basse vitesse, sont indiquées.

[Guide du bridge](../src/low_level/README.md) · [Guide de la téléopération](../src/high_level/README.md)


# A faire

### PBI-19 - Freiner activement lors d'une décélération en marche avant (sans enclencher le recul)
**En tant que** pilote (ou module de navigation), **je veux** que le STM32 actionne le frein dès que la consigne de vitesse positive est inférieure à la vitesse mesurée, **afin de** ralentir ou immobiliser le véhicule sans passer en marche arrière.
**Critères d'acceptation**

-   En marche avant, lorsqu'une consigne positive ou nulle est inférieure à la vitesse mesurée (`0 <= v_consigne < v_mesuree` au-delà d'une bande morte configurable), la machine à états ESC engage le freinage au lieu de couper simplement les gaz (roue libre).
-   Le freinage peut être modulé proportionnellement à l'écart de vitesse (ou à la vitesse) via un paramètre réglable dans le profil véhicule.
-   Dès que la vitesse mesurée rejoint la consigne (ou atteint l'arrêt pour une consigne à `0.0 m/s`), l'ESC repasse en traction normale ou au neutre sans jamais enclencher la marche arrière.
-   Le passage en marche arrière reste uniquement déclenché par une consigne strictement négative (`v_consigne < 0`), conformément au PBI-02.

* * * *

### PBI-20 - Exposer les topics standards ROS 2 (`/cmd_vel`, `/imu`, `/range`) pour Nav2 et RViz2
**En tant que** développeur de la navigation (haut-niveau), **je veux** disposer d'un nœud d'adaptation publiant et souscrivant aux messages standards ROS 2, **afin de** connecter directement RViz2, Nav2 et les outils standards sans modifier le bridge principal.
**Critères d'acceptation**

-   Un nœud dédié convertit les commandes `geometry_msgs/msg/Twist` (ex. `/cmd_vel`) en `AckermannDrive` vers `/cmd_ackermann` (conversion vitesse linéaire / vitesse angulaire ou angle de braquage selon l'empattement du profil).
-   Le nœud retransmet les données de `/stm32` vers les topics standards `sensor_msgs/msg/Imu` (`/imu`) et `sensor_msgs/msg/Range` (`/range`) avec les `frame_id` appropriés.
-   Lorsque `imu_valid` ou `range_valid` est faux, le nœud suspend la publication du topic concerné (ou applique le comportement attendu par Nav2/RViz2).
-   Le nœud est intégré au lancement du paquet `low_level` (activable par paramètre).

* * * *

### PBI-21 - Renseigner les caractéristiques constructeurs et matrices de covariance des capteurs
**En tant que** développeur de la fusion capteurs et de la localisation (EKF / Nav2), **je veux** que les messages capteurs incluent les caractéristiques physiques et les matrices de covariance issues des fiches techniques, **afin de** pondérer correctement les mesures dans les filtres d'estimation d'état.
**Critères d'acceptation**

-   Les paramètres physiques du sonar SRF10 (portée min/max, angle d'ouverture/champ de vision, type de radiation) sont renseignés dans le message `sensor_msgs/msg/Range`.
-   Les matrices de covariance (orientation, vitesse angulaire, accélération linéaire) du BNO055 sont renseignées dans `sensor_msgs/msg/Imu` à partir des données constructeurs (et non laissées à zéro).
-   Les valeurs de covariance et les caractéristiques capteurs sont configurables via les profils YAML véhicules pour faciliter l'ajustement lors des essais.

### PBI-22 - Calibrer le freinage actif en marche avant
**En tant que** responsable de la calibration, **je veux** disposer d'un outil d'essai permettant de tester et d'ajuster l'intensité et la proportionnalité du freinage sur piste, **afin de** trouver un compromis entre distance d'arrêt et stabilité sans bloquer les roues.
**Critères d'acceptation**

-   L'outil exécute des séquences reproductibles (accélération jusqu'à un palier de vitesse puis application d'une consigne de décélération ou d'arrêt) sur une distance bornée avec arrêt de sécurité.
-   L'opérateur peut comparer différents réglages de frein (ex. intensité constante vs proportionnelle à l'écart de vitesse, bande morte) et observer la décélération mesurée ainsi que la distance d'arrêt.
-   Les paramètres retenus (gains/intensité de freinage et seuil de déclenchement) sont enregistrés dans le profil YAML du véhicule après acquittement du STM32.