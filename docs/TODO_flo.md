# TODO low_level
ordre de priorité décroissant

## nav2

    vérifier que ça marche, et arriver à faire un circuit en boucle.

## Amélioration des calibrations pour préparer la simulation :

- ajouter dans low_level un noeud de validation_direction qui trace un graphique angle réel (imu) en fonction de l'angle demandé, depuis la butée gauche à la butée droite puis dans l'autre sens d'une autre couleur. Trace aussi la diagonale idéale en pointillés noir. L'idée est d'avoir des données utilisables pour avoi

- Faire un graphique de validation pour l'assservissement.


# Done

## stm32 :

- supprimer la sécurité que la vitesse mesurée doit être nulle pour changer le profil, ne garder que celle qui impose l'état au Neutre.


## rviz2/Nav2 :

- ajouter deux noeuds dans low level (un pour nav2 l'autre pour rviz2) qui fait la conversion cmd_twist vers cmd_ackerman pour nav2, et utilise stm32/ pour créer un topic range/ pour rviz2 (base toi sur le fichier covariances_capteur.yaml pour les paramètres de précision/portée). Et autres convertions de topics pour que nav2 et rviz2 marchent. Pour les paramètres maquant, on créera/utilisera les paramètres dans une nouvelle section dans le profil nommée "navigation", notemment pour l'empattement (mesuré à 278mm d'un côté et 261mm de l'autre, prendre la moyenne ?). Les noeuds de calibration utilisent aussi l'empattement, il faudra donc les modifier pour qu'ils utilisent ce paramètre à partir du profil.

- ajouter un launch paramétrable dans low level qui utilise des paramètres dans le profil (section "launch") pour déterminer s'il faut lancer les noeud de retransmission des topics pour nav2 ou rviz2 (si 'rviz2 == true', 'nav2==true'), et les capteurs gérés par la pi (molule caméra de la pi, lidar ou camera realsense), ainsi que les paramètres/modes de ces capteurs (ex: résolution camera, ..)

## troubleshooting

- la direction peut se bloquer : solution allumer le dynamixel **avant** de démarrer le stm32 (problème de handshake), sinon reset le stm32.
Une solution est de renégotier le handshake au démarrage du profil, mais je préfère laisser comme ça.