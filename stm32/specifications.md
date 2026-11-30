
# specifications générales

## global (changements)
- communication bidirectionnelle sur UART (commandes/configuration - capteurs/boutons) rigoureuse, sans problèmes de corruption de buffers, ni bloquages gênants des threads et optimisation cpu
    commandes : direction et vitesse
    capteurs : la vitesse (si possible signée), l'ultrason (SRF10), l'IMU BNO055 (angles roll, pitch, yaw) et la tension batterie.
    bouttons : 1 et 2
    configuration : paramètres actifs -> paramètres de l'asservissement, offset/limite direction, réglages esc min/max

- stm32 démarre avec la configuration initiale, le python donne à l'initialisation une trame de configuration des paramètres actifs

## stm32

- traitement des boutons dans le python via topic buttons/ (actuellement ne fait rien, juste envoie sur le topic sur changement d'état)
- réglage global à ajouter : nom du véhicule
- sécurité déconnexion : le python envoie périodiquement des commandes, si stm32 ne les reçoit pas alors met à 0 la vitesse et direction (centre)
- fait une vrai machine à état pour l'asservissement, avec changement de sens (délai marche avant/arrière) réactif (dépend de la vitesse mesurée : passage à 0 avec petit délais)
- tente de signer la vitesse mesurée (combine accéléromètre et passages à 0) de façon fiable

## python
- topics output : topic de la vitesse /speed, dictionnaire global des capteurs /sensors, des bouttons /buttons, et topics standard /range et /imu
- topics input : /cmd_ackermann ou /cmd_twist => sélection du mode avec un paramètre