# Archives ROSConFR 2026

Copie de référence des paquets récupérés sur la voiture. Le fichier
`COLCON_IGNORE` exclut ce dossier de la découverte ROS 2.

- `car_rosconfr/` contient les variantes voiture de la téléop et des algorithmes.
- `race_path_follower/` contient la navigation, ses cartes et ses paramètres.
- `monPaquetCoVAPSYR/` conserve le paquet historique, dont la conduite réactive
  et les lancements caméra. Le pont UART et l’odométrie sont repris dans
  `src/low_level/`.

Les fichiers d’origine, dont les licences présentes, sont conservés.
Les pilotes externes restent dans leurs dépôts respectifs. Le manifeste
`dependencies.repos` suit les branches ROS 2 de RPLIDAR et RealSense. Les
révisions de la copie récupérée sur la Pi y figurent en commentaires.
