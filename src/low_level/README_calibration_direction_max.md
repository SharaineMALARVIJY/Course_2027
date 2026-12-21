# Calibrer le braquage maximal avec `calibration_direction_max`

Le [nœud ROS 2](low_level/calibration_direction1.py) recherche séparément les limites gauche et droite. Pour chaque position du servo, la voiture avance, s’arrête puis recule au même braquage. **Une seule pression sur Entrée lance toute la série.** Le nœud demande un repositionnement si le véhicule s’écarte trop du point de départ.

| Résultat dans le profil | Signification | Sorbonne1 avant calibration |
|---|---|---:|
| `direction_gauche_deg` | Position du servo à gauche | +28° |
| `direction_droite_deg` | Position du servo à droite | −21° |
| `angle_max_gauche_deg` | Braquage équivalent du véhicule à gauche | +25,0° |
| `angle_max_droite_deg` | Braquage équivalent du véhicule à droite | −25,0° |

Ces valeurs viennent du [profil Sorbonne1](config/sorbonne1.yaml). Les angles véhicule initiaux sont provisoires. Les offsets de ligne droite se [calibrent séparément](README.md#calibrer-les-offsets-de-direction), après les butées.

## Avant de lancer la voiture

- Installer les versions compatibles du [firmware STM32](../../stm32/README.md#compiler-et-flasher) et du [paquet low_level](README.md#installer-sur-la-raspberry-pi). Les essais automatiques ont été simulés. Le comportement sur la voiture reste à valider.
- Mesurer la distance entre les axes avant et arrière. **0,257 m est la valeur du simulateur.** Remplacer cette valeur dans la commande si nécessaire.
- Vérifier les limites servo admissibles sur la voiture. Le profil temporaire peut dépasser les butées enregistrées. Les limites de ±30° sont des plafonds logiciels. L’IMU ne mesure ni la position du servo ni son effort mécanique.
- Marquer au sol la position et l’orientation de départ. Dégager l’espace devant, derrière et sur les côtés. Le budget de 1,2 m par trajet inclut une réserve pour l’arrêt. La voiture suit des arcs et ne détecte pas les obstacles.
- Arrêter la téléopération et tout autre éditeur de `/cmd_ackermann`. Garder la voiture sous surveillance et le terminal accessible.

## Lancement sur la Raspberry Pi

Dans chaque terminal, charger l’environnement du workspace utilisé pour le build. Les exemples supposent `~/ros2_ws` et ROS 2 Jazzy.

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

### Terminal 1 — bridge

Démarrer un seul bridge et le laisser tourner pendant toute la procédure.

```bash
ros2 run low_level bridge_stm32.py --ros-args -p profil:=Sorbonne1
```

### Terminal 2 — contrôles et calibration

```bash
ros2 topic info /cmd_ackermann
ros2 topic echo --once --qos-durability transient_local /bridge_stm32/profil_applique
ros2 topic echo --once /stm32
```

Avant de lancer le nœud, vérifier que le nombre d’éditeurs Ackermann est nul, que le profil acquitté est Sorbonne1 et que la voiture est immobile. Les champs attendus sont `speed_m_s: 0.0`, `speed_sign_confirmed: true` et `imu_valid: true`.

```bash
ros2 run low_level calibration_direction1.py --ros-args \
  -p profil:=Sorbonne1 \
  -p limite_gauche_deg:=30 -p limite_droite_deg:=-30 \
  -p marge_depart_deg:=3
```

Par défaut, le nœud écrit dans le YAML installé, en suivant les liens symboliques. Si l’installation contient une copie, ajouter à la commande `-p fichier_profil:="$HOME/ros2_ws/src/low_level/config/sorbonne1.yaml"` en adaptant le chemin au dépôt. Le nom du fichier doit correspondre au profil. Après modification d’une copie source, reconstruire le paquet avant de relancer le bridge.

## Piloter la série

| Action | Effet |
|---|---|
| **Entrée** à l’arrêt | Lance la série ou la reprend depuis une nouvelle origine. |
| **Entrée** pendant la série | Demande une pause. Attendre la confirmation de l’immobilité et la restauration du profil avant de toucher la voiture. |
| **q** après les deux côtés | Applique les quatre résultats ensemble puis écrit le YAML après acquittement. Pendant un trajet, cette touche demande une pause. |
| **Ctrl+C** avant validation | Annule sans enregistrer. Laisser le bridge actif pendant la restauration. |

Sans clavier interactif, appeler le service voulu depuis un autre terminal. Les trois commandes correspondent à des moments distincts de l’essai.

```bash
# Lancer ou reprendre
ros2 service call /calibration_direction_max/armer std_srvs/srv/Trigger '{}'
# Demander une pause
ros2 service call /calibration_direction_max/arreter std_srvs/srv/Trigger '{}'
# Valider après les deux balayages
ros2 service call /calibration_direction_max/enregistrer std_srvs/srv/Trigger '{}'
```

### Lire les mesures

1. **Préparation.** Le nœud attend l’acquittement du profil temporaire. Le centre et les offsets valent zéro, et les angles maximaux correspondent aux limites servo. Une consigne de +25° via `/cmd_ackermann` commande donc +25° servo. Le profil reste actif entre les trajets et lors du changement de côté.
2. **Aller.** Le servo revient au centre pendant 0,35 s au début de chaque côté ou après reprise. Le nœud commande le braquage choisi à vitesse nulle, laisse 0,30 s de stabilisation puis mesure le biais gyroscopique pendant 2 s avant le départ. Il maintient le braquage entre aller et retour et passe directement au pas suivant du même côté. Les pauses et la fin restaurent le profil initial. Le nœud écarte les premiers 0,12 m puis intègre la rotation et la distance sur au moins 0,35 m. Il estime le braquage avec `atan(empattement × rotation / distance)`, en supposant un roulement sans glissement.
3. **Retour.** Après immobilisation et nouvelle mesure du biais, la voiture recule. La cible tient compte de la distance aller jusqu’à l’arrêt, du décalage longitudinal résiduel et de la roue libre mesurée au retour précédent. Le journal affiche les angles AV et AR, puis la position estimée x, y et le cap. **Seul l’angle AV détermine la calibration.** Un diagnostic AR indisponible peut simplement indiquer une distance utile trop courte.
4. **Recherche de la limite.** Le balayage commence à gauche puis passe à droite. Avec les valeurs initiales de Sorbonne1, les départs sont +25° et −18° servo. Le nœud progresse par pas de 1°. Si le gain de braquage devient inférieur ou égal au seuil, il répète la même position. Si les deux mesures au même pas diffèrent de 0,6° ou moins (`tolerance_mesures_deg`), leur moyenne sert au calcul du gain. Sinon, le nœud réalise un troisième aller-retour à la même position et prend la médiane si au moins deux valeurs respectent cette tolérance. Le gain reste comparé à `seuil_plateau_deg` (0,3°). Un gain supérieur au seuil fait poursuivre le balayage dans les limites autorisées. Un plateau confirmé fait retenir le pas précédent. Une baisse supérieure au seuil ou trois mesures sans paire cohérente imposent de reprendre uniquement le côté en cours. Les résultats terminés restent en mémoire tant que le nœud reste ouvert. Si les premières mesures sont déjà sur un plateau, il revient vers le centre pour en chercher le début.
5. **Fin.** Le profil initial est restauré avant validation. Examiner les deux couples position et angle. Si le journal signale une limite de sécurité atteinte sans plateau, la valeur retenue est la dernière position testée et confirmée. La butée mécanique reste inconnue.

### Pause et repositionnement

La pose est estimée à partir de la fourche et du gyroscope, relativement à la dernière mise en place. Elle peut dériver en cas de glissement. Si la dérive au retour dépasse un seuil, la série se suspend automatiquement.

1. Attendre l’arrêt confirmé et le message `Profil initial restauré`.
2. Replacer la voiture sur le repère au sol, dans l’orientation initiale.
3. Appuyer sur **Entrée**. Le nœud réapplique le profil temporaire, redéfinit l’origine et repart en avant. Une paire interrompue est répétée. Une paire complète ayant déclenché la pause pour dérive est conservée.

## Réglages utiles

L’empattement est lu dans `navigation.empattement_m` du YAML du profil.
Pour Sorbonne1, la valeur est 0,257 m.

Passer les paramètres au lancement avec `-p nom:=valeur`. Respecter les types entiers ou décimaux indiqués.

| Paramètre | Défaut | Rôle |
|---|---:|---|
| `vitesse` | 0.4 | Vitesse en valeur absolue, de 0,4 à 0,6 m/s. Une vitesse élevée peut exiger un budget de distance supérieur. |
| `limite_gauche_deg` / `limite_droite_deg` | 30 / −30 | Limites servo entières, gauche positive et droite négative. |
| `marge_depart_deg` | 3 | Retrait initial en degrés servo entiers, au moins 1. Augmenter si les butées du profil sont incertaines. |
| `seuil_plateau_deg` | 0.3 | Gain de braquage véhicule par pas servo, strictement entre 0 et 1°. |
| `tolerance_mesures_deg` | 0.6 | Écart maximal inclus entre deux mesures AV au même pas, en degrés. Valeur positive et finie. |
| `derive_max_m` | 0.15 | Distance à l’origine provoquant une pause après un retour. |
| `derive_cap_deg` | 10.0 | Écart de cap provoquant une pause après un retour. |
| `cap_max_deg` | 110.0 | Écart de cap maximal pendant le mouvement. |
| `distance_max_m` / `duree_max_s` | 1.2 / 5.0 | Budget de distance et durée maximale de commande par trajet. |
| `fraicheur_s` | 0.20 | Âge maximal de la télémétrie utilisée pour piloter. |

## Vérifier l’enregistrement ou récupérer après un problème

Après **q**, attendre le message `Calibration enregistrée dans …`. Vérifier le chemin affiché et les quatre valeurs du profil actif.

```bash
ros2 param get /bridge_stm32 profil_temporaire
ros2 topic echo --once --qos-durability transient_local /bridge_stm32/profil_applique
```

| Situation | Conduite à tenir |
|---|---|
| Départ refusé | Vérifier le nom du profil, l’immobilité confirmée, la télémétrie IMU et l’absence d’autre éditeur Ackermann. |
| Plateau incohérent | Vérifier la mécanique et l’adhérence. Après restauration, Entrée recommence le côté en cours. Un côté terminé reste en mémoire tant que le nœud reste ouvert. |
| Nœud disparu ou éditeur concurrent | Le bridge demande 0 m/s et 0° et réessaie de restaurer le profil. Vérifier que `profil_temporaire` vaut `false` et que les réglages attendus sont acquittés. |
| Bridge ou liaison série perdus | La restauration ne peut plus être confirmée. Rétablir la connexion, relancer le bridge si nécessaire et vérifier le profil avant de rouler. |
| Profil actif mais écriture YAML refusée | Les réglages en RAM peuvent différer du fichier. Vérifier les droits, le chemin et toute modification concurrente du YAML avant de redémarrer. |

Enfin, relancer [la calibration des offsets avant et arrière](README.md#calibrer-les-offsets-de-direction) et vérifier la ligne droite dans les deux sens.
