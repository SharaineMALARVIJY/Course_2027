# Variateur STM32 — huit états et PI signé

**Version pwm3 du 18 décembre 2026.** [Module de propulsion](CoVAPSy_UART_asservissement_vitesse_imu/Core/Src/esc.c) · [Paramètres et états](CoVAPSy_UART_asservissement_vitesse_imu/Core/Inc/esc.h) · [Traces des essais roues en l’air](tests/mesures/banc-mae8-2026-12-18.zip). Le firmware est flashé et vérifié sur la NUCLEO-G431KB. Huit essais courts au sol ont été réalisés à faible vitesse. La chaîne ROS 2 a également été testée à faible vitesse. La mesure indépendante des distances d’arrêt reste à faire.

## Diagramme

```mermaid
flowchart TD
    E0["0 · Initialisation"]
    E1["1 · Désarmement"]
    E2["2 · Neutre"]
    E3["3 · Marche avant"]
    E4["4 · Frein avant"]
    E5["5 · Armement arrière"]
    E6["6 · Marche arrière"]
    E7["7 · Frein arrière"]
    E0 -->|"≥ 1 s et A"| E1
    E1 -->|"≥ 40 ms et A"| E2
    E2 -->|"A et C > 0"| E3
    E2 -->|"A et C < 0 et F"| E5
    E2 -->|"A et C < 0 et non F"| E4
    E3 -->|"A et C = 0"| E2
    E3 -->|"C < 0 ou u < 0"| E4
    E4 -->|"A et (C = 0 ou recul préparé demandé)"| E2
    E4 -->|"C > 0 et u > 0"| E3
    E5 -->|"A et C ≥ 0"| E1
    E5 -->|"A et C < 0 et T ≥ 200 ms"| E6
    E6 -->|"A et C = 0"| E1
    E6 -->|"C ≥ 0 sinon"| E7
    E7 -->|"A et F"| E1
    E7 -->|"A et non F"| E2
    classDef setup fill:#eee5ff,stroke:#7952a3,color:#302040
    classDef drive fill:#daf5e6,stroke:#268653,color:#123c33
    classDef brake fill:#ffe4cc,stroke:#c46a24,color:#61310f
    class E0,E1,E5 setup
    class E3,E6 drive
    class E4,E7 brake
```

## Décisions par cycle de 20 ms

**C** est la consigne signée. **A** est vrai au troisième cycle sans front, la mesure du PI étant déjà mise à zéro au deuxième. **P** indique le repos optique après 220 ms sans front ou si aucun front n’a été reçu depuis le démarrage. P sert à la télémétrie. **F** mémorise une préparation du recul depuis la dernière traction avant ou le dernier désarmement. Un PWM neutre conserve F.

Lire les transitions par priorité. Appliquer la première condition vraie, au maximum une fois par cycle, puis commander le PWM du nouvel état. Sinon conserver l’état.

| État | Action | Transitions par priorité |
|---|---|---|
| 0 · Initialisation | Neutre dès le premier PWM valide, pendant le démarrage de l’IMU. | ≥ 1 s et A → **1** |
| 1 · Désarmement | Min AV pendant deux cycles, puis neutre même si A manque. Effacer F à la fin de l’impulsion. | ≥ 40 ms et A → **2** |
| 2 · Neutre | Neutre, PI réinitialisé. Conserver F et attendre A pour repartir. | A et C > 0 → **3**<br>A et C < 0 et F → **5**<br>A et C < 0 et non F → **4** |
| 3 · Marche avant | Traction positive ou neutre. Effacer F uniquement si une traction est commandée. | A et C = 0 → **2**<br>C < 0 ou u < 0 → **4** |
| 4 · Frein avant | Frein proportionnel ou roue libre. Mémoriser F sur PWM effectif. Un recul préparé demandé signifie C < 0, F vrai et au moins 20 ms de frein. | A et (C = 0 ou recul préparé demandé) → **2**<br>C > 0 et u > 0 → **3** |
| 5 · Armement arrière | PWM neutre. T repart de zéro à chaque perte de A. | A et C ≥ 0 → **1**<br>A et C < 0 et T ≥ 200 ms → **6** |
| 6 · Marche arrière | C négative et u positif donnent de la roue libre sans changer d’état. Conserver F. | A et C = 0 → **1**<br>C ≥ 0 sinon → **7** |
| 7 · Frein arrière | Poussée avant si autorisée, puis roue libre. Une poussée effective efface F. Attendre A même si C change. | A et F → **1**<br>A et non F → **2** |

## PI et signification des seuils

Le PI emploie la magnitude de la fourche avec un signe positif en 3 et 4, négatif en 6 et 7. Le signe télémétrique estimé avec l’IMU reste indépendant. Une inversion physique imprévue ne sera donc pas détectée par la régulation. Après changement de traction, attendre deux fronts pour exploiter la nouvelle période.

La sortie **u** comprend le terme proportionnel sur C − v, l’intégrale et l’anticipation signée. Les gains sont ceux du sens engagé. Le PI conserve son historique lors d’une correction de même sens. Une demande d’arrêt ou d’inversion annule l’intégrale résiduelle. L’intégration est bloquée vers la saturation et peut reprendre pour en sortir.

- **3 et 6.** Borner u à [0, 1] en avant et [−1, 0] en arrière. Interpoler entre les deux seuils de traction du sens engagé. Zéro donne 1480 µs.
- **4.** Calculer `1480 + 480 × k × min(u, 0)` sans écrêtage préalable de u, borner à max AR et arrondir en µs. Une valeur supérieure au seuil de préparation donne le neutre. Exception pour une demande de recul sans F, où la première impulsion atteint au moins l’effort du seuil, même avec u nul. Dès que le PWM est inférieur ou égal au seuil, mémoriser F. Après une coupure au neutre avec F vrai, interdire une seconde impulsion négative en 4. Elle pourrait être interprétée comme du recul.
- **7.** Appliquer la loi de traction avant avec `clip(k × u, 0, 1)`. Passer en roue libre pour le reste de l’état dès que la magnitude tombe sous 0,20 m/s ou que C redevient négative. À l’arrêt, passer par 1 seulement si F est encore vrai. Une nouvelle demande de recul après poussée avant repasse donc par 2 → 4 → 2 → 5 → 6.

Le seuil de préparation évite la zone incertaine 1430–1431 µs. Il ne garantit pas une décélération sensible. Avec k = 1 et le seuil par défaut, une correction de −0,05 en 4 donne le neutre pour un arrêt. Pour une inversion elle commande 1425 µs si le recul reste à préparer. Avec u = −1,6 et k = 0,5, le frein commande 1096 µs.

## Profil UART

Recompiler le paquet `low_level` avec `Stm32Debug` et déployer le bridge avec le firmware. Le bloc `pwm3,min_av,max_av,min_ar,max_ar,seuil_armement_ar` remplace `pwm2`. Les anciennes trames sont refusées. La clé `frein` conserve sa place dans le profil et sa résolution de 10⁻⁶.

| Réglage | Défaut | Validation |
|---|---:|---|
| `pwm_min_av_us`, `pwm_max_av_us` | 1545, 1850 | 1480 < min AV < max AV ≤ 2000 |
| `pwm_min_ar_us`, `pwm_max_ar_us` | 1370, 1065 | 1000 ≤ max AR < min AR |
| `pwm_seuil_armement_ar_us` | 1425 | min AR ≤ seuil ≤ 1429 |
| `frein` (k) | 1,0 | 0,000001 à 5 inclus |

## Profil par défaut et direction

Le bloc actif `#defaultsorbonne` reprend le profil embarqué. Les anciens blocs, dont voitureemile, sont commentés. DIR_MILIEU = 0°, DIR_GAUCHE = 30° et DIR_DROITE = −30° initialisent directement les trois positions du profil. DIR_OFFSET_AV_DDEG = −25 et DIR_OFFSET_AR_DDEG = −81 fixent les corrections de démarrage en dixièmes de degré. Les angles véhicule angle_max_gauche_deg et angle_max_droite_deg démarrent à +25° et −25°. La conversion interpole entre les deux butées et le centre mécanique à l’angle −offset. Les quatre seuils de traction et le seuil de préparation sont transmis dans le bloc UART `pwm3`. La limite max AR s’applique aussi au frein avant.

Le [profil par défaut](../src/low_level/config/default_stm32.yaml) utilise +30° et −30°, tandis que [sorbonne1.yaml](../src/low_level/config/sorbonne1.yaml) utilise +28° et −21°, avec les mêmes offsets. Le renommage du bloc ESC ne doit pas modifier implicitement la direction.

## Perte de commande et compatibilité

Comme dans [TIM6](main.c#L1676), le watchdog expiré impose **C = 0**. La machine suit exactement les transitions d’un arrêt demandé, y compris le freinage actif et le désarmement éventuel. Après 0 ou 1, utiliser la consigne courante sans rejouer une commande périmée.

La suppression des plafonds de profil de +4 et −2 m/s ne supprime pas les limites d’encodage UART. Avec cinq chiffres et un décalage de 4000 mm/s, la plage représentable reste de −4,000 à +95,999 m/s. Rejeter les valeurs non représentables. Le marqueur pwm3 est obligatoire pour éviter d’interpréter un ancien frein négatif ou une vitesse comme un seuil PWM.

Références — [PI et transitions](CoVAPSy_UART_asservissement_vitesse_imu/Core/Src/esc.c), [estimation du sens](CoVAPSy_UART_asservissement_vitesse_imu/Core/Src/main.c#L509), [direction](CoVAPSy_UART_asservissement_vitesse_imu/Core/Src/main.c#L1631), [encodage du profil](../src/low_level/low_level/bridge_stm32.py#L137).

## TODO

### Validation des profils et de la direction

Au 17 décembre 2026, compilation ARM et simulations locales réussies, dont 12 allers-retours synthétiques. Les résultats ROS 2 du 18 décembre figurent plus bas. Conserver pour chaque essai le profil, la version du firmware, les mesures et le résultat. Les valeurs de frein fixe et les anciens identifiants concernent uniquement la référence du 17 décembre.

#### Intégration STM32 et ROS 2

- [x] Recompiler le firmware et le paquet `low_level`, exécuter `python3 ../src/low_level/test/test_braquage.py` depuis `stm32/`, vérifier que ROS 2 trouve les deux exécutables de calibration. Flasher et déployer le bridge ensemble.
- [x] Sorbonne1 acquitté sur `/bridge_stm32/profil_applique`, refus en mouvement, profil réappliqué après redémarrage du bridge et retour à default_stm32 acquitté à sa fermeture.
- [x] Service ROS à l’arrêt. Rejet par le bridge du seuil de préparation à 1430 et 1369 µs et du maximum arrière à 1371 µs. Profil actif inchangé.
- [ ] Vérifier les valeurs embarquées après démarrage à froid.
- [ ] Sur banc, vérifier le neutre à 1480 µs, la plage avant 1545–1850 µs, la plage arrière 1370–1065 µs, la saturation du frein à 1065 µs (ancienne référence fixe à 1000 µs) et le réarmement de 40 ms au minimum avant. Modifier le maximum arrière seul et contrôler que l’avant ne change pas.
- [x] Sur hôte, vérifier le décodage de +5 et −3 m/s sans les anciens plafonds, les limites du champ UART, le rejet des trames périmées, les huit identifiants ESC et le watchdog. Les inversions réelles figurent dans les traces de priorité 2.

#### Direction et calibrations sur véhicule

- [ ] Mesurer l’empattement réel avant de remplacer la valeur de simulation de 0,257 m. Vérifier les limites servo autorisées sans forcer la mécanique. Consulter la [procédure ROS](../src/low_level/README.md#calibrer-les-angles-maximaux-de-direction).
- [ ] Tester sur banc les angles véhicule gauche et droit indépendants, la résolution de 0,1°, les offsets avant et arrière (−2,5° et −8,1° initiaux), les deux butées fixes et le recentrage sur watchdog. Vérifier que seules les commandes ordinaires de direction sont utilisées.
- [ ] Vérifier que le profil temporaire est acquitté une seule fois avant le premier départ, reste actif entre les trajets et est restauré après les deux côtés. Vérifier que la propulsion conserve ses réglages et que le YAML est intact avant validation.
- [ ] En zone dégagée, vérifier les départs +25° et −18° pour le profil Sorbonne1 initial, les pas de 1°, la confirmation sans pas supplémentaire et le retour vers le centre si le plateau est déjà atteint. Distinguer une limite de sécurité atteinte d’une butée mesurée.
- [ ] Vérifier l’arrêt avant chaque inversion, le même braquage à l’aller et au retour, la distance de roue libre et les angles mesurés face à une référence indépendante. Seule la mesure avant détermine les résultats.
- [ ] Valider les seuils de suspension au retour (0,15 m ou 10°) et le cap maximal en mouvement (110°). Tester la pause manuelle, le repositionnement et la remise à zéro de la pose. Une paire interrompue est répétée, une paire terminée avec dérive est conservée.
- [x] Perte de télémétrie en calibration, disparition brutale du nœud de calibration maximale et coupure du bridge. Voir les conditions des essais de priorité 1.
- [ ] Simuler IMU invalide, Ctrl+C, éditeur concurrent et acquittement perdu. Vérifier arrêt, restauration du profil et absence d’écriture YAML.
- [ ] Valider avec `q` les quatre valeurs mesurées, contrôler le fichier source et le rechargement après redémarrage. Relancer ensuite `calibration_direction.py` pour les offsets et vérifier la ligne droite dans les deux sens.

## Validation de la version à huit états

### Vérifications locales du 18 décembre

Depuis `stm32/`, avec un compilateur C et PyYAML pour le test UART.

```sh
core=CoVAPSy_UART_asservissement_vitesse_imu/Core
cc -std=c11 -Wall -Wextra -Werror -I"$core/Inc" tests/test_esc.c "$core/Src/esc.c" -lm -o /tmp/test_esc
/tmp/test_esc
python3 tests/test_tim6.py
python3 tests/test_uart_esc.py
python3 ../src/low_level/test/test_braquage.py
```

- [x] Compilation et édition de liens Cortex-M4 avec GCC ARM 14.3.
- [x] 15 transitions du module C, temporisations, reprise après un front, PWM et conservation de F. Simulation TIM6 avec watchdog dans les huit états, distinction A et P.
- [x] Encodage et décodage locaux des deux profils, rejet de trames invalides, télémétrie normale et debug. Huit tests de braquage réussis. Ces essais n’exécutent pas ROS 2.

### Banc du 18 décembre 2026 — pwm3

Douze traces UART à 40 Hz, roues en l’air. Profil Sorbonne1 avec diagnostic actif et watchdog de 250 ms. Le champ `c` représente la consigne effective du STM32 en mm/s, `tx_mm_s` la consigne de la phase de test. Les bits 0 à 3 de `flags` codent F, A, P et la validité de la commande. Les PWM proviennent du registre de commande. Une trame peut manquer un état de 20 ms. Le signe de rotation n’est pas mesuré indépendamment.

| Traces | Résultat |
|---|---|
| base, avant, inversion | Départs et arrêts dans les deux sens, réduction de consigne, reprise avant et inversions complètes observés. |
| reprise1, reprise2 | Deux reprises réussies après une poussée positive en 7 et une demande de recul avant A. Arrêt, préparation à 1425 µs et 200 ms au neutre avant la reprise. |
| ralenti, roue | C reste négative. Aucun passage en 7. Pour provoquer u positif, le second essai utilise temporairement Kp AR = 0,1 et Ti AR = 10 s. Le PWM reste alors à 1480 µs en 6 puis la traction reprend. |
| lent | En 7 à faible vitesse, aucune poussée. F reste vrai et le désarmement 1 est observé. |
| securite | Annulation de 5 et expiration du watchdog en avant et en arrière, retour au neutre. |
| seuil, gain, memoire | Seuil temporaire de 1410 µs observé. À k = 5, arrêt depuis +0,65 m/s avec un PWM observé à 1400 µs. F conservé au neutre, reprise via 5 sans deuxième frein. |

Rejet sur carte de pwm2, du seuil 1430 et de k = 5,000001. Restauration du profil embarqué (k = 1, seuil 1425 µs), 25 trames de diagnostic en état 2 à 1480 µs, vitesse nulle. Diagnostic désactivé à la fin. L’ELF flashé a pour empreinte SHA-256 `64dfc41cd636ad1c83ab6d5f7b8f3196bb038ad2fcd9e230f3be619d5037360d`.

### Essais au sol du 18 décembre 2026

Cinq départs au repos, direction demandée à zéro, profil de démarrage avec k = 1 et seuil de 1425 µs. Télémétrie détaillée et watchdog temporaire de 150 ms, profil restauré après chaque essai. [Traces UART](tests/mesures/sol-mae8-2026-12-18.zip).

| Consigne (m/s) | Durée demandée, préparation incluse (ms) | Vitesse estimée au retour de C à zéro (m/s) | Premier A (ms) | Premier P (ms) |
|---:|---:|---:|---:|---:|
| +0,25 | 450 | +0,114 | 100 | 250 |
| −0,25 | 700 | −0,071 | 73 | 201 |
| −0,35 | 850 | −0,109 | 100 | 226 |
| +0,30 | 520 | +0,189 | 100 | 377 |
| −0,40 | 1000 | −0,163 | 75 | 252 |

Délais depuis la première trame avec C revenu à zéro, résolution typique 25 ms. Le délai de P part dans le firmware du dernier front. Les cinq essais se terminent en état 2 avec vitesse nulle et P. PWM neutre observé en 4 et 7 à la demande d’arrêt. Les trois reculs passent par 1 après 7 (1545 µs).

À +0,30 et −0,40 m/s, A retombe en état 2 avant P. En recul, le désarmement a déjà eu lieu. Le même phénomène en avant sans désarmement empêche d’attribuer ces fronts à la seule impulsion. A ne garantit pas l’immobilité mécanique. Le filtre valide le front descendant au montant suivant. A dépend du cycle de validation, P de l’heure du descendant. Une impulsion longue peut donc rapprocher la perte de A et l’apparition de P.

**Trois essais complémentaires au sol, mêmes paramètres.** Les trois se terminent en 2 avec A, P et une vitesse nulle. Les états mentionnés sont ceux échantillonnés sur UART. Une étape de 20 ms peut manquer.

- `solr4` — Recul demandé à −0,40 m/s pendant 1,14 s puis arrêt. En 7, PWM de 1548 µs à −0,210 m/s puis neutre à −0,199 m/s (vitesse PI). F effacé, retour en 2 sans passage observé en 1. A retombe ensuite brièvement malgré l’absence de désarmement.
- `solinv1` — +0,25 puis −0,25 m/s. Séquence 3 → 4 (1425 µs) → 2 → 5 → 6. Environ 201 ms entre les premières trames en 5 et en 6. P présent à la première trame en 6. Vitesse estimée négative ensuite.
- `solret1` — −0,25 puis +0,25 m/s. À −0,049 m/s en 7, PWM neutre, puis 1 à 1545 µs et 3 à 1561 µs. A présent et P absent à la première trame en 3. Vitesse estimée positive ensuite.

Ces traces vérifient les commandes à faible vitesse. Elles ne mesurent ni le sens physique indépendamment de la fourche et de l’IMU, ni le couple de freinage.

### ROS 2 Jazzy sur la voiture — 18 décembre 2026

Paquets `low_level` et `high_level` compilés sur la Pi. 10 tests colcon sans erreur. Téléopération, bridge, diagnostic et odométrie vérifiés au repos et sur quatre trajets courts à ±0,25 et ±0,30 m/s avec watchdog temporaire de 150 ms. Le signe IMU n’a pas été confirmé sur ces quatre trajets.

#### Robustesse de priorité 1

Commit `fe64d0e`, profil Sorbonne1 avec diagnostic actif, k = 1, seuil 1425 µs et watchdog nominal **500 ms**. Les délais ci-dessous sont ceux observés sur ces essais, avec une télémétrie à environ 40 Hz.

- [x] **Refus en mouvement.** Cible −0,300 m/s après correction de l’arrondi float32. En état 6 à −0,062 m/s, le STM32 a refusé le changement du filtre de fourche de 20 à 21 µs avec la réponse `mouvement`.
- [x] **Perte de commandes.** Pendant le même recul, la cible est revenue à zéro au premier diagnostic inactif, 550 ms après le dernier diagnostic observé avant suspension des publications. Retour en 2 avec A et P. Ce délai inclut l’échantillonnage et ne mesure pas la latence UART. [Trace ROS](tests/mesures/ros-refus-profil-2026-12-18.csv).
- [x] **Coupure brutale du bridge.** SIGKILL en 3 à +0,034 m/s pour une cible de +0,25 m/s. [Lecture UART directe](tests/mesures/ros-coupure-bridge-2026-12-18.csv) après la coupure, état 4 et cible nulle à 527 ms, état 2 à 627 ms. Repos optique confirmé puis redémarrage du bridge avec le même profil.
- [x] **Perte de télémétrie.** Le relais ROS a coupé uniquement les mesures envoyées à `calibration_direction` au début du passage à +0,40 m/s, limité à 380 ms. Consigne nulle après 199 ms, retour au neutre, passage écarté et YAML intact. La liaison série est restée active.
- [x] **Interruption de calibration.** SIGKILL de `calibration_direction_max` à l’arrêt après acquittement du profil temporaire. Sur la répétition chronométrée, disparition de l’éditeur détectée à 19,980 s, profil initial identique acquitté à 20,016 s sans redémarrage du bridge. YAML intact.

**Avant de reprendre la conduite après une interruption**, attendre la confirmation du profil initial. Le délai de découverte DDS varie. Le watchdog moteur ne dépend pas de cette détection.

### Priorité 2 — dynamique sur piste courte

[Huit traces ROS](tests/mesures/ros-dynamique-mae.zip) avec Sorbonne1, frein = 1, watchdog temporaire de 150 ms et diagnostic à environ 40 Hz. La vitesse provient de la fourche. Les distances sont estimées par intégration, sans référence externe. Les états de 20 ms peuvent manquer dans les trames.

| CSV | Essai | Observation |
|---|---|---|
| 01–03 | Réduction rapide, arrêt et reprise avant | Sens avant confirmé sur une partie des mesures. Dans 02, A retombe brièvement en 2 avant P, PWM maintenu à 1480 µs. |
| 04 | Deux allers-retours avec repos entre les sens | Les quatre trajets se terminent en 2 avec A et P. Sens non confirmé sur le dernier recul. |
| 05 | Deux séries directes +0,28 → −0,30 → +0,28 m/s | Quatre changements de sens commandés, traction dans chaque sens, passage par 7 puis 1 en sortie de recul. |
| 06 | Annulations et reprises | Annuler en 5 donne 5 → 1 → 2. Interrompre la demande négative après 40 ms en avant donne 3 → 4 → 3. Reprise du recul après 7 → 1 → 2 et nouvelle préparation. |
| 07 | Recul puis consigne positive de 85 ms et nouvelle demande de recul | Poussée de 1556 µs en 7, puis 7 → 2 → 4 → 2 → 5 → 6. Le recul est préparé de nouveau. |
| 08 | Consigne de 1 m/s, arrêt à 0,764 m/s | PWM neutre en 4. Environ 0,70 m au total, dont 0,26 m après la première trame en 4. |

**Simulation sur hôte.** Les tests C donnent 1480, 1480 et 1408 µs aux vitesses initiales de 1, 2 et 3 m/s pour une demande d’arrêt. La saturation arrière suit le maximum configuré sans modifier la butée avant. Avec des fronts continus au démarrage, TIM6 retarde le désarmement. Un front pendant l’impulsion ne prolonge pas ses 40 ms.

**Limite de détection.** En simulation, la perte des fronts remet la mesure PI à zéro au deuxième cycle et peut augmenter la traction. A puis P deviennent vrais malgré la consigne positive. Le watchdog coupe à expiration si les commandes cessent. Une fourche en panne avec publication continue reste indétectable par ces seuls indicateurs. Ne pas interpréter A ou P comme une garantie indépendante d’immobilité.

### Arrêts sur piste de 3,5 m

Sorbonne1, frein = 1, watchdog d’essai de 150 ms, sans modification du firmware. La distance après coupure est l’intégrale de la valeur absolue de la vitesse télémétrique à partir de la première trame à cible nulle. A et P sont mesurés depuis cette même trame. Les temps sont arrondis au centième de seconde.

| Trace | Consigne avant coupure | Pic signé | Vitesse à la première cible nulle | Distance après coupure | Premier A / P |
|---|---:|---:|---:|---:|---:|
| [Avant](tests/mesures/arret-avant-35m.csv) | +1,18 m/s | +1,001 m/s | +0,984 m/s | 0,42 m | 0,90 / 1,00 s |
| [Recul](tests/mesures/arret-recul-35m.csv) | −0,55 m/s | −0,450 m/s | −0,424 m/s | 0,10 m | 0,47 / 0,60 s |

En avant, passage 3 → 4 → 2 au neutre à 1480 µs dès la demande d’arrêt. En recul, passage 6 → 7 → 2 avec une poussée de 1551 à 1552 µs suivie de roue libre. En 7, une mesure PI transitoire à zéro a déclenché la roue libre. La mesure est remontée à −0,408 m/s sans nouvelle poussée, conformément au verrouillage de la coupure. Le signe télémétrique est confirmé à la coupure dans les deux cas. Un premier passage avant a été interrompu par le script qui comparait deux échantillons décalés. Le contrôle a ensuite utilisé uniquement le diagnostic TIM6 pour détecter les pertes de fronts.

Sur hôte, 9 261 scénarios combinent trois consignes possibles et sept durées pour chacune des trois phases, puis une demande d’arrêt. Le test vérifie les bornes PWM, les conditions d’entrée en recul, les coupures de frein et le retour au neutre. Il couvre aussi le débordement de l’horloge HAL. Les vitesses injectées ne modélisent pas la mécanique.

### Arrêts sur piste de 4,5 m

Sorbonne1, frein = 1 et watchdog temporaire de 150 ms. La voiture a été replacée au départ entre les passages. Distances estimées par intégration de la vitesse de fourche. Les délais A et P partent de la première trame à consigne nulle.

| Consigne | Vitesse à la coupure | Trajet total | Après coupure | Premier A / P | Variation de cap IMU |
|---|---:|---:|---:|---:|---:|
| [2,00 m/s](tests/mesures/arret-avant-178.csv) | 1,782 m/s | 2,79 m | 1,08 m | 1,33 / 1,45 s | +2,99° |
| [2,48 m/s](tests/mesures/arret-avant-205.csv) | 2,051 m/s | 3,16 m | 1,36 m | 1,50 / 1,62 s | +6,94° |

Les deux passages se terminent en état 2 avec A et P vrais. Toutes les trames après coupure indiquent 1480 µs. Ces essais caractérisent la roue libre. Le frein électrique avant en charge reste à vérifier.

**Dépassement du seuil de cap au second passage.** Le contrôle du script a interrompu le suivi normal environ 0,975 s après la demande d’arrêt, en état 4 à 0,584 m/s. Le traitement de fin d’essai a maintenu la consigne nulle et enregistré le retour au repos. Vérifier la trajectoire et la direction avant un essai plus rapide. La garde de 1,62 m du script était un seuil de déclenchement sur estimation échantillonnée, et non une borne physique. Le trajet estimé avant la première trame à cible nulle a atteint 1,79 m.

### Validation restante

- [ ] Contrôler au besoin à l’oscilloscope les durées physiques, y compris au démarrage avant télémétrie.
- [ ] Mesurer la distance d’arrêt et vérifier le mouvement réel lors des inversions avec une référence externe, notamment autour de 7 → 1 et de la perte de A. La coupure PWM à 0,20 m/s a été observée sur un essai.
- [x] Simuler les fronts manquants et la rotation pendant le démarrage dans `tests/test_tim6.py`.
- [ ] Évaluer la détection de panne de fourche sur banc sécurisé avant les essais rapides.
- [x] Mesurer par la fourche un arrêt autour de 1 m/s en avant et un freinage actif en recul.
- [x] Observer le retour au neutre après une demande d’arrêt à 2,05 m/s. Dépassement du seuil de cap documenté ci-dessus.
- [ ] Vérifier la dérive de cap, puis mesurer l’arrêt à 3 m/s sur une piste plus longue après contrôle de la fourche. Les sorties PWM simulées ne déterminent pas les distances réelles.

## Historique des mesures avant la version à huit états

Les sections suivantes décrivent la version à neuf états et les programmes temporaires de caractérisation. Les références à l’état 8 et aux retours directs vers 6 ne s’appliquent qu’à ces essais.

### Résultats sur NUCLEO-G431KB, roues en l’air, 18 décembre

Flash vérifié par ST-LINK. Essais UART directs à 115200 bauds, profil Sorbonne1 avec watchdog de 250 ms, diagnostic à 40 Hz, k = 1. [Traces CSV et réglages](tests/mesures/essais-esc-2026-12-18.zip). Le PWM indiqué est la commande du timer. La fourche mesure la magnitude, sans référence indépendante du sens sur ce banc.

| Séquence | Observation |
|---|---|
| 6 → 7 → 6 | Trois échecs. Après 1552 à 1556 µs en 7, retour en 6 à 1348–1353 µs avec une magnitude PI encore comprise entre 0,417 et 0,642 m/s. Les roues s’arrêtent et restent immobiles sous demande de recul. L’un des essais conserve C négative avec Kp AR = 0,1 et Ti AR = 10 s. |
| 6 → 7 → 8 → 6 | Un échec après poussée positive et bref neutre. |
| 6 → 8 → 6 sans poussée positive | Une reprise réussie à faible vitesse. La réduction puis la reprise de vitesse en restant en 6 fonctionne aussi. |
| Inversions complètes | 3 → 4 → 2 → 5 → 6 et 6 → 7 → 8 → 1 → 2 → 3 observées avec reprise de rotation. La préparation à 1370 µs sur deux cycles a fonctionné. Pas de comparaison à 20 ms. |
| Arrêts | Annulation de 5, arrêt volontaire, expiration du watchdog en avant et en arrière, retour au neutre observés. Rejet de pwm1 et de seuils incohérents. Profil de démarrage restauré. |

**Conclusion.** Ne plus supposer que le recul reste disponible après une poussée positive. La version à neuf états contenait ces retours directs. Si C reste négative, ralentir en roue libre sans poussée positive. Si une poussée a déjà été émise, terminer le désarmement puis refaire la préparation du recul avant toute reprise. Le mécanisme interne de l’ESC reste inconnu.

### Durée des impulsions et désarmement après recul — 18 décembre 2026

[21 traces de banc](tests/mesures/impulsions-esc-2026-12-18.zip). Essais roues en l’air sur la même carte avec un programme temporaire, puis restauration vérifiée du firmware à neuf états. Le programme écrit le PWM par périodes de TIM6 de 20 ms. La durée désigne le nombre de périodes commandées, sans mesure à l’oscilloscope. La fourche compte les fronts indépendamment du signe.

| Impulsion testée | Témoin sans impulsion | 20 ms | 40 ms |
|---|---|---|---|
| 1370 µs à l’arrêt ou pendant la marche avant | 0/2 départs à la première demande négative | 4/4 départs | 2/2 départs |
| 1545 µs pendant le recul ou après son arrêt | 2/2 reprises à la première demande négative | 0/4 reprises, puis 4/4 après réarmement | 0/2 reprises, puis 2/2 après réarmement |

Dans cette série, attendre au moins 200 ms au neutre et le repos optique après l’impulsion. La première demande à 1346 µs dure 400 ms. La renouveler après 600 ms de neutre. Un essai supplémentaire à 1555 µs pendant 20 ms en recul donne également zéro front à la première demande puis une reprise à la seconde.

**Séquence complète sans état 1 supplémentaire.** Depuis le recul, appliquer 1545 µs pendant 20 ms (deux essais) ou 40 ms (un essai), ou 1555 µs pendant 20 ms (un essai). Revenir au neutre jusqu’à A, puis appliquer 1370 µs pendant 20 ms, 1480 µs pendant 200 ms et 1346 µs pendant 400 ms. Aucun front entre la préparation et la demande de recul, puis 32 à 36 fronts sur les quatre essais, décélération comprise.

**Interprétation pour la prochaine machine.** Un seul cycle suffit aux amplitudes testées. Après une poussée effective en 7, on peut rejoindre 2 dès A sans repasser par 1. Pour repartir en arrière, repasser par 4 et 5. Conserver 1 si aucune poussée effective n’a eu lieu. Voir le balayage ci-dessous. Ces essais ne mesurent ni le seuil électrique exact ni le comportement en charge.

### Seuil de préparation du recul — 18 décembre 2026

[Tableau des 68 essais](tests/mesures/seuil-recul-2026-12-18.csv) et [traces UART](tests/mesures/seuil-recul-2026-12-18.zip). Sur ce variateur, roues en l’air, la transition se situe à **1430–1431 µs**. À 1429 µs et en dessous, toutes les amplitudes testées ont préparé le recul. À partir de 1432 µs, aucune amplitude testée ne l’a préparé.

| PWM commandé | 20 ms à l’arrêt | 20 ms en marche avant | 40 et 80 ms réunis | Total |
|---|---:|---:|---:|---:|
| 1425 µs | 1/1 | 1/1 | — | 2/2 |
| 1428 µs | 2/2 | 2/2 | — | 4/4 |
| 1429 µs | 5/5 | 4/4 | — | 9/9 |
| 1430 µs | 5/6 | 4/4 | 4/4 | 13/14 |
| 1431 µs | 1/5 | 2/3 | 1/4 | 4/12 |
| 1432 µs | 0/2 | 0/3 | 0/4 | 0/9 |

**Protocole.** Établir le mode avant, puis appliquer le PWM testé à l’arrêt (N) ou après une traction avant (V). Attendre au moins 200 ms au neutre et le repos optique. Demander 1346 µs pendant 400 ms, attendre 600 ms au neutre et renouveler la demande. Une rotation dès la première demande indique une préparation. À chaque essai, la première demande a produit soit zéro front, soit plus de 15 fronts. La seconde a toujours entraîné les roues. Les fronts incluent la décélération. Les largeurs sont les valeurs programmées dans TIM1. La fourche mesure la rotation sans confirmer indépendamment le sens.

**Conséquence proposée.** Éviter les sorties à 1430 et 1431 µs, où une même commande peut laisser le mode du variateur incertain. Pour une préparation volontaire, viser au plus 1425 µs sur un cycle ou garder 1370 µs. Une impulsion plus faible déjà envoyée dans la zone incertaine ne doit pas être répétée aveuglément après le neutre. Ce test ne détermine pas le début du couple de freinage ni la marge en charge. Le firmware à neuf états a été restauré sans modification.

### Freinage avant comparé à la roue libre — 18 décembre 2026

[Tableau des 135 essais](tests/mesures/deceleration-esc-2026-12-18.csv) et [traces de la fourche et calculs](tests/mesures/deceleration-esc-2026-12-18.zip). Sur banc roues en l’air, l’effet supplémentaire devient reproductible vers **1340 µs**. À 1320 µs, il apparaît sur les neuf essais. Il s’agit d’un seuil de détection dans ces conditions. Le début exact du couple de freinage et le comportement en charge restent inconnus.

Le STM32 a demandé 1564 µs pendant 600 ms, puis le PWM testé ou le neutre de 1480 µs. Les 43 témoins ont donné une décélération moyenne de 6,25 m/s². Pour chaque essai, la référence locale est la moyenne des deux témoins qui l’encadrent. Un écart positif signifie que les roues ralentissent davantage. Les vitesses sont des équivalents linéaires calculés à partir de la rotation, sans déplacement de la voiture.

| PWM (µs) | Vitesse initiale moyenne (m/s) | Décélération supplémentaire sur 80 ms (m/s²) | Essais au-dessus du témoin local |
|---:|---:|---:|---:|
| 1400 | 0,958 | +0,03 | 4/6 |
| 1380 | 0,973 | +0,05 | 4/6 |
| 1370 | 0,959 | +0,19 | 11/14 |
| 1360 | 0,979 | +0,22 | 5/7 |
| 1350 | 0,973 | +0,24 | 5/9 |
| 1340 | 0,989 | +0,36 | 9/10 |
| 1330 | 1,002 | +0,50 | 5/5 |
| 1320 | 0,989 | +0,59 | 9/9 |
| 1300 | 0,968 | +0,79 | 5/5 |

**Mesure.** Le temps zéro correspond au début estimé de la première période PWM après mise à jour du registre préchargé. Les intervalles de fourche représentent 4,9375 mm chacun. Interpolation linéaire de la position entre les fronts horodatés. Vitesse initiale sur les 35 ms précédentes et vitesse à 80 ms sur la fenêtre 70–90 ms. Décélération = (v0 − v80) / 0,080. Les séries a et b prolongent la commande au-delà de 80 ms, les séries suivantes la limitent à quatre périodes. Une série a été interrompue entre deux essais faute de trames de repos suffisantes, puis reprise après contrôle.

Les compteurs de fronts permettent de conserver le déplacement même quand certains horodatages manquent dans les trames UART. En excluant chaque comparaison où un horodatage manque dans la fenêtre de mesure du test ou des deux témoins, il reste 50 comparaisons sur 92. L’écart moyen reste de +0,34 m/s² à 1340 µs et de +0,52 m/s² à 1320 µs.

**Conséquence.** Conserver la distinction entre la préparation du recul (F) et l’efficacité mécanique du frein. Avec la pente actuelle, 1340 µs correspond à k × u ≈ −0,292 hors plancher. Aucune modification des gains calibrés, du coefficient k ou du firmware permanent. Vérifier la réponse en charge avant de retenir un réglage de freinage.
