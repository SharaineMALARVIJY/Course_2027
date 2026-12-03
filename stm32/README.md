# Firmware STM32

La NUCLEO-G431KB pilote le variateur (ESC) et le servo HerkuleX, lit
les capteurs et échange les consignes, profils et mesures avec la
Raspberry Pi. Le point d’entrée est
[`Core/Src/main.c`](CoVAPSy_UART_asservissement_vitesse_imu/Core/Src/main.c).

## Compiler et flasher

1. Sur le Mac, ouvre STM32CubeIDE et importe le dossier
   [CoVAPSy_UART_asservissement_vitesse_imu](CoVAPSy_UART_asservissement_vitesse_imu)
   via **File → Import → General → Existing Projects into Workspace**.
   Garde le projet à son emplacement dans le dépôt. La configuration
   CubeIDE et le script d’édition de liens sont versionnés avec les sources.
2. Sélectionne **Release** via **Project → Build Configurations → Set Active**,
   puis lance **Project → Build Project**. Récupère l’ELF généré par cette
   compilation dans `Release/`, généralement nommé
   `CoVAPSy_UART_asservissement_vitesse_v14.elf`.
3. Branche le port USB du ST-LINK intégré à la Nucleo sur le Mac. Coupe
   l’alimentation du variateur pendant le flash. Dans STM32CubeProgrammer,
   sélectionne **ST-LINK**, **SWD** et le mode **Under Reset**, puis connecte
   la carte. Sélectionne l’ELF généré, active la vérification, lance la
   programmation et redémarre la carte.

Après le redémarrage, la page **Conduite** affiche `--Startup 2026--`.
Brancher ensuite la Pi, [démarrer le bridge](../src/low_level/README.md#démarrer-et-vérifier)
et vérifier que `ros2 topic hz /stm32` indique environ 40 Hz.

## Utiliser l’écran et les boutons

BP1 et BP2 parcourent les pages dans les deux sens. Le **troisième
bouton, jaune**, redémarre le STM32 et recharge le profil embarqué.

| Page | Contenu |
| --- | --- |
| Conduite | Profil, vitesse mesurée, consigne, batterie et état ESC. |
| Capteurs | Cadence des émissions UART, sonar, cap Yaw, vitesse de rotation Gz et accélération longitudinale Ax. |
| Asservissement | État ESC, commande normalisée, PWM en µs, écart de vitesse, intégrale et borne. |
| Gains | Kp et Ti en colonnes AV et AR, maximum et facteur d’anticipation. |
| ESC / Sécurité | Watchdog, commande de frein, durée minimale du freinage et seuil du filtre de la fourche. |
| Direction | Offsets avant et arrière, butées gauche et droite. |

La cadence affichée se met à jour chaque seconde à partir des émissions
UART. Le `x` à côté de la vitesse signale un signe non confirmé. Les
marques du sonar et de l’IMU signalent des mesures invalides. Si le
sonar est désactivé, sa ligne affiche `disabled`. Hors
traction, la page **Asservissement** indique `PI inactif`.

## Organisation du code

| Partie | Rôle |
| --- | --- |
| TIM1 | Génère le signal PWM pour le variateur. La direction HerkuleX utilise sa propre liaison série. |
| TIM2 | Horodate les fronts de la fourche optique pour mesurer la vitesse. |
| TIM6 | Exécute la régulation de propulsion toutes les 20 ms, la machine à états de l’ESC et le watchdog. |
| USART2 | Reçoit les trames de commande et de profil à 115200 bauds, 8N1, et transmet la télémétrie par interruption. |
| Boucle principale | Traite les trames reçues, lit les capteurs, émet la télémétrie à 40 Hz et rafraîchit l’écran. |

Le STM32 démarre avec un profil embarqué. Il applique un profil envoyé
par le bridge si le véhicule est immobile et le variateur au neutre.
La carte acquitte le nouveau réglage, conservé en RAM. Si les commandes
valides s’interrompent, le watchdog annule la traction et recentre la
direction. Le [tableau des paramètres de profil](../src/low_level/README.md#paramètres-de-profil)
donne le rôle, les unités, les valeurs Sorbonne1 et les plages acceptées
pour chaque réglage.

### Propulsion et direction

La boucle PI régule la magnitude de la vitesse avec des gains et
des bornes d’intégrale propres à chaque sens. Une anticipation commune,
proportionnelle à la consigne et plafonnée par le profil, complète le PI.
Le firmware limite l’accumulation de l’intégrale en saturation et la
réinitialise lors des transitions de l’ESC, au neutre et à l’application
d’un profil. La direction applique l’offset du sens demandé et les
butées du profil.

| Situation | Comportement du variateur |
| --- | --- |
| Demande de recul depuis l’avant ou le neutre | Freine jusqu’à l’arrêt confirmé, puis attend 200 ms au neutre pour armer le recul. Un nouveau front pendant cette attente relance la séquence d’armement après immobilisation. |
| Demande d’avance depuis le recul | Reste au neutre le temps de confirmer l’arrêt avant d’engager l’avant. |
| Consigne nulle en marche avant, ESC prêt pour l’avant | Coupe la traction et laisse la voiture en roue libre. |
| Consigne nulle après le recul | Attend le repos de la fourche, puis réarme l’avant par une brève impulsion. |

### Périphériques I²C

L’IMU, le sonar et l’écran partagent le bus. Si le bus ou le contrôleur
reste bloqué 25 ms, le STM32 tente de libérer les lignes avec jusqu’à
neuf impulsions d’horloge, puis réinitialise le contrôleur. Après
récupération, il reconfigure l’IMU et l’écran et reprend les mesures
du sonar si celui-ci est activé.

## Conversion des mesures

Le STM32 envoie une ligne UART toutes les 25 ms. La trame normale contient
les champs suivants, sous forme d’entiers séparés par des virgules.

```text
t,vitesse_mm_s,batterie_mv,qx_q14,qy_q14,qz_q14,qw_q14,gyro_z_brut,ax_brut,ay_brut,imu_valide,distance_mm,distance_valide,signe_vitesse_confirme
```

Le bridge publie les grandeurs converties sur `/stm32`. Les mesures
peuvent être conservées d’une trame à l’autre, notamment quand un capteur
est plus lent que la télémétrie ou devient indisponible.

### Tension de la batterie

L’entrée de mesure reçoit une fraction de la tension batterie via un pont
diviseur. L’ADC2, canal 17, lit cette entrée sur 12 bits (`0` à `4095`).
Le firmware lance une mesure toutes les 200 ms et conserve la dernière
valeur si la lecture échoue.

- **Conversion utilisée par le firmware** — `batterie_mv = (uint32_t)(ADC_brut * 2.53)`. Le coefficient vaut **2,53 mV de tension batterie par point ADC**. Le cast tronque la partie fractionnaire.
- **Exemple** — À pleine échelle (`ADC_brut = 4095`), la formule donne `10360` mV, soit **10,360 V** après troncature. Le bridge publie directement `battery_mv` en millivolts. Pour obtenir des volts, diviser cette valeur par 1000.
- **Décomposition du facteur** — `Vref / 4095` convertit un point ADC en volts à l’entrée. Le rapport `(R_haut + R_bas) / R_bas` remonte de la tension à l’entrée à celle de la batterie. Le facteur `1000` convertit les volts en millivolts. Le code actuel fixe directement le produit à `2.53` et ne documente pas les valeurs qui ont servi à le déterminer.

### Vitesse à la fourche optique

Un tour de l’axe de transmission représente 79 mm et fournit 16 intervalles
entre fronts, soit **4,9375 mm par intervalle**. TIM2 horodate les fronts
valides en microsecondes. Le firmware moyenne les derniers intervalles
jusqu’à couvrir 10 ms ou 16 mesures, selon la première limite atteinte.

- **Facteur précalculé** — `DISTANCE_FRONT_MM_US = (79 / 16) × 1 000 000 = 4 937 500`. Le rapport `79 / 16` donne les millimètres parcourus entre deux fronts. Le facteur `1 000 000` permet d’obtenir des mm/s en divisant par une période exprimée en microsecondes.
- **Magnitude** — `vitesse_mm_s = 4 937 500 / période_moyenne_us`, avant troncature en mm/s. Par exemple, une période moyenne de 2 500 µs correspond à 1 975 mm/s, soit 1,975 m/s.
- **Basse vitesse** — Quand la moyenne ne fournit plus de vitesse mais qu’une paire de fronts reste exploitable, le diviseur devient le maximum entre son intervalle et le temps écoulé depuis le dernier front. La télémétrie retient une vitesse nulle après 220 ms sans front valide.
- **Signe et publication** — Le firmware utilise le sens estimé à partir de l’IMU et de la fourche, avec repli sur le dernier sens de traction de l’ESC. Le champ `signe_vitesse_confirme` qualifie le résultat. Le bridge calcule `speed_m_s = vitesse_mm_s / 1000`.

### Régler le filtre de la fourche optique

Si **la vitesse mesurée fluctue alors que la voiture est immobile**,
augmenter progressivement `fourche_filtre_us`. Ce paramètre fixe la
durée minimale pendant laquelle le signal doit rester à l’état bas.
Lorsque le faisceau de la fourche est à cheval sur le bord d’un trou
du disque, le signal peut basculer brièvement alors que la voiture
est immobile. Le STM32 rejette ces impulsions trop courtes pour
qu’elles ne soient comptées ni dans la mesure de vitesse ni dans la
détection d’arrêt. Les impulsions observées à l’arrêt duraient
3 à 7 µs. Le profil Sorbonne1 utilise un seuil de 20 µs.

À l’arrêt, variateur au neutre et avec le bridge actif, essayer par
exemple un seuil de 25 µs et observer la vitesse dans un autre terminal :

```sh
ros2 param set /bridge_stm32 fourche_filtre_us 25
ros2 topic echo /stm32 --field speed_m_s
```

Le STM32 doit acquitter le réglage. S’il refuse parce qu’il détecte
encore du mouvement, réessayer pendant un retour à zéro. Vérifier
que la mesure reste à **0 m/s à l’arrêt**, puis que la vitesse reste
cohérente en roulage, y compris à la vitesse maximale utilisée. Un
seuil trop élevé peut écarter de vrais fronts. La plage acceptée est
de 1 à 100 µs. Reporter la valeur retenue dans le
[YAML du profil actif](../src/low_level/README.md#choisir-et-régler-un-profil)
pour la conserver au prochain démarrage.

### IMU BNO055 et sonar SRF10

Le BNO055 fournit des mots signés de 16 bits, octet faible en premier.
Le STM32 aligne les mesures sur le repère du châssis de Sorbonne1.

| Mesure | Conversion sur le STM32 | Conversion dans le bridge |
| --- | --- | --- |
| Orientation | Les composantes brutes `w, x, y, z` sont en Q14, soit une unité pour `2^14` points. La rotation de montage produit `qx = k × (x + y)`, `qy = k × (y − x)`, `qz = k × (w + z)` et `qw = k × (w − z)`, avec `k = 11585 / 16384 ≈ 1/√2` et un arrondi entier. | Le bridge divise chaque composante par la norme du quaternion reçu. Il calcule ensuite le cap en degrés avec `atan2(2 × (qw × qz + qx × qy), 1 − 2 × (qy² + qz²)) × 180 / π` sur le quaternion normalisé. |
| Vitesse angulaire Z | Le firmware transmet le mot brut du gyroscope, à raison de 16 points par degré/s. Le montage conserve l’axe Z. | `yaw_rate_rad_s = gyro_z_brut × π / (16 × 180)`. |
| Accélérations linéaires X et Y | `ax_brut = Y_capteur` et `ay_brut = −X_capteur`, en points. L’axe X pointe vers l’avant et Y vers la gauche. | Chaque valeur brute est divisée par 100 pour obtenir des m/s². |
| Distance SRF10 | La commande `0x51` demande une mesure en cm. Le STM32 lit deux octets, poids fort en premier, puis calcule `distance_mm = ((octet_fort << 8) + octet_faible) × 10`. | `range_m = distance_mm / 1000`. |

Le champ `imu_valide` indique si les mesures IMU sont disponibles. La
distance est valide lorsque le sonar est activé, que la lecture a réussi et
que la mesure est comprise entre 1 et 1128 cm. Le bridge expose ces
indicateurs sous les noms `imu_valid` et `range_valid`.

Le facteur gyro `π / (16 × 180)` combine la division par 16 pour
obtenir des degrés/s et la multiplication par `π / 180` pour passer en
radians/s. Pour son écran, le STM32 ajoute un facteur 1000 afin de
travailler en milliradians/s avant formatage. Il convertit de même le
cap de radians en millièmes de degré avec `1000 × 180 / π`.
Pour la rotation du quaternion, les composantes d’une rotation de 90°
autour de Z utilisent le demi-angle de 45°. Son sinus et son cosinus
valent tous deux `1/√2`. La constante `11585` est l’arrondi de
`2^14 / √2`, ce qui permet d’effectuer la multiplication en entiers Q14.

### Facteurs de l’ancien décodeur SPI

Ces constantes s’appliquent aux champs bruts du protocole de
[`oldstm32.py`](https://github.com/SharaineMALARVIJY/Course_2027/blob/bdf287350a75a3d1e5fc204536b9a825ef9e6536/stm32/oldstm32.py).

| Facteur précalculé | Décomposition |
| --- | --- |
| `VBAT_FACTOR = 8 × (3.3 / 4095) × (1560 / 560)` | `8 = 2^3` compense le décalage de trois bits supposé dans le champ SPI. `3.3 / 4095` convertit le code ADC 12 bits reconstitué en volts à l’entrée. `1560 / 560 = (1000 + 560) / 560` inverse le pont diviseur de l’ancien HAT. Le produit donne environ 0,01796 V par point du champ SPI. |
| `YAW_FACTOR = −2π / 5760` | Le BNO055 code le cap à 16 points par degré, soit `16 × 360 = 5760` points par tour. Un tour vaut `2π` radians. Le signe négatif adapte le cap à la convention utilisée par l’ancien nœud ROS. |
| `YAW_RATE_FACTOR = −2 × YAW_FACTOR` | La valeur est positive, soit `2 × π / (16 × 180)` rad/s par point du champ SPI. Le facteur 2 correspond à un décalage d’un bit supposé dans l’ancien encodage du gyro. |
| `0.002` pour la vitesse | L’ancien décodeur combine une conversion des mm/s en m/s (`0.001`) avec un facteur 2 lié au décalage d’un bit indiqué dans le code. |
| `0.01` pour le sonar et l’accélération | Le sonar passe des cm aux m. Pour l’accélération, un point vaut un centième de m/s². |

## Capteurs infrarouges historiques

Les capteurs infrarouges gauche et droit ont été retirés des nouvelles
voitures. Leur acquisition et leur publication restent à intégrer si un
véhicule en a de nouveau besoin. L’extrait ci-dessous provient de
[l’ancien décodeur SPI](https://github.com/SharaineMALARVIJY/Course_2027/blob/bdf287350a75a3d1e5fc204536b9a825ef9e6536/stm32/oldstm32.py). Il prend des mesures déjà exprimées
en millivolts et produit des distances en mètres. Les deux appels publiaient
respectivement sur `/range/ir_left` et `/range/ir_right`, avec une portée
maximale configurée à 0,30 m.

**Ce code n’a pas été testé.** Les coefficients de la courbe sont
expérimentaux. Le traitement du bruit se limite à une suggestion non testée
de seuil à **5 mV**. À ce seuil ou en dessous, le code renvoie la portée
maximale. Pour réintroduire les capteurs, il faudra vérifier la conversion
ADC vers millivolts, la courbe tension-distance et le seuil sur le matériel,
puis ajouter les champs correspondants au protocole UART.

```python
ir_l_v = raw_ir_l * 0.001
ir_left = (15.38/ir_l_v - 0.42)/100.0 if ir_l_v > 0.005 else self.ir_max_range
ir_left = min(max(ir_left, 0.0), self.ir_max_range)

ir_r_v = raw_ir_r * 0.001
ir_right = (15.38/ir_r_v - 0.42)/100.0 if ir_r_v > 0.005 else self.ir_max_range
ir_right = min(max(ir_right, 0.0), self.ir_max_range)

self.publish_range(self.pub_ir_left, self.range_msg_left, ir_left, timestamp)
self.publish_range(self.pub_ir_right, self.range_msg_right, ir_right, timestamp)
```
