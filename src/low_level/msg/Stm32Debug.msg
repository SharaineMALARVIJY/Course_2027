# Numéros définis par EtatEsc dans le firmware pwm3.
uint8 ESC_INITIALISATION=0
uint8 ESC_DESARMEMENT=1
uint8 ESC_NEUTRE=2
uint8 ESC_AVANT=3
uint8 ESC_FREIN_AVANT=4
uint8 ESC_ARMEMENT_ARRIERE=5
uint8 ESC_ARRIERE=6
uint8 ESC_FREIN_ARRIERE=7

# Même horodatage que l’échantillon publié sur /stm32.
std_msgs/Header header
uint8 etat_esc
# Sortie signée de l'ESC et contribution intégrale, en unités normalisées.
float32 commande
float32 integrale
# Instantané du cycle TIM6. Utiliser pwm_us pour les impulsions hors PI.
float32 sortie_pi
float32 cible_m_s
float32 vitesse_pi_m_s
uint16 pwm_us
bool frein_memorise
bool arret_confirme
bool repos_fourche
bool commande_active
uint16 frein_ms
uint16 neutre_ms
