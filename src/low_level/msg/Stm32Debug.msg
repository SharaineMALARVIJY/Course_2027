# Numéros définis par EtatEsc dans le firmware.
uint8 ESC_NEUTRE=0
uint8 ESC_AVANT=1
uint8 ESC_FREIN_AVANT=2
uint8 ESC_ARMEMENT_ARRIERE=3
uint8 ESC_ARRIERE=4
uint8 ESC_ATTENTE_AVANT=5
uint8 ESC_ATTENTE_ARRIERE=6
uint8 ESC_ATTENTE_REARMEMENT=7
uint8 ESC_REARMEMENT_AVANT=8

# Même horodatage que l’échantillon publié sur /stm32.
std_msgs/Header header
uint8 etat_esc
# Sortie signée de l'ESC et contribution intégrale, en unités normalisées.
float32 commande
float32 integrale
