#ifndef PROPULSION_ESC_H
#define PROPULSION_ESC_H

#include <stdint.h>

#define PROFIL_NOM_MAX 16
#define ESC_PERIODE_MS 20U
#define ESC_FREIN_MIN_MS ESC_PERIODE_MS
#define ESC_NEUTRE_ARMEMENT_MS 200U
#define ESC_DESARMEMENT_MS 40U
#define ESC_INITIALISATION_MS 1000U
// 1430 et 1431 µs sont ambigus sur le variateur testé.
#define ESC_SEUIL_ARMEMENT_MAX_US 1429
#define ESC_ROUE_LIBRE_M_S 0.20f  // À mesurer sur banc.

typedef struct {
	char nom[PROFIL_NOM_MAX + 1];
	float kp_avant, kp_arriere;
	float ti_avant, ti_arriere;
	float anticipation_max, anticipation_facteur;
	float integrale_max_avant, integrale_max_arriere;
	int32_t pwm_min_av_us, pwm_max_av_us;
	int32_t pwm_min_ar_us, pwm_max_ar_us;
	int32_t pwm_seuil_armement_ar_us;
	float frein;
	int32_t centre;
	int32_t angle_max_gauche_ddeg, angle_max_droite_ddeg;
	int32_t offset_avant_ddeg;
	int32_t offset_arriere_ddeg;
	int32_t gauche;
	int32_t droite;
	uint32_t watchdog_ms;
	int32_t fourche_filtre_us;
	uint8_t sonar_actif;
	uint8_t telemetrie_debug;
} Profil;

typedef enum {
    ESC_INITIALISATION = 0, ESC_DESARMEMENT, ESC_NEUTRE, ESC_AVANT,
    ESC_FREIN_AVANT, ESC_ARMEMENT_ARRIERE, ESC_ARRIERE,
    ESC_FREIN_ARRIERE
} EtatEsc;

typedef struct {
    EtatEsc etat;
    uint32_t debut_ms;
    uint16_t frein_ms, neutre_ms, desarmement_ms, pwm_us;
    uint8_t frein_memorise, coupure_arriere, arret_precedent;
    float integrale, erreur_precedente, u, q, vitesse, cible;
} Esc;

// Appeler à chaque période TIM6. La magnitude provient de la fourche.
void esc_cycle(Esc *e, const Profil *p, int neutre, uint32_t maintenant,
               float cible, float magnitude, uint8_t arret);

#endif
