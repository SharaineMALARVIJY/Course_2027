#include "esc.h"
#include <math.h>

static float borner(float x, float min, float max)
{
    return fminf(max, fmaxf(min, x));
}

static int reguler(EtatEsc etat)
{
    return etat == ESC_AVANT || etat == ESC_FREIN_AVANT ||
           etat == ESC_ARRIERE || etat == ESC_FREIN_ARRIERE;
}

// Le sens engagé signe la magnitude, y compris pendant le freinage opposé.
static float calculer_pi(Esc *e, const Profil *p, int arriere, int neutre)
{
    float kp = arriere ? p->kp_arriere : p->kp_avant;
    float ti = arriere ? p->ti_arriere : p->ti_avant;
    float borne = arriere ? p->integrale_max_arriere : p->integrale_max_avant;
    float erreur = e->cible - e->vitesse;
    float anticipation = borner(p->anticipation_facteur * e->cible,
                                -p->anticipation_max, p->anticipation_max);
    float base = kp * erreur + anticipation;
    // Un arrêt ou une inversion doit pouvoir freiner dès le premier cycle.
    if (arriere ? e->cible >= 0 : e->cible <= 0) {
        e->integrale = e->erreur_precedente = 0;
        return base;
    }

    float di = (ESC_PERIODE_MS * 0.0005f) * kp / ti * (erreur + e->erreur_precedente);
    e->erreur_precedente = erreur;
    float demande = base + e->integrale;
    // Saturation réelle après k. Ne pas accumuler vers une sortie interdite.
    float limite_frein = (neutre - p->pwm_max_ar_us) / 480.0f;
    int bloque_bas = arriere ? demande <= -1 :
        demande * p->frein <= -limite_frein ||
        (e->frein_memorise && e->pwm_us == neutre && demande <= 0);
    // En 6, toute correction positive est saturée au neutre.
    int bloque_haut = arriere ? demande >= 0 : demande >= 1;
    if (!((di < 0 && bloque_bas) || (di > 0 && bloque_haut)))
        e->integrale = borner(e->integrale + di, -borne, borne);
    return base + e->integrale;
}

static EtatEsc transition(Esc *e, uint32_t duree, int arret)
{
    float c = e->cible;
    switch (e->etat) {
    case ESC_INITIALISATION:
        if (duree >= ESC_INITIALISATION_MS && arret) return ESC_DESARMEMENT;
        break;
    case ESC_DESARMEMENT:
        if (e->desarmement_ms >= ESC_DESARMEMENT_MS) {
            e->frein_memorise = 0;
            if (arret) return ESC_NEUTRE;
        }
        break;
    case ESC_NEUTRE:
        if (arret && c > 0) return ESC_AVANT;
        if (arret && c < 0)
            return e->frein_memorise ? ESC_ARMEMENT_ARRIERE : ESC_FREIN_AVANT;
        break;
    case ESC_AVANT:
        if (arret && c == 0) return ESC_NEUTRE;
        if (c < 0 || e->u < 0) return ESC_FREIN_AVANT;
        break;
    case ESC_FREIN_AVANT:
        if (arret && (c == 0 || (c < 0 && e->frein_memorise &&
                                    e->frein_ms >= ESC_FREIN_MIN_MS)))
            return ESC_NEUTRE;
        if (c > 0 && e->u > 0) return ESC_AVANT;
        break;
    case ESC_ARMEMENT_ARRIERE:
        if (arret && c >= 0) return ESC_DESARMEMENT;
        if (arret && c < 0 && e->neutre_ms >= ESC_NEUTRE_ARMEMENT_MS) return ESC_ARRIERE;
        break;
    case ESC_ARRIERE:
        if (arret && c == 0) return ESC_DESARMEMENT;
        if (c >= 0) return ESC_FREIN_ARRIERE;
        break;
    case ESC_FREIN_ARRIERE:
        // Après une poussée avant, le recul doit être préparé à nouveau.
        // Même si C change, terminer l’arrêt sans retourner directement en 6.
        if (arret) return e->frein_memorise ? ESC_DESARMEMENT : ESC_NEUTRE;
        break;
    }
    return e->etat;
}

static int sortie_pwm(Esc *e, const Profil *p, int neutre)
{
    e->q = 0;
    switch (e->etat) {
    case ESC_DESARMEMENT:
        if (e->desarmement_ms < ESC_DESARMEMENT_MS) return p->pwm_min_av_us;
        break;
    case ESC_FREIN_AVANT: {
        // Après une coupure, une seconde impulsion pourrait engager le recul.
        if (e->frein_memorise && e->pwm_us == neutre) break;
        float q = p->frein * fminf(e->u, 0);
        int pwm = lroundf(fmaxf(p->pwm_max_ar_us, neutre + 480.0f * q));
        // Éviter la zone incertaine. Ne forcer la préparation que si C < 0.
        if (pwm > p->pwm_seuil_armement_ar_us) {
            if (e->cible >= 0 || e->frein_memorise) break;
            pwm = p->pwm_seuil_armement_ar_us;
        }
        e->q = (pwm - neutre) / 480.0f;
        e->frein_memorise = 1;
        return pwm;
    }
    case ESC_AVANT:
        if (e->cible > 0) e->q = borner(e->u, 0, 1);
        break;
    case ESC_ARRIERE:
        if (e->cible < 0) e->q = borner(e->u, -1, 0);
        break;
    case ESC_FREIN_ARRIERE:
        if (!e->coupure_arriere && e->cible >= 0)
            e->q = borner(p->frein * e->u, 0, 1);
        break;
    default:
        break;
    }
    if (e->q > 0) {
        e->frein_memorise = 0; // Traction en 3 ou désarmement effectif en 7.
        return lroundf(p->pwm_min_av_us + e->q * (p->pwm_max_av_us - p->pwm_min_av_us));
    }
    if (e->q < 0)
        return lroundf(p->pwm_min_ar_us + e->q * (p->pwm_min_ar_us - p->pwm_max_ar_us));
    return neutre;
}

void esc_cycle(Esc *e, const Profil *p, int neutre, uint32_t maintenant,
               float cible, float magnitude, uint8_t arret)
{
    EtatEsc avant = e->etat;
    e->cible = cible;
    // Compter les périodes effectivement commandées, jamais le cycle à venir.
    if (avant != ESC_DESARMEMENT)
        e->desarmement_ms = 0;
    else if (e->desarmement_ms < ESC_DESARMEMENT_MS)
        e->desarmement_ms += ESC_PERIODE_MS;
    if (avant == ESC_FREIN_AVANT && e->pwm_us <= p->pwm_seuil_armement_ar_us &&
        e->frein_ms < ESC_FREIN_MIN_MS)
        e->frein_ms += ESC_PERIODE_MS;
    if (avant != ESC_ARMEMENT_ARRIERE || !arret)
        e->neutre_ms = 0;
    else if (e->arret_precedent && e->neutre_ms < ESC_NEUTRE_ARMEMENT_MS)
        e->neutre_ms += ESC_PERIODE_MS;

    e->arret_precedent = arret;

    int arriere = avant == ESC_ARRIERE || avant == ESC_FREIN_ARRIERE;
    e->vitesse = arriere ? -magnitude : magnitude;
    // Une fois la roue libre engagée en 7, ne plus pousser jusqu’à l’arrêt.
    if (avant != ESC_FREIN_ARRIERE) e->coupure_arriere = 0;
    if (magnitude < ESC_ROUE_LIBRE_M_S || cible < 0) e->coupure_arriere = 1;
    e->u = reguler(avant) ? calculer_pi(e, p, arriere, neutre) : 0;
    e->etat = transition(e, maintenant - e->debut_ms, arret);
    if (e->etat != avant) {
        e->debut_ms = maintenant;
        if (!reguler(avant) && reguler(e->etat)) {
            arriere = e->etat == ESC_ARRIERE;
            e->vitesse = arriere ? -magnitude : magnitude;
            e->u = calculer_pi(e, p, arriere, neutre);
        }
    }
    if (!reguler(e->etat))
        e->integrale = e->erreur_precedente = 0;
    e->pwm_us = sortie_pwm(e, p, neutre);
    if (!e->frein_memorise) e->frein_ms = 0;
}
