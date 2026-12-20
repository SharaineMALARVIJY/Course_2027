// Exécuter sur l’hôte avec le même esc.c que sur STM32.
#include "esc.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static Profil p = {
    .kp_avant = .05f, .kp_arriere = .05f, .ti_avant = .4f, .ti_arriere = .2f,
    .anticipation_max = .04f, .anticipation_facteur = .16f,
    .integrale_max_avant = 1, .integrale_max_arriere = .3f,
    .pwm_min_av_us = 1545, .pwm_max_av_us = 1850,
    .pwm_min_ar_us = 1370, .pwm_max_ar_us = 1065, .pwm_seuil_armement_ar_us = 1425, .frein = 1,
};
static Esc e;
static unsigned temps;
static int transitions[8][8];

static void cycle(float c, float magnitude, int a, EtatEsc attendu)
{
    EtatEsc avant = e.etat;
    esc_cycle(&e, &p, 1480, temps, c, magnitude, a);
    temps += 20;
    transitions[avant][e.etat]++;
    if (e.etat != attendu)
        fprintf(stderr, "%u ms : %d -> %d, attendu %d\n", temps-20, avant, e.etat, attendu);
    assert(e.etat == attendu);
    assert(e.pwm_us >= 1065 && e.pwm_us <= 1850);
    if (e.etat == ESC_ARRIERE) assert(c < 0 && e.q <= 0);
    if (e.etat == ESC_NEUTRE ||
        e.etat == ESC_ARMEMENT_ARRIERE) assert(e.pwm_us == 1480);
}

static void demarrer(void)
{
    for (int i = 0; i < 50; i++) {
        cycle(-1, 0, 1, 0);
        assert(e.pwm_us == 1480);
    }
    cycle(1, .3f, 0, 0);
    cycle(1, 0, 1, 1);
    assert(e.pwm_us == 1545);
    cycle(1, .1f, 0, 1);
    assert(e.pwm_us == 1545);
    cycle(0, .1f, 0, 1);
    assert(e.pwm_us == 1480);
    cycle(0, 0, 1, 2);
}

static void armer(void)
{
    cycle(-.01f, 0, 1, 4);
    assert(e.pwm_us == p.pwm_seuil_armement_ar_us && e.frein_memorise);
    cycle(0, 0, 1, 2);
    assert(e.frein_memorise && e.frein_ms == 20);
    cycle(-1, 0, 1, 5);
    assert(e.frein_memorise && !e.neutre_ms);
}

// Trois demandes successives de durées proches des seuils de la MAE.
// Le temps simulé traverse aussi le débordement du compteur HAL.
static void verifier_interruptions(void)
{
    const unsigned durees[] = {1, 2, 3, 9, 10, 11, 16};
    for (unsigned scenario = 0; scenario < 21 * 21 * 21; ++scenario) {
        Esc m = {.etat=ESC_NEUTRE, .pwm_us=1480};
        unsigned choix = scenario;
        uint32_t ms = UINT32_MAX - 119;
        for (int phase = 0; phase < 4; ++phase) {
            float c = phase == 3 ? 0 : (int)(choix % 3) - 1;
            unsigned duree = phase == 3 ? 20 : durees[(choix / 3) % 7];
            choix /= 21;
            for (unsigned i = 0; i < duree; ++i, ms += 20) {
                Esc avant = m;
                int repos = i >= 3;
                esc_cycle(&m, &p, 1480, ms, c, repos ? 0 : .35f, repos);
                assert(m.pwm_us >= 1065 && m.pwm_us <= 1850);
                if (m.etat == ESC_ARRIERE && avant.etat != ESC_ARRIERE)
                    assert(avant.etat == ESC_ARMEMENT_ARRIERE && repos &&
                           m.neutre_ms >= 200 && m.frein_memorise && c < 0);
                if (m.etat == ESC_FREIN_AVANT && avant.frein_memorise && avant.pwm_us == 1480)
                    assert(m.pwm_us == 1480);
                if (m.etat == ESC_FREIN_ARRIERE && m.coupure_arriere)
                    assert(m.pwm_us == 1480);
                if (m.etat == ESC_DESARMEMENT && m.desarmement_ms >= 40)
                    assert(m.pwm_us == 1480);
            }
        }
        assert(m.etat == ESC_NEUTRE && m.pwm_us == 1480);
    }
}

int main(void)
{
    verifier_interruptions();
    demarrer();
    cycle(1, .3f, 0, 2);
    cycle(1, 0, 1, 3);
    cycle(0, 0, 1, 2);
    armer();
    cycle(0, .3f, 0, 5);
    cycle(0, 0, 1, 1);
    cycle(0, 0, 1, 1);
    cycle(0, 0, 1, 2);
    assert(!e.frein_memorise);
    armer();
    for (int i = 0; i < 8; i++) cycle(-1, 0, 1, 5);
    cycle(-1, .3f, 0, 5); // front à 180 ms
    for (int i = 0; i < 10; i++) {
        cycle(-1, 0, 1, 5);
        assert(e.neutre_ms == i * 20);
    }
    cycle(-1, 0, 1, 6);
    assert(e.q < 0 && e.integrale < 0 && e.frein_memorise);
    // Consigne toujours négative : ralentir sans désarmer.
    cycle(-.1f, 2, 0, 6);
    assert(e.u > 0 && e.pwm_us == 1480 && e.frein_memorise);
    cycle(-1, .8f, 0, 6);
    assert(e.pwm_us < 1480);
    cycle(0, .8f, 0, 7);
    assert(e.pwm_us > 1480 && !e.frein_memorise && e.vitesse == -.8f);
    cycle(-1, .6f, 0, 7);
    assert(e.pwm_us == 1480);
    cycle(-1, 0, 1, 2);
    assert(!e.frein_memorise);
    armer();
    for (int i = 0; i < 9; i++) cycle(-1, 0, 1, 5);
    cycle(-1, 0, 1, 6);
    cycle(0, .1f, 0, 7);
    assert(e.pwm_us == 1480 && e.frein_memorise);
    cycle(1, .4f, 0, 7);
    assert(e.pwm_us == 1480);
    cycle(1, 0, 1, 1);
    cycle(1, 0, 1, 1);
    cycle(1, 0, 1, 2);
    armer();
    for (int i = 0; i < 9; i++) cycle(-1, 0, 1, 5);
    cycle(-1, 0, 1, 6);
    cycle(0, 0, 1, 1);
    cycle(1, 0, 1, 1);
    cycle(1, 0, 1, 2);
    cycle(1, 0, 1, 3);
    cycle(.1f, 2, 0, 4);
    assert(e.q == 0 && e.integrale != 0 && !e.frein_memorise);
    cycle(1, .1f, 0, 3);
    assert(!e.frein_memorise);
    p.frein = .5f;
    cycle(0, 32, 0, 4);
    assert(fabsf(e.u + 1.6f) < .0001f && e.pwm_us == 1096);
    cycle(0, 50, 0, 4);
    assert(e.pwm_us == 1065);
    cycle(0, 0, 0, 4);
    cycle(0, 1, 0, 4);
    assert(e.pwm_us == 1480); // pas de seconde impulsion
    cycle(0, 0, 1, 2);
    cycle(1, 0, 1, 3);
    assert(!e.frein_memorise);
    p.frein = 5;
    cycle(0, 1, 0, 4);
    assert(e.pwm_us == 1360 && e.frein_memorise);
    cycle(0, 0, 1, 2);
    cycle(1, 0, 1, 3);
    p.frein = 1;
    cycle(0, 2.08f, 0, 4); // 1430 µs sans protection
    assert(e.pwm_us == 1480 && !e.frein_memorise);
    cycle(0, 0, 1, 2);
    p.pwm_seuil_armement_ar_us = 1410;
    armer();
    int n = 0;
    for (int i = 0; i < 8; ++i)
        for (int j = 0; j < 8; ++j)
            n += i != j && transitions[i][j] > 0;
    assert(n == 15);
    // Arrêts synthétiques avec le seuil Sorbonne1 et k = 1.
    p.pwm_seuil_armement_ar_us = 1425;
    const int attendu[] = {1480, 1480, 1408};
    for (int v = 1; v <= 3; v++) {
        e = (Esc){.etat=ESC_AVANT, .pwm_us=1560};
        cycle(0, v, 0, ESC_FREIN_AVANT);
        assert(e.pwm_us == attendu[v-1]);
    }
    // Changer seulement la butée arrière ne doit pas affecter l'avant.
    p.integrale_max_arriere = 1; // Atteindre la saturation avec une consigne de -4.
    for (int max_ar = 1065; max_ar <= 1100; max_ar += 35) {
        p.pwm_max_ar_us = max_ar;
        e = (Esc){.etat=ESC_AVANT};
        cycle(25, 0, 1, ESC_AVANT);
        assert(e.pwm_us == 1850 && e.cible == 25);
        e = (Esc){.etat=ESC_ARRIERE};
        cycle(-4, 25, 0, ESC_ARRIERE);
        assert(e.cible == -4 && e.pwm_us == 1480);
        cycle(-4, 0, 1, ESC_ARRIERE);
        assert(e.pwm_us < 1370);
        e.integrale = -.99f;
        cycle(-4, 0, 1, ESC_ARRIERE);
        assert(e.pwm_us == max_ar);
    }
    puts("15 transitions ESC vérifiées");
}
