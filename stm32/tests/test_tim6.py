"""Exécuter le traitement de propulsion de TIM6 en remplaçant les accès HAL sur hôte."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
s = (root / 'main.c').read_text()
core = root / 'CoVAPSy_UART_asservissement_vitesse_imu/Core'
code='''
#include "esc.h"
#include <assert.h>
#include <string.h>
#define VAR_0 1480
#define SENS_REPOS_FOURCHE_US 220000U
#define __HAL_TIM_SET_COMPARE(t,c,v) (pwm=(v))
#define __HAL_TIM_GET_COUNTER(t) (now*1000)
#define __get_PRIMASK() 0
#define __disable_irq()
#define __set_PRIMASK(v)
#define HAL_GetTick() now
#define HAL_GPIO_WritePin(a,b,c)
static int pwm, reinitialiser_pi, commande_active, sens_repli_esc, sens_traction, transition_sens_esc;
static int reprise_fourche_esc, front_fourche, indicateurs_esc, vitesse_mesuree_mm_s;
static uint32_t now, commande_reception_ms, dernier_front_fourche_us, fronts_fourche=1, premier_front_reprise_esc;
static int direction_consigne_ddeg, vitesse_consigne_mm_s;
static float vitesse_mesuree_m_s, vitesse_consigne_m_s;
static Esc esc;
static Profil profil={.watchdog_ms=500,.kp_avant=.05,.kp_arriere=.05,.ti_avant=.4,.ti_arriere=.2,
.pwm_min_av_us=1545,.pwm_max_av_us=1850,.pwm_min_ar_us=1370,.pwm_max_ar_us=1065,.pwm_seuil_armement_ar_us=1425,.frein=1};
'''+s[s.index('static void piloter_esc('):s.index('// Position servo')]+'''
void tim6(void){
'''+s[s.index('static uint8_t cycles_sans_front;'):s.index('if (!direction_prete)')]+'''
}
int main(void){
    for(int i=0;i<8;i++){
        Esc initial={.etat=i,.pwm_us=1480};
        esc=initial;
        commande_reception_ms=0; now=500; commande_active=1; vitesse_consigne_mm_s=-1000;
        front_fourche=1; vitesse_mesuree_m_s=1; tim6();
        assert(!commande_active && esc.cible==0);
        Esc expire=esc;
        esc=initial; commande_reception_ms=500; commande_active=1; vitesse_consigne_mm_s=0;
        front_fourche=1; vitesse_mesuree_m_s=1; tim6();
        assert(commande_active && esc.etat==expire.etat && esc.pwm_us==expire.pwm_us && esc.q==expire.q);
    }
    esc=(Esc){.etat=ESC_NEUTRE}; dernier_front_fourche_us=500000;
    now=520; tim6(); assert(!(indicateurs_esc&6));
    now=540; tim6(); assert(!vitesse_mesuree_m_s && !(indicateurs_esc&6));
    now=560; tim6(); assert((indicateurs_esc&6)==2);
    now=720; tim6(); assert((indicateurs_esc&6)==6);

    // La rotation pendant l'initialisation retarde l'impulsion de désarmement.
    esc=(Esc){.etat=ESC_INITIALISATION};
    commande_active=0;
    for(now=0;now<=1200;now+=20){
        dernier_front_fourche_us=now*1000; front_fourche=1; tim6();
        assert(esc.etat==ESC_INITIALISATION && pwm==1480);
    }
    now=1220; tim6(); now=1240; tim6(); assert(pwm==1480);
    now=1260; tim6(); assert(esc.etat==ESC_DESARMEMENT && pwm==1545);
    now=1280; front_fourche=1; dernier_front_fourche_us=1280000; tim6();
    assert(pwm==1545);
    now=1300; tim6(); assert(esc.etat==ESC_DESARMEMENT && pwm==1480);
    now=1320; tim6(); now=1340; tim6(); assert(esc.etat==ESC_NEUTRE);

    // Caractérisation de la perte de fronts sous consigne maintenue.
    // A peut devenir vrai en traction, sans signaler une panne du capteur.
    commande_active=1; commande_reception_ms=now=1400; vitesse_consigne_mm_s=500;
    tim6(); assert(esc.etat==ESC_AVANT);
    now=1420; front_fourche=1; dernier_front_fourche_us=1420000;
    vitesse_mesuree_m_s=.4f; tim6();
    int traction=pwm;
    now=1440; tim6(); assert(!(indicateurs_esc&2));
    now=1460; tim6(); assert(!vitesse_mesuree_m_s && pwm>traction);
    now=1480; tim6(); assert((indicateurs_esc&6)==2 && esc.etat==ESC_AVANT);
    now=1500; front_fourche=1; dernier_front_fourche_us=1500000;
    vitesse_mesuree_m_s=.3f; tim6(); assert(!(indicateurs_esc&2));
    for(now=1520;now<1900;now+=20) tim6();
    assert(pwm>1480 && (indicateurs_esc&6)==6);
    now=1900; tim6(); assert(!commande_active && pwm==1480);
}
'''
with tempfile.TemporaryDirectory() as tmp:
    exe = tmp + '/tim6'
    subprocess.run(['cc', '-I', core / 'Inc', core / 'Src/esc.c', '-x', 'c', '-', '-o', exe],
                   input=code, text=True, check=True)
    subprocess.run([exe], check=True)
print('TIM6 simulé, watchdog dans 8 états, A et P OK')
