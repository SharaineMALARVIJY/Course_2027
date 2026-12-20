"""Tester les trames du bridge et le décodeur C sur l'hôte sans ROS ni carte."""
import math
from pathlib import Path
import re
import struct
import subprocess
import tempfile
import textwrap
import time
from unittest.mock import Mock

import yaml

root = Path(__file__).resolve().parents[1]
low = root.parent / 'src/low_level'
core = root / 'CoVAPSy_UART_asservissement_vitesse_imu/Core'
src = (core / 'Src/main.c').read_text()
bridge = (low / 'low_level/bridge_stm32.py').read_text()
profil = (low / 'low_level/modules/profil.py').read_text()


def section(source, debut, fin):
    i = source.index(debut)
    return textwrap.dedent(source[i:source.index(fin, i)])


# Charger uniquement les méthodes de conversion, sans les imports ROS.
exec(section(profil, 'ECHELLE_PROFIL =', 'def chemin_profil'))
exec(section(bridge, 'CHAMPS_UART =', 'LECTURE_MAX_OCTETS'))
exec(section(bridge, '    def _envoyer_profil', '    def _verifier_reponse_profil'))
exec(section(bridge, '    def _decoder_trame_stm32', '    def _publier_mesure'))
PROFIL_ATTENTE_S = 1
REPONSES_PROFIL = {b'invalide': 'invalide'}
node = Mock(_arret=True, _profil_id=99999998)
node._ecrire_trame.return_value = None

# AckermannDrive.speed est un float32, notamment −0,3000000119 pour −0,3.
exec(section(bridge, '    def _cmd_ackermann_callback', '    def _ecrire_trame'))
node._profil_initial = None
for mm_s in (-4000, -300, -1, 0, 1, 300, 2100):
    vitesse = struct.unpack('f', struct.pack('f', mm_s / 1000))[0]
    _cmd_ackermann_callback(node, Mock(speed=vitesse, steering_angle=0.0))
    node._ecrire_trame.assert_called_once_with(f'v{4000 + mm_s:05d}a0900\r'.encode())
    node._ecrire_trame.reset_mock()
for vitesse in (-4.001, 96.0, math.nan, math.inf):
    _cmd_ackermann_callback(node, Mock(speed=vitesse, steering_angle=0.0))
node._ecrire_trame.assert_not_called()
print('Commandes Ackermann float32 OK')

code = '''
#include "esc.h"
#include <string.h>
#include <stdio.h>
#define VAR_0 1480
#define FOURCHE_FILTRE_MAX_US 100
''' + section(src, '#define UART_TRAME_MAX', '#define PROFIL_ASSERVISSEMENT_DEFAUT') + section(
    src, 'static int32_t lire_chiffres(const uint8_t *octets, uint8_t longueur)\n{',
    '// Vérifier le format') + '''
int main(int argc, char **argv) {
    if (argc != 2 || strlen(argv[1]) > UART_TRAME_MAX) return 2;
    char *champ = argv[1] + 2;
    int32_t valeur;
    Profil p = {0};
    for (int i = 0; i < 8; ++i) {
        if (!lire_champ_profil(&champ, &valeur)) return 3;
        if (i == 1) p.kp_avant = valeur / 1e6f;
        if (i == 2) p.ti_avant = valeur / 1e6f;
    }
    if (!lire_options_profil(champ, &p)) return 1;
    printf("%.6f %d", p.frein, (int)p.pwm_max_ar_us);
}
'''
with tempfile.TemporaryDirectory() as tmp:
    exe = tmp + '/uart'
    subprocess.run(['cc', '-I', core / 'Inc', '-x', 'c', '-', '-o', exe],
                   input=code, text=True, check=True)
    for name in ('default_stm32', 'sorbonne1'):
        data = yaml.safe_load((low / f'config/{name}.yaml').read_text())
        profile = data['bridge_stm32']['ros__parameters']
        for k in (1., 2., 5., .5):
            assert _envoyer_profil(node, dict(profile, frein=k))
            frame = node._ecrire_trame.call_args.args[0].decode().rstrip()
            assert subprocess.check_output([exe, frame]).decode() == f'{k:.6f} 1065'
        for bad in (frame.replace('pwm3', 'pwm2'), frame.replace(',1425,', ',1430,'),
                    frame.replace(',1425,', ',1369,'), frame.replace(',500000,', ',5000001,'), frame.rsplit(',', 1)[0],
                    frame.replace('1370,1065', '1370,1371'), frame.replace(',500000,', ',-500000,')):
            assert subprocess.run([exe, bad]).returncode == 1
        for k in (0., -1., 5.000001):
            assert not _envoyer_profil(node, dict(profile, frein=k))
        for seuil in (1369, 1430, 1431, 1480, 1425.0):
            assert not _envoyer_profil(node, dict(profile, pwm_seuil_armement_ar_us=seuil))
        assert _envoyer_profil(node, dict(profile, pwm_seuil_armement_ar_us=1429))
        assert b'pwm3,1545,1850,1370,1065,1429,' in node._ecrire_trame.call_args.args[0]
        print(name, 'OK')

    # Exécuter le vrai consommateur UART avec une file et une horloge simulées.
    commandes = code.split('int main(')[0] + section(
        src, 'typedef struct {\n\tuint8_t octets[UART_TRAME_MAX + 1]', 'static uint8_t caractere_recu'
    ) + '''
#include <assert.h>
#define __get_PRIMASK() 0
#define __disable_irq()
#define __set_PRIMASK(x)
#define HAL_GetTick() 1000U
static Profil profil = {.watchdog_ms=500};
static TrameCommande commandes[COMMANDE_FILE_TAILLE];
static int commande_lecture, commande_ecriture, commande_active;
static int vitesse_consigne_mm_s, direction_consigne_ddeg, commande_reception_ms;
static void traiter_profil(TrameCommande *t) { assert(0); }
''' + section(src, 'static void traiter_commandes_uart(void)\n{', 'void HAL_TIM_IC_CaptureCallback') + '''
static void tester(const char *texte, unsigned age, int valide, int vitesse){
    TrameCommande *t=&commandes[commande_ecriture];
    t->longueur=strlen(texte);
    memcpy(t->octets, texte, t->longueur+1);
    t->reception_ms=1000-age;
    commande_ecriture=(commande_ecriture+1)%COMMANDE_FILE_TAILLE;
    commande_active=0;
    commande_reception_ms=0;
    traiter_commandes_uart();
    assert(commande_active==valide);
    if(valide) assert(vitesse_consigne_mm_s==vitesse);
    else assert(commande_reception_ms==0);
}
int main(void){
    tester("v09000a0900",499,1,5000);
    tester("v01000a0900",0,1,-3000);
    tester("v00000a0900",0,1,-4000);
    tester("v99999a1800",0,1,95999);
    tester("v100000a0900",0,0,0);
    tester("v-0001a0900",0,0,0);
    tester("v04000a1801",0,0,0);
    tester("v04000a0900",500,0,0);
    tester("v04000a0900",0,1,0);
}
'''
    subprocess.run(['cc', '-I', core / 'Inc', '-x', 'c', '-', '-o', exe],
                   input=commandes, text=True, check=True)
    subprocess.run([exe], check=True)

node._arret = False
base = b't,-300,8200,0,0,0,16384,0,0,0,1,0,0,0'
_decoder_trame_stm32(node, base)
assert 'debug' not in node._derniere_mesure[1]
for etat in range(8):
    _decoder_trame_stm32(node, base + f',{etat},100,0,100,0,-300,1576,8,0,0'.encode())
    assert node._derniere_mesure[1]['debug'][0] == etat
assert node._derniere_mesure[1]['debug'] == (7, 100, 0, 100, 0, -300, 1576, 8, 0, 0)
print('Télémétrie et diagnostic OK')
