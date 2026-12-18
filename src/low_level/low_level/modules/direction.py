"""Mesure du biais et de la dérive de direction pendant une calibration."""

import math
import os
from statistics import median, pstdev
import time

from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
import yaml

from .essai_rectiligne import EssaiRectiligne
from .profil import chemin_profil, ecrire_parametres_profil, lire_yaml, yaml_avec_parametre


DISTANCE_DEPART_M = 0.12
DISTANCE_MESURE_M = 0.35
DUREE_BIAIS_S = 2.0
DISTANCE_DIRECTION_M = 3.5
PAS_DIRECTION_DEG = 0.2
RAFFINEMENTS_DIRECTION = 5


def meilleur_offset(mesures, reference):
    mesures_utiles = {offset: scores for offset, scores in mesures.items() if scores}
    if not mesures_utiles:
        return None
    return min(mesures_utiles, key=lambda offset: (
        median(map(abs, mesures_utiles[offset])), abs(offset - reference)
    ))


def prochain_offset(mesures, reference, pas_deg):
    """Affiner sur la grille en dixièmes, sans répéter un offset déjà mesuré."""
    origine = round(reference * 10)
    pas = round(pas_deg * 10)
    signes = {
        round(offset * 10): median(scores) if min(scores) * max(scores) >= 0 else 0.0
        for offset, scores in mesures.items() if scores
    }
    meilleur = round(meilleur_offset(mesures, reference) * 10)
    limites = sorted(signes)
    intervalles = sorted(
        ((a, b) for a, b in zip(limites, limites[1:]) if signes[a] * signes[b] < 0),
        key=lambda bornes: (abs(sum(bornes) / 2 - meilleur), bornes[1] - bornes[0]),
    )
    for a, b in intervalles:
        premier = origine + ((a - origine) // pas + 1) * pas
        grille = range(premier, b, pas)
        if grille:
            return min(grille, key=lambda offset: abs(2 * offset - (a + b))) / 10
    voisins = [offset for offset in (meilleur - pas, meilleur + pas)
               if -250 <= offset <= 250 and offset not in signes]
    return min(voisins, key=lambda offset: abs(offset - origine)) / 10 if voisins else None


class MesureDirection(EssaiRectiligne):
    def __init__(self, nom_noeud, valeurs_initiales):
        defaults = {
            'profil': 'Sorbonne1',
            'fichier_profil': '',
            'variations_deg': [-1, 0, 1],
            'repetitions': 2,
            'verifications': 2,
            'tolerance_deg_par_m': 3.0,
            'distance_max_m': DISTANCE_DIRECTION_M,
            'pas_fin_deg': PAS_DIRECTION_DEG,
            'raffinements': RAFFINEMENTS_DIRECTION,
            'duree_max_s': 12.0,
        }
        defaults.update(valeurs_initiales)
        super().__init__(nom_noeud, defaults)
        p = self.reglages
        if not 0.4 <= p['vitesse'] <= 0.6:
            raise ValueError('vitesse doit être une magnitude entre 0,4 et 0,6 m/s')
        if (len(set(p['variations_deg'])) < 2 or len(set(p['variations_deg'])) != len(p['variations_deg'])
                or p['repetitions'] < 1 or p['verifications'] < 1 or p['tolerance_deg_par_m'] <= 0):
            raise ValueError('Donner au moins deux variations distinctes et des répétitions et tolérance positives')
        pas = p['pas_fin_deg']
        if not (0.1 <= pas <= 1.0 and math.isclose(pas * 10, round(pas * 10)) and p['raffinements'] >= 0):
            raise ValueError('pas_fin_deg doit valoir 0,1 à 1,0° par dixièmes et raffinements doit être positif ou nul')
        for sens in ('avant', 'arriere'):
            minimum = DISTANCE_DEPART_M + DISTANCE_MESURE_M + self.reserve_arret(p['vitesse'], sens)
            if p['distance_max_m'] < minimum:
                raise ValueError(f'Budget trop court pour {sens}. Prévoir au moins {minimum:.2f} m.')
        self.chemin_profil = chemin_profil(p['profil'], p['fichier_profil'])
        if not os.access(self.chemin_profil.parent, os.W_OK):
            raise ValueError(f'Répertoire du profil en lecture seule : {self.chemin_profil.parent}')
        self.yaml_profil = lire_yaml(self.chemin_profil)
        for sens in ('avant', 'arriere'):
            yaml_avec_parametre(self.yaml_profil, f'direction_offset_{sens}_deg', 0)

        self.annule = False
        self.offset = None
        self.biais_gyro = None
        self.gyro_repos = []
        self.rotation_rad = 0.0
        self.distance_mesuree = 0.0
        self.modifier_profil = self.create_client(
            SetParametersAtomically, '/bridge_stm32/set_parameters_atomically'
        )
        self.annoncer_distance()

    def reserve_arret(self, vitesse, sens):
        p = self.reglages
        return (vitesse * p[f'latence_{sens}_s']
                + vitesse**2 / (2 * p[f'deceleration_{sens}_m_s2']) + 0.10)

    def motif_arret(self, now):
        raison = super().motif_arret(now)
        if raison:
            return raison
        if not self.mesure.imu_valid or not math.isfinite(self.mesure.yaw_rate_rad_s):
            return 'gyroscope indisponible'
        if abs(self.mesure.speed_m_s) > 0.035 and self.mesure.speed_m_s * self.vitesse < 0:
            return 'mouvement dans le sens opposé'
        return ''

    def armer(self, _request, response):
        now = time.monotonic()
        if self.etat != 'attente':
            response.message = 'Un passage est déjà engagé'
            return response
        if (not self.frais(self.reception, now) or not self.mesure.speed_sign_confirmed
                or self.mesure.speed_m_s != 0.0):
            response.message = 'Attendre la confirmation de l’immobilité du véhicule'
            return response
        if not self.profil or self.profil.get('nom', '').casefold() != self.reglages['profil'].casefold():
            response.message = 'Attendre le profil STM32 demandé'
            return response
        if self.profil_essai is not None and self.profil != self.profil_essai:
            response.message = 'Le profil actif a changé depuis le dernier passage'
            return response
        try:
            if lire_yaml(self.chemin_profil) != self.yaml_profil:
                raise ValueError('Le fichier a changé depuis le lancement')
        except (OSError, ValueError, UnicodeError) as exc:
            response.message = f'Profil indisponible : {exc}'
            return response
        self.profil_essai = self.profil
        raison = self.motif_arret(now)
        if raison:
            response.message = raison
            return response
        return self.preparer_passage(now, response)

    def preparer_passage(self, now, response):
        self.offset = self.passages[0]
        if self.profil['parametres'][self.champ] != self.offset:
            if not self.modifier_profil.service_is_ready():
                response.message = 'Service de mise à jour du profil indisponible'
                return response
            self.demander_profil({self.champ: self.offset}, now)
        else:
            self.demarrer_biais(now)
        response.success = True
        response.message = f'{self.sens}, {self.phase}, offset {self.offset:+.1f}°. Immobilité pendant le biais.'
        return response

    def demander_profil(self, modifications, now, temporaire=None):
        self.parametres_attendus = dict(self.profil['parametres'], **modifications)
        parametres = [Parameter(champ, value=valeur).to_parameter_msg()
                      for champ, valeur in modifications.items()]
        if temporaire is not None:
            parametres.append(Parameter('profil_temporaire', value=temporaire).to_parameter_msg())
        self.requete = self.modifier_profil.call_async(
            SetParametersAtomically.Request(parameters=parametres)
        )
        self.echeance = now + 3.0
        self.etat = 'application'

    def verifier_application(self, now):
        if self.requete.done():
            reponse = self.requete.result()
            if reponse is None or not reponse.result.successful:
                self.get_logger().error('Mise à jour du profil refusée par le bridge')
                self.etat = 'termine'
                return
            if (self.profil and self.profil['id'] != self.profil_essai['id']
                    and self.profil['parametres'] == self.parametres_attendus
                    and self.profil.get('nom') == self.profil_essai.get('nom')):
                self.profil_essai = self.profil
                if self.annule:
                    self.etat = 'termine'
                else:
                    self.demarrer_biais(now)
                return
        if now >= self.echeance:
            self.get_logger().error('Application non confirmée. Vérifier le profil actif.')
            self.etat = 'termine'

    def demarrer_biais(self, now):
        self.etat = 'biais'
        self.debut_biais = now
        self.gyro_repos.clear()
        self.journal_passage(f'{self.champ}={self.offset:+.1f}° acquitté. Mesure du biais à l’arrêt.')

    def telemetrie(self, msg):
        precedente, reception = self.mesure, self.reception
        distance_avant = self.distance_parcourue
        super().telemetrie(msg)
        if self.etat == 'biais':
            if msg.imu_valid and math.isfinite(msg.yaw_rate_rad_s) and msg.speed_m_s == 0:
                self.gyro_repos.append(msg.yaw_rate_rad_s)
            return
        if (self.etat != 'palier' or distance_avant < DISTANCE_DEPART_M
                or not self.frais(reception, self.reception) or not precedente.imu_valid
                or not msg.imu_valid or not math.isfinite(msg.yaw_rate_rad_s)
                or not math.isfinite(precedente.yaw_rate_rad_s)
                or not math.isfinite(msg.speed_m_s) or not math.isfinite(precedente.speed_m_s)
                or precedente.speed_m_s * self.vitesse <= 0 or msg.speed_m_s * self.vitesse <= 0):
            return
        gyro = (precedente.yaw_rate_rad_s + msg.yaw_rate_rad_s) / 2 - self.biais_gyro
        self.rotation_rad += gyro * (self.reception - reception)
        self.distance_mesuree += self.distance_parcourue - distance_avant

    def mesurer_biais(self, now):
        raison = self.motif_arret(now)
        if not raison and (self.mesure.speed_m_s != 0.0 or not self.mesure.speed_sign_confirmed):
            raison = 'véhicule déplacé pendant la mesure du biais'
        if raison:
            self.get_logger().warn(f'Armement interrompu ({raison}).')
            self.etat = 'attente'
            return
        if now - self.debut_biais < DUREE_BIAIS_S:
            return
        if len(self.gyro_repos) < 20 or pstdev(self.gyro_repos) > math.radians(1.0):
            self.get_logger().warn('Mesure du biais insuffisante ou instable. Réarmer une fois la voiture immobile.')
            self.etat = 'attente'
            return
        self.biais_gyro = median(self.gyro_repos)
        self.debut = now
        self.raison = ''
        self.distance_parcourue = self.distance_mesuree = self.rotation_rad = 0.0
        self.immobile_depuis = None
        self.etat = 'palier'
        self.publier(self.vitesse)

    def interrompre(self, raison):
        self.annule = True
        if self.etat in ('attente', 'biais'):
            self.etat = 'termine'
        else:
            super().interrompre(raison)

    def cycle(self):
        now = time.monotonic()
        if self.etat == 'application':
            self.verifier_application(now)
        elif self.etat == 'biais':
            self.mesurer_biais(now)
        elif self.etat == 'arret':
            self.suivre_arret(now)
            if self.etat == 'termine':
                self.fin_passage()

    def enregistrer_offsets(self, offsets):
        if self.profil != self.profil_essai or self.count_publishers(self.topic_profil) != 1:
            self.get_logger().warn('Profil actif modifié avant l’enregistrement YAML.')
            return
        if any(self.profil['parametres'].get(champ) != offset for champ, offset in offsets.items()):
            self.get_logger().warn('Les offsets vérifiés ont changé sur le STM32.')
            return
        try:
            ecrire_parametres_profil(self.chemin_profil, self.yaml_profil, offsets)
        except (OSError, ValueError, yaml.YAMLError) as exc:
            self.get_logger().error(f'Offsets vérifiés et actifs, échec de l’enregistrement YAML : {exc}')
            return
        self.get_logger().info(f'Calibration enregistrée dans {self.chemin_profil} : {offsets}')
