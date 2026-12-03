#!/usr/bin/env python3
"""Calibre les offsets de direction à partir de passages rectilignes et du gyroscope."""

from collections import deque
import math
import os
from pathlib import Path
from stat import S_IMODE
from statistics import median, pstdev
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
import yaml
from yaml.nodes import MappingNode, ScalarNode

from course_2027_mouvement import EssaiPropulsion, main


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


def entree_yaml(mapping, nom):
    if not isinstance(mapping, MappingNode):
        raise ValueError(f'Bloc YAML manquant avant {nom}')
    correspondances = [(cle, valeur) for cle, valeur in mapping.value
                       if isinstance(cle, ScalarNode) and cle.value == nom]
    if len(correspondances) > 1:
        raise ValueError(f'Clé YAML dupliquée : {nom}')
    return correspondances[0][1] if correspondances else None


def yaml_avec_offset(texte, champ, offset):
    """Mettre à jour uniquement l'offset, en conservant la mise en forme du profil."""
    document = yaml.compose(texte, Loader=yaml.SafeLoader)
    noeud = entree_yaml(document, 'bridge_stm32')
    parametres = entree_yaml(noeud, 'ros__parameters')
    valeur = entree_yaml(parametres, champ)
    if valeur is not None:
        if not isinstance(valeur, ScalarNode) or valeur.tag not in ('tag:yaml.org,2002:int', 'tag:yaml.org,2002:float'):
            raise ValueError(f'{champ} doit être un nombre dans le YAML')
        debut, fin = valeur.start_mark.index, valeur.end_mark.index
        actuel = yaml.safe_load(texte[debut:fin])
        if type(actuel) is type(offset) and actuel == offset:
            return texte
        return texte[:debut] + str(offset) + texte[fin:]
    if parametres.flow_style:
        index = parametres.end_mark.index - 1
        separateur = ', ' if parametres.value and not texte[:index].rstrip().endswith(',') else ''
        return texte[:index] + f'{separateur}{champ}: {offset}' + texte[index:]
    premiere_cle, _ = parametres.value[0]
    index = premiere_cle.start_mark.index - premiere_cle.start_mark.column
    ligne = ' ' * premiere_cle.start_mark.column + f'{champ}: {offset}'
    fin_ligne = '\r\n' if '\r\n' in texte else '\n'
    return texte[:index] + ligne + fin_ligne + texte[index:]


def lire_yaml(chemin):
    return chemin.read_bytes().decode('utf-8')


def ecrire_offsets(chemin, avant, offsets):
    if lire_yaml(chemin) != avant:
        raise ValueError('Le profil YAML a été modifié pendant la calibration')
    apres = avant
    for champ, offset in offsets.items():
        apres = yaml_avec_offset(apres, champ, offset)
    if apres == avant:
        return avant
    with tempfile.NamedTemporaryFile(
        mode='w', encoding='utf-8', newline='', dir=chemin.parent, delete=False
    ) as fichier:
        temporaire = Path(fichier.name)
        try:
            fichier.write(apres)
            fichier.flush()
            os.fsync(fichier.fileno())
            temporaire.chmod(S_IMODE(chemin.stat().st_mode))
            if lire_yaml(chemin) != avant:
                raise ValueError('Le profil YAML a été modifié pendant la calibration')
            os.replace(temporaire, chemin)
        finally:
            temporaire.unlink(missing_ok=True)
    return apres


class CalibrationDirection(EssaiPropulsion):
    def __init__(self, nom_noeud='calibration_direction', valeurs_initiales=None):
        defaults = {
            'sens': 'avant',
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
        defaults.update(valeurs_initiales or {})
        super().__init__(nom_noeud, defaults, activer_csv=False)
        p = self.reglages
        if p['sens'] not in ('avant', 'arriere', 'deux'):
            raise ValueError('sens doit valoir avant, arriere ou deux')
        if not 0.4 <= p['vitesse'] <= 0.6:
            raise ValueError('vitesse doit être une magnitude entre 0,4 et 0,6 m/s')
        if (len(set(p['variations_deg'])) < 2 or len(set(p['variations_deg'])) != len(p['variations_deg'])
                or p['repetitions'] < 1 or p['verifications'] < 1 or p['tolerance_deg_par_m'] <= 0):
            raise ValueError('Donner au moins deux variations distinctes et des répétitions et tolérance positives')
        pas = p['pas_fin_deg']
        if not (0.1 <= pas <= 1.0 and math.isclose(pas * 10, round(pas * 10)) and p['raffinements'] >= 0):
            raise ValueError('pas_fin_deg doit valoir 0,1 à 1,0° par dixièmes et raffinements doit être positif ou nul')
        self.sens_a_faire = deque(('avant', 'arriere') if p['sens'] == 'deux' else (p['sens'],))
        for sens in self.sens_a_faire:
            minimum = DISTANCE_DEPART_M + DISTANCE_MESURE_M + self.reserve_arret(p['vitesse'], sens)
            if p['distance_max_m'] < minimum:
                raise ValueError(f'Budget trop court pour {sens}. Prévoir au moins {minimum:.2f} m.')
        nom = p['profil'].lower()
        if not nom or Path(nom).name != nom or nom in ('.', '..'):
            raise ValueError('Nom de profil invalide')
        if p['fichier_profil']:
            chemin = Path(p['fichier_profil']).expanduser()
        else:
            chemin = Path(get_package_share_directory('low_level')) / 'config' / f'{nom}.yaml'
        # Une installation symlink pointe sur le profil source suivi par Git.
        self.chemin_profil = chemin.resolve(strict=True)
        if chemin.name.lower() != f'{nom}.yaml':
            raise ValueError('Le nom du fichier YAML doit correspondre au profil actif')
        if not os.access(self.chemin_profil.parent, os.W_OK):
            raise ValueError(f'Répertoire du profil en lecture seule : {self.chemin_profil.parent}')
        self.yaml_profil = lire_yaml(self.chemin_profil)
        for sens in self.sens_a_faire:
            yaml_avec_offset(self.yaml_profil, f'direction_offset_{sens}_deg', 0)

        self.offsets_verifies = {}
        self.passages = deque()
        self.phase = 'comparaison'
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

    def preparer_sens(self, sens):
        champ = f'direction_offset_{sens}_deg'
        reference = self.profil['parametres'][champ]
        candidats = [round(reference + variation, 1) for variation in self.reglages['variations_deg']]
        if any(not -25 <= offset <= 25 for offset in candidats):
            raise ValueError(f'Offsets candidats hors plage pour la marche {sens}')
        self.sens = sens
        self.arriere = sens == 'arriere'
        self.vitesse = (-1 if self.arriere else 1) * self.reglages['vitesse']
        self.champ, self.reference = champ, reference
        self.phase = 'comparaison'
        self.essais_fins_restants = self.reglages['raffinements']
        self.mesures_offsets = {offset: [] for offset in candidats}
        self.passages = deque(candidats * self.reglages['repetitions'])
        self.get_logger().info(f'Calibration {sens}. Référence {reference:+.1f}°, candidats {candidats}.')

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
            if not self.passages:
                self.preparer_sens(self.sens_a_faire[0])
                self.sens_a_faire.popleft()
        except (OSError, ValueError, UnicodeError) as exc:
            response.message = f'Profil indisponible : {exc}'
            return response
        if (self.arriere and self.surveiller_obstacles()
                and self.profil['parametres'].get('sonar_actif') is not True):
            response.message = 'Le profil doit activer le sonar pour les passages arrière'
            return response
        self.profil_essai = self.profil
        raison = self.motif_arret(now)
        if raison:
            response.message = raison
            return response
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

    def demander_profil(self, modifications, now):
        self.parametres_attendus = dict(self.profil['parametres'], **modifications)
        parametres = [Parameter(champ, value=valeur).to_parameter_msg()
                      for champ, valeur in modifications.items()]
        self.requete = self.modifier_profil.call_async(
            SetParametersAtomically.Request(parameters=parametres)
        )
        self.echeance = now + 3.0
        self.etat = 'application'

    def verifier_application(self, now):
        if self.requete.done():
            reponse = self.requete.result()
            if reponse is None or not reponse.result.successful:
                self.get_logger().error('Mise à jour de l’offset refusée par le bridge')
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

    def arreter(self, _request, response):
        self.interrompre('arrêt opérateur')
        response.success = True
        response.message = 'Calibration interrompue. Une demande de profil déjà envoyée peut aboutir.'
        return response

    def cycle(self):
        now = time.monotonic()
        if self.etat == 'application':
            self.verifier_application(now)
        elif self.etat == 'biais':
            self.mesurer_biais(now)
        elif self.etat == 'palier':
            raison = self.motif_arret(now)
            if not raison and now - self.debut >= self.reglages['duree_max_s']:
                raison = 'durée maximale'
            if not raison:
                vitesse = max(abs(self.vitesse), abs(self.mesure.speed_m_s))
                if self.distance_parcourue + self.reserve_arret(vitesse, self.sens) >= self.reglages['distance_max_m']:
                    raison = 'fin de passage'
            if raison:
                self.lancer_arret(raison, now)
            else:
                self.publier(self.vitesse)
        elif self.etat == 'arret':
            self.suivre_arret(now)
            if self.etat == 'termine':
                self.fin_passage()

    def fin_passage(self):
        if (self.annule or self.raison != 'fin de passage'
                or self.distance_parcourue > self.reglages['distance_max_m']
                or self.distance_mesuree < DISTANCE_MESURE_M):
            self.get_logger().warn(f'Passage non exploitable. Motif : {self.raison}, '
                                   f'mesurés {self.distance_mesuree:.2f} m.')
            return
        score = math.degrees(self.rotation_rad) / self.distance_mesuree
        self.get_logger().info(f'{self.sens}, {self.phase}, offset {self.offset:+.1f}° : '
                               f'{score:+.2f}°/m sur {self.distance_mesuree:.2f} m.')
        if self.phase == 'verification' and abs(score) > self.reglages['tolerance_deg_par_m']:
            self.get_logger().warn('Vérification hors tolérance. YAML inchangé.')
            return
        self.passages.popleft()
        if self.phase in ('comparaison', 'raffinement'):
            self.mesures_offsets[self.offset].append(score)
            if not self.passages:
                candidat = (prochain_offset(self.mesures_offsets, self.reference, self.reglages['pas_fin_deg'])
                            if self.essais_fins_restants else None)
                if candidat is not None:
                    self.essais_fins_restants -= 1
                    self.phase = 'raffinement'
                    self.mesures_offsets[candidat] = []
                    self.passages.extend([candidat] * self.reglages['repetitions'])
                else:
                    gagnant = meilleur_offset(self.mesures_offsets, self.reference)
                    self.get_logger().info(f'Mesures en °/m : {self.mesures_offsets}. Offset retenu : {gagnant:+.1f}°.')
                    self.phase = 'verification'
                    self.passages.extend([gagnant] * self.reglages['verifications'])
                    self.annoncer_distance()
        elif not self.passages:
            self.offsets_verifies[self.champ] = self.offset
            if not self.sens_a_faire:
                self.enregistrer_offsets()
                return
        self.etat = 'attente'
        self.get_logger().info('Replacer la voiture, puis armer le passage suivant.')

    def enregistrer_offsets(self, offsets=None):
        offsets = self.offsets_verifies if offsets is None else offsets
        if self.profil != self.profil_essai or self.count_publishers(self.topic_profil) != 1:
            self.get_logger().warn('Profil actif modifié avant l’enregistrement YAML.')
            return
        if any(self.profil['parametres'].get(champ) != offset for champ, offset in offsets.items()):
            self.get_logger().warn('Les offsets vérifiés ont changé sur le STM32.')
            return
        try:
            ecrire_offsets(self.chemin_profil, self.yaml_profil, offsets)
        except (OSError, ValueError, yaml.YAMLError) as exc:
            self.get_logger().error(f'Offsets vérifiés et actifs, échec de l’enregistrement YAML : {exc}')
            return
        self.get_logger().info(f'Calibration enregistrée dans {self.chemin_profil} : {offsets}')

if __name__ == '__main__':
    main(CalibrationDirection)
