#!/usr/bin/env python3
"""Calibre l'asservissement en vitesse sur une piste rectiligne."""

from collections import defaultdict
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import select
from statistics import median
import time

from ament_index_python.packages import get_package_share_directory
from low_level.msg import Stm32Debug
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger
import yaml

from calibration_direction import ecrire_offsets, lire_yaml
from course_2027_mouvement import EssaiPropulsion, lancer_interactif


VITESSES = {'avant': (0.3, 0.9, 1.5, 2.1), 'arriere': (0.3, 0.6, 0.9, 1.2)}
PALIER_S = 0.5
OBSERVATION_BASSE_VITESSE_S = 3.0
PALIER_BASSE_VITESSE_S = 1.0
FENETRE_ENGAGEMENT_S = 0.20
PIC_VITESSE_NON_CONFIRME = 'vitesse non confirmée au démarrage'
UNITE_GAIN = 6  # Millionèmes sur l'UART.
ANTICIPATION = ('anticipation_max', 'anticipation_facteur')
BORNES_INTEGRALE = tuple(f'integrale_max_{sens}' for sens in VITESSES)
PARAMETRES_AUXILIAIRES = (*ANTICIPATION, *BORNES_INTEGRALE)
PHASES_ETAPE = {
    'pi': ('reference', 'kp', 'ti'),
    'auxiliaires': (*ANTICIPATION, 'bornes_integrale'),
    'validation': ('validation',),
}
NOEUD_ETAPE = {
    'pi': 'calibration_propulsion',
    'auxiliaires': 'calibration_anticipation',
    'validation': 'validation_propulsion',
}


def horodatage(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


@dataclass(frozen=True)
class Passage:
    sens: str
    vitesse: float
    kp: float
    ti: float
    repetition: int
    reglages: tuple[tuple[str, float], ...] = ()

    @property
    def consigne(self):
        return self.vitesse if self.sens == 'avant' else -self.vitesse

    def gains(self):
        return {f'kp_{self.sens}': self.kp, f'ti_{self.sens}': self.ti, **dict(self.reglages)}


@dataclass(frozen=True)
class Mesure:
    temps: float
    distance: float
    vitesse: float
    tension: int
    esc: int
    commande: float
    integrale: float


def bilan_palier(passage, mesures, borne_i):
    """Calculer les indicateurs sur les paires vitesse/diagnostic reçues en traction."""
    cible = passage.vitesse
    bande = max(0.05, 0.05 * cible)
    signe = 1 if passage.consigne > 0 else -1
    esc = Stm32Debug.ESC_AVANT if signe > 0 else Stm32Debug.ESC_ARRIERE
    traction = [m for m in mesures if m.esc == esc]
    engage = traction[0] if traction else None
    atteint = next((m for m in traction if signe * m.vitesse >= 0.9 * cible), None)
    stable = []
    stabilisation = None
    for m in traction:
        if abs(signe * m.vitesse - cible) > bande:
            stable.clear()
            continue
        if stable and m.temps - stable[-1].temps > 0.15:
            stable.clear()
        stable.append(m)
        if m.temps - stable[0].temps >= PALIER_S and stabilisation is None:
            stabilisation = stable[0].temps

    duree_stable = stable[-1].temps - stable[0].temps if stable else 0.0
    plateau = [signe * m.vitesse for m in stable] if duree_stable >= PALIER_S else []
    fin_traction = [m for m in traction if traction[-1].temps - m.temps <= 1.0]
    derniere_seconde = [signe * m.vitesse for m in fin_traction]
    vitesse_max = max((signe * m.vitesse for m in traction), default=0.0)
    depassement = max(0.0, vitesse_max - cible)
    return {
        'echantillons': len(mesures),
        'echantillons_traction': len(traction),
        'engagement_s': engage.temps if engage else None,
        't90_s': atteint.temps if atteint else None,
        't90_depuis_esc_s': atteint.temps - engage.temps if atteint else None,
        'd90_m': atteint.distance if atteint else None,
        'stabilisation_s': stabilisation,
        'palier_final_s': duree_stable,
        'vitesse_max_m_s': vitesse_max,
        'depassement_m_s': depassement,
        'erreur_palier_m_s': median(plateau) - cible if plateau else None,
        'erreur_derniere_seconde_m_s': median(derniere_seconde) - cible if derniere_seconde else None,
        'saturation_fraction': sum(abs(m.commande) >= 0.99 for m in traction) / len(traction) if traction else None,
        'integrale_bornee_fraction': (
            sum(abs(m.integrale) >= max(0.0, borne_i - 0.001) for m in traction) / len(traction)
            if traction else None
        ),
        'integrale_pic': max((abs(m.integrale) for m in traction), default=0.0),
        'integrale_fin': median(abs(m.integrale) for m in fin_traction) if fin_traction else None,
        'limitation_integrale_fin_fraction': (
            sum(m.integrale >= max(0.0, borne_i - 0.001) and abs(m.commande) < 0.95
                and signe * m.vitesse < cible - bande for m in fin_traction) / len(fin_traction)
            if fin_traction else None
        ),
        'batterie_mv': median([m.tension for m in mesures]) if mesures else None,
        'valide': atteint is not None and bool(plateau) and depassement <= max(0.05, 0.10 * cible),
    }


def meilleurs_gains(resultats, courant, repetitions):
    """Comparer seulement les candidats ayant réussi tous leurs passages."""
    groupes = defaultdict(list)
    for passage, bilan in resultats:
        groupes[(passage.kp, passage.ti)].append(bilan)
    notes = {}
    for gains, bilans in groupes.items():
        if len(bilans) >= repetitions and all(b['valide'] for b in bilans):
            notes[gains] = (
                median(b['t90_depuis_esc_s'] for b in bilans),
                median(b['d90_m'] for b in bilans),
                median(abs(b['erreur_palier_m_s']) for b in bilans),
            )
    return min(notes, key=lambda g: (notes[g], g != courant)) if notes else courant


def meilleur_reglage_auxiliaire(resultats, champs, courant, objectifs, repetitions):
    """Classer les candidats comparables sans sacrifier un palier déjà conforme."""
    groupes = defaultdict(lambda: defaultdict(list))
    for passage, bilan in resultats:
        valeurs = dict(passage.reglages)
        cle = tuple(valeurs[champ] for champ in champs)
        groupes[cle][(passage.sens, passage.vitesse)].append(bilan)

    def note(bilans, vitesse):
        depassement = max(.05, .10 * vitesse)
        bande = max(.05, .05 * vitesse)
        return (
            sum(not b['valide'] for b in bilans),
            median(max(0.0, b['depassement_m_s'] / depassement - 1.0)
                   + (abs(b['erreur_derniere_seconde_m_s']) / bande
                      if b['erreur_derniere_seconde_m_s'] is not None else 10.0)
                   + max(0.0, 1.0 - b['palier_final_s'] / PALIER_S)
                   for b in bilans),
            median(b['t90_depuis_esc_s'] if b['t90_depuis_esc_s'] is not None else math.inf for b in bilans),
        )

    notes = {}
    for reglages, paliers in groupes.items():
        if all(len(paliers[objectif]) >= repetitions for objectif in objectifs):
            notes[reglages] = {objectif: note(paliers[objectif], objectif[1]) for objectif in objectifs}
    if courant not in notes:
        return courant
    admissibles = {reglages: paliers for reglages, paliers in notes.items()
                  if all(paliers[obj][0] <= notes[courant][obj][0] for obj in objectifs)}
    return min(admissibles, key=lambda reglages: (
        *(sum(note_palier[i] for note_palier in admissibles[reglages].values()) for i in range(3)),
        reglages != courant,
    ))


class CalibrationPropulsion(EssaiPropulsion):
    def __init__(self, clavier=None, *, etape='pi'):
        self.etape = etape
        super().__init__(NOEUD_ETAPE[etape], {
            'profil': 'Sorbonne1',
            'fichier_profil': '',
            'distance_max_m': 4.0,
            'duree_max_s': 12.0,
            'repetitions': 2,
            'validations': 3,
            'variation_kp': 0.2,
            'variation_ti': 0.2,
            'repetitions_auxiliaires': 1,
            'variation_anticipation': 0.2,
            'cap_max_deg': 25.0,
        }, utiliser_lidar=False, activer_csv=False)
        p = self.reglages
        if (min(p['repetitions'], p['validations'], p['repetitions_auxiliaires']) < 1
                or not 1 <= p['cap_max_deg'] <= 45
                or not all(0 < p[nom] <= 0.5 for nom in ('variation_kp', 'variation_ti', 'variation_anticipation'))):
            raise ValueError('Répétitions, variations de gains ou cap_max_deg hors plage')
        nom = p['profil'].lower()
        if not nom or Path(nom).name != nom or nom in ('.', '..'):
            raise ValueError('Nom de profil invalide')
        chemin = (Path(p['fichier_profil']).expanduser() if p['fichier_profil'] else
                  Path(get_package_share_directory('low_level')) / 'config' / f'{nom}.yaml')
        if chemin.name.lower() != f'{nom}.yaml':
            raise ValueError('Le nom du fichier YAML doit correspondre au profil actif')
        self.chemin_profil = chemin.resolve(strict=True)
        if etape != 'validation' and not os.access(self.chemin_profil.parent, os.W_OK):
            raise ValueError(f'Répertoire du profil en lecture seule : {self.chemin_profil.parent}')
        self.yaml_profil = lire_yaml(self.chemin_profil)
        self.clavier = clavier
        self.action = None
        self.en_cours = False
        self.x = 0.0
        self.position_sur_piste = False
        self.prochain_sens = 'avant'
        self.reprise_avant = False
        self.file = []
        self.phase = None
        self.terminee = False
        self.passage = None
        self.transit = False
        self.resultats = defaultdict(list)
        self.arrets = defaultdict(list)
        self.mesures = []
        self.reception_debug = None
        self.a_apparier = {}
        self.debug_a_apparier = {}
        self.numero = 0
        self.reference = {}
        self.candidats = {}
        self.auxiliaires_reference = {}
        self.auxiliaires_candidats = {}
        self.objectifs_auxiliaires = {}
        self.debug_initial = False
        self.appliquer = self.create_client(SetParametersAtomically, '/bridge_stm32/set_parameters_atomically')
        self.create_subscription(Stm32Debug, '/stm32_debug', self.diagnostic, 10)
        self.annoncer_distance()
        quitter = 'quitter' if etape == 'validation' else 'enregistrer et quitter'
        self.get_logger().info(f'Entrée pour démarrer, demander le repositionnement ou reprendre | q pour {quitter}. '
                               'Préparer une piste rectiligne dégagée. Aucun contrôle d’obstacle.')

    def surveiller_obstacles(self):
        return False

    def obstacle(self, now):
        return None

    def journal(self, evenement, **donnees):
        self.get_logger().info(f'{evenement} {json.dumps(donnees, ensure_ascii=False, allow_nan=False)}')

    def immobile(self, now):
        return (self.frais(self.reception, now) and self.mesure.speed_m_s == 0
                and self.mesure.speed_sign_confirmed)

    def armer(self, _request, response):
        if self.etat != 'attente' or self.en_cours or self.action or self.terminee:
            response.message = 'Attendre la pause de la campagne ou quitter avec q'
            return response
        now = time.monotonic()
        if not self.immobile(now) or self.autre_commande() or not self.commandes.get_subscription_count():
            response.message = 'Immobilité non confirmée ou voie de commande indisponible'
            return response
        if (self.profil is None or self.profil['nom'] != self.reglages['profil']
                or self.count_publishers(self.topic_profil) != 1):
            response.message = 'Le profil demandé doit être acquitté par un seul bridge STM32'
            return response
        if self.profil_essai is not None and self.profil != self.profil_essai:
            response.message = 'Le profil STM32 a changé. Relancer la calibration.'
            return response
        if self.phase is None:
            if not self.initialiser_campagne(response):
                return response
        if not self.position_sur_piste:
            self.x = 0.0 if self.prochain_sens == 'avant' else self.reglages['distance_max_m']
            self.position_sur_piste = True
        self.en_cours = True
        response.success = True
        response.message = 'Campagne propulsion active'
        return response

    def initialiser_campagne(self, response):
        parametres = self.profil['parametres']
        for sens, vitesses in VITESSES.items():
            if not all(f'{gain}_{sens}' in parametres for gain in ('kp', 'ti')):
                response.message = 'Le bridge doit exposer les quatre gains PI'
                return False
            if parametres[f'vitesse_max_{sens}_m_s'] < max(vitesses):
                response.message = f'Vitesse maximale du profil insuffisante pour les paliers {sens}'
                return False
        if not all(nom in parametres for nom in PARAMETRES_AUXILIAIRES):
            response.message = 'Le bridge doit exposer l’anticipation et les bornes d’intégrale'
            return False
        self.profil_essai = self.profil
        self.debug_initial = parametres['telemetrie_debug']
        self.reference = {sens: (parametres[f'kp_{sens}'], parametres[f'ti_{sens}']) for sens in VITESSES}
        self.candidats = self.reference.copy()
        self.auxiliaires_reference = {nom: parametres[nom] for nom in PARAMETRES_AUXILIAIRES}
        self.auxiliaires_candidats = self.auxiliaires_reference.copy()
        self.journal('CAMPAGNE_PROPULSION', etape=self.etape, profil=self.profil, reglages=self.reglages,
                     vitesses_m_s=VITESSES)
        self.preparer_phase(PHASES_ETAPE[self.etape][0])
        return True


    @staticmethod
    def parametres_profil(gains, auxiliaires):
        return {
            **{f'{champ}_{sens}': valeur for sens, (kp, ti) in gains.items()
               for champ, valeur in (('kp', kp), ('ti', ti))},
            **auxiliaires,
        }


    def preparer_phase(self, phase):
        """Programmer les comparaisons par sens et les répétitions par candidat."""
        self.phase = phase
        if phase in (*ANTICIPATION, 'bornes_integrale'):
            self.preparer_phase_auxiliaire()
            return
        references_reprises = 0
        for sens, vitesses in VITESSES.items():
            kp, ti = self.candidats[sens]
            variantes = [(kp, ti)]
            if phase in ('kp', 'ti'):
                variation = self.reglages[f'variation_{phase}']
                # Varier Kp et Ti ensemble conserve Kp/Ti durant la phase proportionnelle.
                for facteur in (1 - variation, 1 + variation):
                    nouveau_kp = kp * facteur if phase == 'kp' and kp > 0 else kp
                    if phase == 'kp' and kp == 0 and facteur > 1:
                        nouveau_kp = 0.01
                    nouveau_ti = ti * facteur if phase == 'ti' or phase == 'kp' and kp > 0 else ti
                    if 0 <= nouveau_kp <= 1 and 0.05 <= nouveau_ti <= 10:
                        paire = round(nouveau_kp, UNITE_GAIN), round(nouveau_ti, UNITE_GAIN)
                        if paire not in variantes:
                            variantes.append(paire)
            cibles = (vitesses[1],) if phase == 'kp' else (vitesses[0],) if phase == 'ti' else vitesses
            repetitions = {'reference': 1, 'validation': self.reglages['validations']}.get(
                phase, self.reglages['repetitions']
            )
            for vitesse in cibles:
                for repetition in range(1, repetitions + 1):
                    for kp, ti in variantes:
                        passage = self.construire_passage(sens, vitesse, repetition, kp=kp, ti=ti)
                        # Réutiliser la référence de cette campagne si ses gains et sa consigne coïncident.
                        reference = next((bilan for mesure, bilan in self.resultats.get('reference', ())
                                          if mesure == passage and bilan['echantillons_traction'] > 0), None)
                        if phase in ('kp', 'ti') and reference is not None:
                            self.resultats[phase].append((passage, reference))
                            references_reprises += 1
                        else:
                            self.file.append(passage)
        self.journal('PHASE_PROPULSION', phase=self.phase, passages=len(self.file),
                     references_reprises=references_reprises)

    def construire_passage(self, sens, vitesse, repetition, kp=None, ti=None, modifications=None):
        kp_actuel, ti_actuel = self.candidats[sens]
        auxiliaires = dict(self.auxiliaires_candidats, **(modifications or {}))
        reglages = tuple((nom, auxiliaires[nom]) for nom in (*ANTICIPATION, f'integrale_max_{sens}'))
        return Passage(sens, vitesse, kp_actuel if kp is None else kp,
                       ti_actuel if ti is None else ti, repetition, reglages)

    def variantes_anticipation(self, objectifs):
        actuel = tuple(self.auxiliaires_candidats[nom] for nom in ANTICIPATION)
        plafond, facteur = actuel
        variation = self.reglages['variation_anticipation']
        if self.phase == 'anticipation_max':
            plafonds = (plafond * (1 - variation), plafond * (1 + variation)) if plafond else (.02, .04)
            variantes = [(min(1.0, p), facteur or .16) for p in plafonds]
        else:
            variantes = [(plafond, min(99.999999, facteur * multiplicateur))
                         for multiplicateur in (1 - variation, 1 + variation)]
            # Déplacer le point de saturation entre les deux paliers si les
            # variations autour du facteur actuel sont masquées par le plafond.
            if plafond:
                variantes.append((plafond, plafond / .45))
        effets = set()
        reglages = []
        for paire in [actuel, *variantes]:
            p, f = tuple(round(v, UNITE_GAIN) for v in paire)
            effet = tuple(round(min(p, f * vitesse), 3) for _, vitesse in objectifs)
            if effet not in effets:
                effets.add(effet)
                reglages.append(dict(zip(ANTICIPATION, (p, f))))
        return reglages

    def variantes_integrale(self, sens):
        nom = f'integrale_max_{sens}'
        borne = self.auxiliaires_candidats[nom]
        observations = []
        for bilans in self.resultats.values():
            for passage, bilan in bilans:
                if (passage.sens == sens and passage.gains() == self.construire_passage(sens, passage.vitesse, 1).gains()
                        and bilan['echantillons_traction'] > 0):
                    observations.append((passage, bilan))
        variantes = [borne]
        limitation = any((b['limitation_integrale_fin_fraction'] or 0) >= .2 for _, b in observations)
        if limitation and borne < 1:
            variantes.append(min(1.0, max(.02, borne * 1.25)))
        # Tester une borne réduite seulement si une pointe d'intégrale
        # accompagne le dépassement. Préserver la contribution de régime établi.
        fin = max((b['integrale_fin'] or 0 for _, b in observations), default=0.0)
        pics = [b['integrale_pic'] for p, b in observations if b['depassement_m_s'] > max(.05, .1 * p.vitesse)]
        if pics:
            pic = max(pics)
            reduite = max(fin * 1.10, pic * .85)
            if .005 <= reduite < min(pic, borne) - .001:
                variantes.append(reduite)
        self.journal('DIAGNOSTIC_INTEGRALE', sens=sens, borne=borne, essais_exploitables=len(observations),
                     limitation_avec_marge_esc=limitation, pic_en_depassement=max(pics, default=None),
                     integrale_fin_max=fin, bornes_a_comparer=variantes)
        return [{nom: round(valeur, UNITE_GAIN)} for valeur in variantes]

    def preparer_phase_auxiliaire(self):
        self.objectifs_auxiliaires = {}
        reprises = 0
        if self.phase in ANTICIPATION:
            # Le plafond se voit surtout au palier intermédiaire, le facteur au
            # démarrage lent. Comparer les deux sens avant de changer un réglage commun.
            indices = (1,) if self.phase == 'anticipation_max' else (0, 1)
            objectifs = [(sens, vitesses[i]) for sens, vitesses in VITESSES.items() for i in indices]
            variantes = self.variantes_anticipation(objectifs)
            groupes = [(ANTICIPATION, objectifs, variantes)]
        else:
            groupes = [
                ((f'integrale_max_{sens}',), [(sens, vitesses[1]), (sens, vitesses[-1])],
                 self.variantes_integrale(sens)) for sens, vitesses in VITESSES.items()
            ]
        bilans_precedents = [(passage, bilan) for phase, bilans in self.resultats.items()
                            if phase != self.phase for passage, bilan in bilans]
        for champs, objectifs, variantes in groupes:
            self.journal('CANDIDATS_AUXILIAIRES', phase=self.phase, paliers=objectifs, variantes=variantes)
            if len(variantes) < 2:
                continue
            self.objectifs_auxiliaires[champs] = objectifs
            for repetition in range(1, self.reglages['repetitions_auxiliaires'] + 1):
                for variante in variantes:
                    for sens, vitesse in objectifs:
                        passage = self.construire_passage(sens, vitesse, repetition, modifications=variante)
                        bilan = next((b for p, b in bilans_precedents
                                      if p == passage and b['echantillons_traction'] > 0), None)
                        if bilan is None:
                            self.file.append(passage)
                        else:
                            self.resultats[self.phase].append((passage, bilan))
                            reprises += 1
        self.journal('PHASE_PROPULSION', phase=self.phase, passages=len(self.file), references_reprises=reprises)

    def finir_phase(self):
        if self.phase in ('kp', 'ti'):
            for sens in VITESSES:
                mesures = [(p, b) for p, b in self.resultats[self.phase] if p.sens == sens]
                self.candidats[sens] = meilleurs_gains(mesures, self.candidats[sens], self.reglages['repetitions'])
            self.journal('GAINS_CANDIDATS', phase=self.phase, gains=self.candidats)
        if self.phase in (*ANTICIPATION, 'bornes_integrale'):
            for champs, objectifs in self.objectifs_auxiliaires.items():
                sens = {direction for direction, _ in objectifs}
                bilans = [(p, b) for p, b in self.resultats[self.phase] if p.sens in sens]
                courant = tuple(self.auxiliaires_candidats[nom] for nom in champs)
                valeurs = meilleur_reglage_auxiliaire(
                    bilans, champs, courant, objectifs, self.reglages['repetitions_auxiliaires']
                )
                self.auxiliaires_candidats.update(zip(champs, valeurs))
            self.journal('REGLAGES_CANDIDATS', phase=self.phase, reglages=self.auxiliaires_candidats)
        if self.phase == 'validation':
            self.finir_validation()
        else:
            phases = PHASES_ETAPE[self.etape]
            if self.phase == phases[-1]:
                self.en_cours = False
                self.terminee = True
                self.get_logger().info('Étape terminée. Appuyer sur q pour enregistrer les réglages dans le profil.')
            else:
                self.preparer_phase(phases[phases.index(self.phase) + 1])

    def finir_validation(self):
        for sens, vitesses in VITESSES.items():
            valides = {
                vitesse for vitesse in vitesses
                if sum(p.sens == sens and p.vitesse == vitesse and b['valide']
                       for p, b in self.resultats['validation']) == self.reglages['validations']
            }
            self.journal('VALIDATION_PROPULSION', sens=sens, consignes_validees=sorted(valides),
                         consignes_non_validees=sorted(set(vitesses) - valides),
                         reglages=self.construire_passage(sens, vitesses[0], 1).gains())
        self.en_cours = False
        self.terminee = True
        self.get_logger().info('Validation terminée. Appuyer sur q pour quitter.')

    def reserve_arret(self, vitesse, sens):
        p = self.reglages
        observations = [distance * max(vitesse / mesure, (vitesse / mesure) ** 2)
                        for mesure, distance in self.arrets[sens] if vitesse <= 1.5 * mesure]
        # Avant d'avoir une mesure proche, utiliser le modèle prudent de l'essai de propulsion.
        distance = max(observations) if observations else (
            vitesse * p[f'latence_{sens}_s'] + vitesse ** 2 / (2 * p[f'deceleration_{sens}_m_s2'])
        )
        return distance + p['marge_m'] + vitesse * p['fraicheur_s']

    def disponible(self, sens):
        return self.x if sens == 'arriere' else self.reglages['distance_max_m'] - self.x

    def distance_minimum(self, passage):
        return self.reserve_arret(passage.vitesse, passage.sens) + PALIER_S * passage.vitesse

    def prochain_passage(self):
        """Privilégier l'autre sens lorsque la distance restante permet son palier."""
        if not self.file:
            self.finir_phase()
            return
        autres_sens = 'arriere' if self.prochain_sens == 'avant' else 'avant'
        distances = {}
        for sens in (self.prochain_sens, autres_sens):
            passage = next((p for p in self.file if p.sens == sens), None)
            if passage is None:
                continue
            besoin = self.distance_minimum(passage)
            distances[sens] = {'consigne_m_s': passage.consigne, 'disponible_m': self.disponible(sens),
                               'minimum_estime_m': besoin}
            if besoin >= self.reglages['distance_max_m']:
                self.file.remove(passage)
                self.journal('DISTANCE_INSUFFISANTE_PROPULSION', phase=self.phase, sens=sens,
                             consigne_m_s=passage.consigne, repetition=passage.repetition,
                             distance_m=self.reglages['distance_max_m'], minimum_estime_m=besoin,
                             phase_manquante='palier et arrêt')
                return
            if self.reprise_avant and sens == 'arriere':
                # Après un repositionnement au début de la piste, rejoindre
                # l'autre extrémité en avant si aucun palier avant n'est en attente.
                kp, ti = self.reference['avant']
                vitesse = VITESSES['avant'][0] if self.reglages['distance_max_m'] < 2 else 0.6
                if self.disponible('avant') <= self.reserve_arret(vitesse, 'avant'):
                    self.echec('Distance insuffisante pour reprendre en avant')
                    return
                self.preparer_passage(Passage('avant', vitesse, kp, ti, 0), transit=True)
                return
            if self.disponible(sens) > besoin:
                self.preparer_passage(passage)
                return
        if not self.transit and set(distances) == {'arriere'}:
            # Quand il ne reste que des reculs, réutiliser la piste libre devant
            # au lieu de demander de déplacer la voiture à la main.
            vitesse = 0.6 if self.reglages['distance_max_m'] >= 2 else VITESSES['avant'][0]
            reserve = self.reserve_arret(vitesse, 'avant')
            besoin = distances['arriere']['minimum_estime_m']
            if self.disponible('avant') > reserve and self.reglages['distance_max_m'] - reserve > besoin:
                self.journal('TRANSIT_PROPULSION', motif='regagner la distance nécessaire en arrière',
                             distance_arriere_disponible_m=self.disponible('arriere'), minimum_estime_m=besoin)
                self.preparer_passage(Passage('avant', vitesse, *self.reference['avant'], 0), transit=True)
                return
        self.journal('PAUSE_PROPULSION', motif='distance restante insuffisante sans repositionnement',
                     phase=self.phase, passages=distances)
        self.mettre_en_pause()

    def preparer_passage(self, passage, transit=False):
        self.passage, self.transit = passage, transit
        modifications = dict(passage.gains(), telemetrie_debug=True)
        self.demander_profil(modifications, time.monotonic())

    def demander_profil(self, modifications, now):
        if self.profil != self.profil_essai or self.autre_commande() or not self.immobile(now):
            self.echec('Profil, commande ou immobilité indisponibles pour appliquer les gains')
            return
        self.attendus = dict(self.profil['parametres'], **modifications)
        if self.attendus == self.profil['parametres']:
            self.profil_confirme(now)
            return
        if not self.appliquer.service_is_ready():
            self.echec('Service de profil indisponible')
            return
        parametres = [Parameter(nom, value=valeur).to_parameter_msg() for nom, valeur in modifications.items()]
        self.requete = self.appliquer.call_async(SetParametersAtomically.Request(parameters=parametres))
        self.echeance = now + 3.0
        self.etat = 'application'

    def verifier_application(self, now):
        """Associer la réponse ROS à un nouveau profil acquitté par le STM32."""
        if self.requete.done():
            reponse = self.requete.result()
            if reponse is None or not reponse.result.successful:
                self.echec(f'Profil refusé : {reponse.result.reason if reponse else "service indisponible"}')
                return
            if (self.profil and self.profil['id'] != self.profil_essai['id']
                    and self.profil['nom'] == self.profil_essai['nom']
                    and self.profil['parametres'] == self.attendus):
                self.profil_essai = self.profil
                self.profil_confirme(now)
                return
        if now >= self.echeance:
            self.echec('Acquittement du profil absent')

    def profil_confirme(self, now):
        if self.action:
            self.apres_interruption(now)
            return
        # Attendre le premier diagnostic frais après l'entrée en mode debug.
        self.etat = 'biais'
        self.echeance = now + 2.0

    def demarrer_passage(self, now):
        raison = self.motif_arret(now)
        if raison or not self.immobile(now) or not self.mesure.imu_valid or not math.isfinite(self.mesure.yaw_deg):
            self.echec(raison or 'Immobilité ou cap IMU indisponible avant le passage')
            return
        passage = self.passage
        self.vitesse, self.sens = passage.consigne, passage.sens
        self.arriere = self.vitesse < 0
        self.distance_parcourue = 0.0
        self.distance_disponible = self.disponible(self.sens)
        self.cap_depart = self.mesure.yaw_deg
        self.debut = now
        self.immobile_depuis = None
        self.mesures.clear()
        self.a_apparier.clear()
        self.debug_a_apparier.clear()
        self.etat = 'palier'
        self.reprise_avant = False
        self.numero += 1
        self.journal('DEPART_PROPULSION', numero=self.numero, phase=self.phase,
                     consigne_m_s=self.vitesse, gains=passage.gains(),
                     repetition=passage.repetition, transit=self.transit,
                     distance_disponible_m=self.distance_disponible,
                     reserve_arret_m=self.reserve_arret(passage.vitesse, self.sens))
        self.publier(self.vitesse)

    def telemetrie(self, msg):
        distance_precedente = self.distance_parcourue
        super().telemetrie(msg)
        if (self.etat in ('palier', 'arret') and self.debut is not None):
            delta = self.distance_parcourue - distance_precedente
            self.x += -delta if self.arriere else delta
        if self.etat == 'palier':
            cle = horodatage(msg)
            self.a_apparier[cle] = (self.reception - self.debut, self.distance_parcourue, msg)
            self.apparier(cle)
        elif (self.etat == 'arret' and self.raison == PIC_VITESSE_NON_CONFIRME
              and msg.speed_sign_confirmed and self.en_survitesse(msg)):
            self.raison = 'survitesse'

    def diagnostic(self, msg):
        self.reception_debug = time.monotonic()
        if self.etat == 'palier':
            cle = horodatage(msg)
            self.debug_a_apparier[cle] = msg
            self.apparier(cle)

    def apparier(self, cle):
        """Associer les deux topics par l'horodatage commun de la trame UART."""
        if cle in self.a_apparier and cle in self.debug_a_apparier:
            temps, distance, mesure = self.a_apparier.pop(cle)
            debug = self.debug_a_apparier.pop(cle)
            if all(math.isfinite(v) for v in (mesure.speed_m_s, debug.commande, debug.integrale)):
                self.mesures.append(Mesure(temps, distance, mesure.speed_m_s, mesure.battery_mv,
                                           debug.etat_esc, debug.commande, debug.integrale))
        for file in (self.a_apparier, self.debug_a_apparier):
            # Borner le stockage des messages dont la contrepartie a été perdue.
            if len(file) > 16:
                del file[next(iter(file))]

    def lancer_arret(self, raison, now):
        if self.etat != 'palier':
            return
        self.vitesse_avant_arret = abs(self.mesure.speed_m_s) if self.frais(self.reception, now) else None
        self.distance_avant_arret = self.distance_parcourue
        super().lancer_arret(raison, now)

    def en_survitesse(self, mesure):
        cible = self.passage.vitesse
        return abs(mesure.speed_m_s) > max(1.35 * cible, cible + 0.20)

    def motif_survitesse(self):
        if self.mesure.speed_sign_confirmed:
            return 'survitesse'
        esc = Stm32Debug.ESC_ARRIERE if self.arriere else Stm32Debug.ESC_AVANT
        engagement = next((m.temps for m in self.mesures if m.esc == esc), None)
        if engagement is not None and 0 <= self.reception - self.debut - engagement <= FENETRE_ENGAGEMENT_S:
            return PIC_VITESSE_NON_CONFIRME
        return 'survitesse'

    def motif_passage(self, now):
        raison = self.motif_arret(now)
        if raison:
            return raison
        if not self.frais(self.reception_debug, now):
            return 'diagnostic STM32 indisponible'
        if (not self.mesure.imu_valid or not math.isfinite(self.mesure.yaw_deg)
                or abs(math.remainder(self.mesure.yaw_deg - self.cap_depart, 360)) >= self.reglages['cap_max_deg']):
            return 'cap hors limite ou IMU indisponible'
        if self.en_survitesse(self.mesure):
            return self.motif_survitesse()
        if now - self.debut >= self.reglages['duree_max_s']:
            return 'durée maximale'
        vitesse = max(self.passage.vitesse, abs(self.mesure.speed_m_s))
        if self.disponible(self.sens) <= self.reserve_arret(vitesse, self.sens):
            return 'fin de passage'
        if self.palier_bas_observe(now):
            return 'palier observé'
        return ''

    def palier_bas_observe(self, now):
        if self.transit or self.passage.vitesse != VITESSES[self.sens][0] or not self.mesures:
            return False
        if now - self.debut < OBSERVATION_BASSE_VITESSE_S:
            return False
        autre_sens = 'avant' if self.arriere else 'arriere'
        suivant = next((p for p in self.file if p.sens == autre_sens), None)
        if suivant is None or self.disponible(autre_sens) <= self.distance_minimum(suivant):
            return False
        esc = Stm32Debug.ESC_ARRIERE if self.arriere else Stm32Debug.ESC_AVANT
        derniere = self.mesures[-1].temps
        precedente = derniere
        for mesure in reversed(self.mesures):
            if (mesure.esc != esc or abs(mesure.vitesse - self.vitesse) > 0.05
                    or precedente - mesure.temps > 0.15):
                return False
            if derniere - mesure.temps >= PALIER_BASSE_VITESSE_S:
                return True
            precedente = mesure.temps
        return False

    def finir_passage(self, now):
        passage = self.passage
        naturel = self.raison in ('fin de passage', 'durée maximale', 'palier observé')
        dans_piste = -0.02 <= self.x <= self.reglages['distance_max_m'] + 0.02
        distance_arret = self.distance_parcourue - self.distance_avant_arret
        vitesse_arret = self.vitesse_avant_arret
        bilan = bilan_palier(passage, sorted(self.mesures, key=lambda m: m.temps),
                             self.profil_essai['parametres'][f'integrale_max_{self.sens}'])
        bilan['valide'] = bilan['valide'] and naturel and dans_piste and not self.transit
        # Échantillonner la montée pour permettre de relire le terminal sans récupérer le CSV.
        trace = []
        index_precedent = -1
        for mesure in sorted(self.mesures, key=lambda m: m.temps):
            index = int(mesure.temps / 0.5)
            if index != index_precedent:
                trace.append([round(mesure.temps, 3), round(mesure.distance, 3), round(mesure.vitesse, 3),
                              mesure.esc, round(mesure.commande, 3), round(mesure.integrale, 3)])
                index_precedent = index
        self.journal('PASSAGE_PROPULSION', numero=self.numero, phase=self.phase, sens=self.sens,
                     consigne_m_s=self.vitesse, gains=passage.gains(), repetition=passage.repetition,
                     motif=self.raison, distance_m=self.distance_parcourue,
                     vitesse_avant_arret_m_s=vitesse_arret, distance_arret_m=distance_arret,
                     temps_arret_s=max(0.0, self.immobile_depuis - self.debut_arret), x_m=self.x,
                     dans_piste=dans_piste, transit=self.transit, trace=trace, **bilan)
        self.passage = None
        if naturel and not self.transit:
            # Une pause opérateur laisse le passage dans la file pour le refaire.
            self.file.remove(passage)
            self.resultats[self.phase].append((passage, bilan))
            if vitesse_arret and vitesse_arret >= 0.15:
                self.arrets[self.sens].append((vitesse_arret, distance_arret))
            if self.raison == 'fin de passage' and bilan['erreur_palier_m_s'] is None:
                minimum = (bilan['d90_m'] + abs(self.vitesse) * PALIER_S + distance_arret
                           if bilan['d90_m'] is not None else None)
                self.journal('DISTANCE_INSUFFISANTE_PROPULSION', phase=self.phase, sens=self.sens,
                             consigne_m_s=self.vitesse, repetition=passage.repetition, distance_m=self.distance_disponible,
                             minimum_indicatif_m=minimum, phase_manquante='stabilisation ou durée du palier')
        if self.raison == 'survitesse':
            self.echec(self.raison)
        elif self.action:
            self.apres_interruption(now)
        elif self.raison == PIC_VITESSE_NON_CONFIRME and dans_piste:
            self.journal('PAUSE_PROPULSION', motif=self.raison, numero=self.numero,
                         consigne_m_s=passage.consigne, vitesse_mesuree_m_s=vitesse_arret)
            self.mettre_en_pause()
        elif not naturel or not dans_piste:
            self.echec(self.raison if dans_piste else 'arrêt hors du budget de distance')
        else:
            self.x = min(max(self.x, 0.0), self.reglages['distance_max_m'])
            self.prochain_sens = 'avant' if self.arriere else 'arriere'
            self.etat = 'attente'

    def mettre_en_pause(self):
        self.etat, self.action, self.en_cours = 'attente', None, False
        self.passage = None
        self.position_sur_piste = False
        self.reprise_avant = True
        self.prochain_sens = 'avant'
        self.get_logger().info('Véhicule arrêté. Replacer avec la distance libre devant, puis appuyer sur Entrée.')

    def demander_action(self, action):
        if self.action in ('sauvegarde', 'quitter'):
            return
        self.action = action
        self.en_cours = False
        if self.etat == 'palier':
            self.lancer_arret('arrêt opérateur', time.monotonic())
        elif self.etat != 'arret' and self.etat != 'application':
            self.apres_interruption(time.monotonic())

    def arreter(self, _request, response):
        self.demander_action('pause')
        response.success = True
        response.message = 'Pause demandée'
        return response

    def interrompre(self, raison):
        if self.action != 'signal':
            self.demander_action('signal')

    def apres_interruption(self, now):
        if self.action == 'pause':
            self.mettre_en_pause()
        elif self.action == 'quitter' and self.reference:
            self.action = 'sauvegarde'
            reference = self.parametres_profil(self.reference, self.auxiliaires_reference)
            self.gains_a_ecrire = {}
            if self.terminee and self.etape != 'validation':
                self.gains_a_ecrire = (self.parametres_profil(self.candidats, {}) if self.etape == 'pi'
                                      else self.auxiliaires_candidats)
            demande = {**reference, **self.gains_a_ecrire, 'telemetrie_debug': self.debug_initial}
            self.demander_profil(demande, now)
        elif self.action == 'sauvegarde':
            try:
                if self.gains_a_ecrire:
                    ecrire_offsets(self.chemin_profil, self.yaml_profil, self.gains_a_ecrire)
                    self.journal('ENREGISTREMENT_PROPULSION', etape=self.etape,
                                 fichier=str(self.chemin_profil), reglages=self.gains_a_ecrire)
                elif not self.terminee:
                    self.get_logger().info('Étape incomplète. Profil de référence rétabli, aucun réglage enregistré.')
            except (OSError, ValueError, yaml.YAMLError) as exc:
                self.echec(f'Enregistrement des gains impossible : {exc}')
                return
            self.etat = 'termine'
        else:
            self.get_logger().info('Aucun nouveau gain enregistré.')
            self.etat = 'termine'

    def echec(self, raison):
        self.journal('ECHEC_PROPULSION', raison=raison, phase=self.phase, numero=self.numero)
        self.etat = 'termine'

    def cycle(self):
        if self.clavier is not None and select.select([self.clavier], [], [], 0)[0]:
            touches = os.read(self.clavier, 32)
            if b'q' in touches:
                self.demander_action('quitter')
            elif b'\r' in touches or b'\n' in touches:
                if self.en_cours and not self.action:
                    self.demander_action('pause')
                elif self.etat == 'attente' and not self.action:
                    reponse = self.armer(None, Trigger.Response())
                    if not reponse.success:
                        self.get_logger().warn(reponse.message)
        now = time.monotonic()
        if self.etat == 'attente' and self.en_cours:
            self.prochain_passage()
        elif self.etat == 'application':
            self.verifier_application(now)
        elif self.etat == 'biais':
            if self.frais(self.reception_debug, now) and self.frais(self.reception, now):
                self.demarrer_passage(now)
            elif now >= self.echeance:
                self.echec('Télémétrie STM32 et diagnostic non reçus')
        elif self.etat == 'palier':
            raison = self.motif_passage(now)
            if raison:
                self.lancer_arret(raison, now)
            else:
                self.publier(self.vitesse)
        elif self.etat == 'arret':
            self.suivre_arret(now)
            if self.etat == 'termine':
                self.finir_passage(now)
            elif self.etat == 'arret_non_confirme':
                self.echec('Immobilité non confirmée après arrêt')



if __name__ == '__main__':
    lancer_interactif(CalibrationPropulsion)
