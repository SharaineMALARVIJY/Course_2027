#!/usr/bin/env python3
"""Compare les offsets avant et arrière en alternant les déplacements."""

from collections import deque
import math
import os
import select
from statistics import median
import time

from std_srvs.srv import Trigger

from calibration_direction import CalibrationDirection, DISTANCE_DEPART_M, DISTANCE_MESURE_M
from course_2027_mouvement import lancer_interactif


class SerieDirection:
    def __init__(self, sens, reference, reglages):
        self.champ = f'direction_offset_{sens}_deg'
        self.reference = reference
        candidats = [round(reference + variation, 1) for variation in reglages['variations_deg']]
        if any(not -25 <= offset <= 25 for offset in candidats):
            raise ValueError(f'Offsets candidats hors plage pour la marche {sens}')
        self.mesures = {offset: [] for offset in candidats}
        self.passages = deque(candidats * reglages['repetitions'])
        self.verifications = []
        self.phase = 'comparaison'
        self.essais_fins_restants = reglages['raffinements']
        self.pas_fin = round(reglages['pas_fin_deg'] * 10)
        self.repetitions = reglages['repetitions']


    def meilleur(self):
        mesures = {offset: scores for offset, scores in self.mesures.items() if scores}
        if not mesures:
            return None
        return min(mesures, key=lambda offset: (
            median(map(abs, mesures[offset])), abs(offset - self.reference)
        ))

    def prochain_raffinement(self):
        # Travailler en dixièmes entiers pour exclure les candidats déjà testés.
        reference = round(self.reference * 10)
        pas = self.pas_fin
        mesures = {
            round(offset * 10): median(scores) if min(scores) * max(scores) >= 0 else 0.0
            for offset, scores in self.mesures.items() if scores
        }
        meilleur = round(self.meilleur() * 10)
        limites = sorted(mesures)
        intervalles = sorted(
            ((a, b) for a, b in zip(limites, limites[1:]) if mesures[a] * mesures[b] < 0),
            key=lambda bornes: (abs(sum(bornes) / 2 - meilleur), bornes[1] - bornes[0]),
        )
        for a, b in intervalles:
            indice = (a - reference) // pas + 1
            grille = range(reference + indice * pas, b, pas)
            if grille:
                return min(grille, key=lambda x: abs(2 * x - (a + b))) / 10

        voisins = [x for x in (meilleur - pas, meilleur + pas) if -250 <= x <= 250 and x not in mesures]
        if voisins:
            # En l’absence d’un intervalle utilisable, éprouver un voisin du meilleur angle.
            return min(voisins, key=lambda x: abs(x - reference)) / 10
        return None

    def ajouter(self, score, repetitions_verification):
        offset = self.passages.popleft()
        if self.phase != 'verification':
            self.mesures[offset].append(score)
            if not self.passages:
                candidat = self.prochain_raffinement() if self.essais_fins_restants else None
                if candidat is not None:
                    self.essais_fins_restants -= 1
                    self.phase = 'raffinement'
                    self.mesures[candidat] = []
                    self.passages.extend([candidat] * self.repetitions)
                    return candidat
                self.phase = 'verification'
                self.passages.extend([self.meilleur()] * repetitions_verification)
        else:
            self.verifications.append(score)
            if not self.passages:
                self.phase = 'terminee'
        return None

    def decrire(self, tolerance):
        offset = self.meilleur()
        if offset is None:
            return 'aucun offset mesuré'
        infos = f'{offset:+.1f}°, rotation médiane {median(self.mesures[offset]):+.2f}°/m'
        if self.verifications:
            essais = ', '.join(f'{score:+.2f}' for score in self.verifications)
            infos += f', vérifications {essais}°/m'
            if self.phase == 'terminee':
                valide = all(abs(score) <= tolerance for score in self.verifications)
                infos += ', validé' if valide else ', hors tolérance'
        return infos


class CalibrationDirection2(CalibrationDirection):
    def __init__(self, clavier=None):
        super().__init__('calibration_direction2', {
            'sens': 'deux',
            'detection_obstacles': False,
            'cap_max_deg': 25.0,
            'pas_fin_deg': 0.5,
            'raffinements': 3,
        })
        if self.reglages['sens'] != 'deux' or not 0 < self.reglages['cap_max_deg'] <= 45:
            raise ValueError('Utiliser sens=deux et cap_max_deg dans ]0, 45]')
        pas = self.reglages['pas_fin_deg']
        if (not 0.1 <= pas <= 1.0 or not math.isclose(pas * 10, round(pas * 10))
                or self.reglages['raffinements'] < 0):
            raise ValueError('pas_fin_deg doit valoir 0,1 à 1,0° par dixièmes et raffinements doit être positif ou nul')
        self.numero_passage = 0
        self.clavier = clavier
        self.series = {}
        self.prochain_sens = 'avant'
        self.reprendre_origine = True
        self.enchainer = False
        self.action = None
        self.offsets_a_ecrire = None
        self.x = 0.0
        self.y = 0.0
        self.cap = 0.0
        self.create_service(Trigger, '~/enregistrer', self.enregistrer)
        self.get_logger().info('Entrée pour démarrer, demander le repositionnement ou reprendre | q pour enregistrer et quitter.')

    def journal_passage(self, message, normal=True):
        if not normal:
            super().journal_passage(message, normal)

    def surveiller_obstacles(self):
        return self.reglages['detection_obstacles']

    def disponible(self):
        return self.x if self.arriere else self.reglages['distance_max_m'] - self.x

    def armer(self, request, response):
        if self.etat != 'attente' or self.action is not None:
            response.message = 'Attendre la fin du passage ou de l’enregistrement'
            return response
        if not self.profil or self.profil.get('nom', '').casefold() != self.reglages['profil'].casefold():
            response.message = 'Attendre le profil STM32 demandé'
            return response
        if self.series and all(s.phase == 'terminee' for s in self.series.values()):
            response.message = 'Comparaison terminée. Appuyer sur q pour enregistrer.'
            return response
        if not self.series:
            p = self.profil['parametres']
            try:
                self.series = {
                    sens: SerieDirection(sens, p[f'direction_offset_{sens}_deg'], self.reglages)
                    for sens in ('avant', 'arriere')
                }
            except ValueError as exc:
                response.message = str(exc)
                return response
            for sens, serie in self.series.items():
                self.get_logger().info(f'{sens} : référence {serie.reference:+.1f}°, candidats {list(serie.mesures)}.')
        if self.reprendre_origine:
            self.x = self.y = self.cap = 0.0
            self.prochain_sens = 'avant'
        self.sens = self.prochain_sens
        self.arriere = self.sens == 'arriere'
        self.vitesse = (-1 if self.arriere else 1) * self.reglages['vitesse']
        serie = self.series[self.sens]
        self.champ = serie.champ
        self.phase = serie.phase if serie.passages else 'transit'
        self.passages = serie.passages if serie.passages else deque([serie.meilleur()])
        reserve = self.reserve_arret(abs(self.vitesse), self.sens)
        minimum = reserve + (0.10 if self.phase == 'transit' else DISTANCE_DEPART_M + DISTANCE_MESURE_M)
        if self.disponible() < minimum:
            self.reprendre_origine = True
            response.message = (
                f'Distance utile insuffisante en {self.sens}. '
                'Replacer la voiture avec la distance libre devant, puis appuyer sur Entrée.'
            )
            return response
        response = super().armer(request, response)
        if response.success:
            self.reprendre_origine = False
            self.enchainer = False
        return response

    def telemetrie(self, msg):
        avant, reception, distance = self.mesure, self.reception, self.distance_parcourue
        super().telemetrie(msg)
        if (self.etat not in ('palier', 'arret') or self.biais_gyro is None
                or not self.frais(reception, self.reception) or not avant.imu_valid or not msg.imu_valid
                or not math.isfinite(avant.yaw_rate_rad_s) or not math.isfinite(msg.yaw_rate_rad_s)):
            return
        dt = self.reception - reception
        rotation = ((avant.yaw_rate_rad_s + msg.yaw_rate_rad_s) / 2 - self.biais_gyro) * dt
        if distance != self.distance_parcourue:
            # La phase d'arrêt avant envoie une impulsion négative pour freiner.
            deplacement = (-1 if self.arriere else 1) * (self.distance_parcourue - distance)
            self.x += deplacement * math.cos(self.cap + rotation / 2)
            self.y += deplacement * math.sin(self.cap + rotation / 2)
            self.cap += rotation

    def demander_arret(self, action):
        if self.offsets_a_ecrire is not None or self.action == 'q':
            return
        self.action = action
        self.enchainer = False
        if self.etat == 'palier':
            self.lancer_arret('arrêt opérateur', time.monotonic())
        elif self.etat in ('attente', 'biais'):
            self.traiter_arret_operateur()

    def arreter(self, _request, response):
        self.demander_arret('pause')
        response.success = True
        response.message = 'Pause demandée. Repositionner après confirmation de l’immobilité.'
        return response

    def enregistrer(self, _request, response):
        self.demander_arret('q')
        response.success = True
        response.message = 'Arrêt et enregistrement demandés.'
        return response

    def traiter_arret_operateur(self):
        action, self.action = self.action, None
        offsets = {}
        if action == 'q':
            meilleurs = {serie.champ: serie.meilleur() for serie in self.series.values()}
            offsets = {champ: offset for champ, offset in meilleurs.items() if offset is not None}
            if not offsets:
                self.etat = 'termine'
                self.get_logger().info('Aucun passage exploitable à enregistrer.')
                return
        now = time.monotonic()
        if (not self.frais(self.reception, now) or self.mesure.speed_m_s != 0
                or not self.mesure.speed_sign_confirmed):
            self.get_logger().warn('Immobilité non confirmée. Attendre avant de repositionner ou d’enregistrer.')
            self.etat = 'attente'
            return
        if action == 'pause':
            self.reprendre_origine = True
            self.etat = 'attente'
            self.get_logger().info('Voiture arrêtée. Repositionner avec la distance libre devant, puis appuyer sur Entrée.')
            return

        self.etat = 'termine'
        if self.profil != self.profil_essai or self.autre_commande():
            self.get_logger().warn('Profil actif ou voie de commande modifiés. YAML inchangé.')
            return
        modifications = {champ: offset for champ, offset in offsets.items()
                         if self.profil['parametres'][champ] != offset}
        if modifications:
            if not self.modifier_profil.service_is_ready():
                self.get_logger().warn('Service de profil indisponible. YAML inchangé.')
                return
            self.offsets_a_ecrire = offsets
            self.demander_profil(modifications, now)
        else:
            self.enregistrer_offsets(offsets)

    def demarrer_biais(self, now):
        if self.offsets_a_ecrire is not None:
            self.enregistrer_offsets(self.offsets_a_ecrire)
            self.etat = 'termine'
        elif self.action:
            self.traiter_arret_operateur()
        else:
            super().demarrer_biais(now)

    def cycle(self):
        if self.clavier is not None and select.select([self.clavier], [], [], 0)[0]:
            touches = os.read(self.clavier, 32)
            if b'q' in touches:
                self.demander_arret('q')
            elif b'\n' in touches or b'\r' in touches:
                # Pendant un passage ou sa préparation, la même touche demande d'abord la pause.
                if self.etat == 'attente' and self.action is None and not self.annule:
                    self.enchainer = True
                elif self.etat in ('palier', 'arret', 'application', 'biais') and self.action is None:
                    self.demander_arret('pause')
        if self.etat == 'attente' and self.enchainer:
            self.enchainer = False
            reponse = self.armer(None, Trigger.Response())
            if not reponse.success:
                self.get_logger().warn(reponse.message)
        if self.etat != 'palier':
            super().cycle()
            return
        now = time.monotonic()
        raison = self.motif_arret(now)
        if not raison and abs(math.degrees(self.cap)) >= self.reglages['cap_max_deg']:
            raison = 'écart de cap maximal'
        if not raison and now - self.debut >= self.reglages['duree_max_s']:
            raison = 'durée maximale'
        if not raison:
            vitesse = max(abs(self.vitesse), abs(self.mesure.speed_m_s))
            if self.disponible() <= self.reserve_arret(vitesse, self.sens):
                raison = 'fin de passage'
        if raison:
            self.lancer_arret(raison, now)
        else:
            self.publier(self.vitesse)
            self.tracer(now)

    def fin_passage(self):
        if self.annule:
            return
        if self.action:
            self.traiter_arret_operateur()
            return
        self.etat = 'attente'
        if (self.raison != 'fin de passage' or not 0 <= self.x <= self.reglages['distance_max_m']
                or self.phase != 'transit' and self.distance_mesuree < DISTANCE_MESURE_M):
            self.reprendre_origine = True
            self.get_logger().warn(
                f'Passage écarté ({self.raison}). Replacer la voiture, puis Entrée pour reprendre ou q pour enregistrer.'
            )
            return
        if self.phase != 'transit':
            self.noter_passage()
        if all(s.phase == 'terminee' for s in self.series.values()):
            self.get_logger().info('Les deux séries sont terminées. Appuyer sur q pour enregistrer.')
            return
        self.prochain_sens = 'avant' if self.arriere else 'arriere'
        self.enchainer = True

    def noter_passage(self):
        self.numero_passage += 1
        score = math.degrees(self.rotation_rad) / self.distance_mesuree
        p = self.reglages
        candidat = self.series[self.sens].ajouter(score, p['verifications'])
        avant, arriere = (self.series[sens].decrire(p['tolerance_deg_par_m'])
                          for sens in ('avant', 'arriere'))
        suite = f' | Prochain candidat {self.sens} : {candidat:+.1f}°' if candidat is not None else ''
        self.get_logger().info(
            f'#{self.numero_passage:02d} {self.sens.upper()} {self.phase} '
            f'{self.offset:+.1f}° → {score:+.2f}°/m ({self.distance_mesuree:.2f} m), '
            f'écart latéral {self.y:+.2f} m{suite}\n'
            f'   Meilleurs    AV {avant} | AR {arriere}'
        )

    def colonnes_trace(self):
        return (*super().colonnes_trace(), 'x_m', 'y_m', 'cap_depuis_depart_deg')

    def valeurs_trace(self):
        return (*super().valeurs_trace(), self.x, self.y, math.degrees(self.cap))


def lancer():
    lancer_interactif(CalibrationDirection2)


if __name__ == '__main__':
    lancer()
