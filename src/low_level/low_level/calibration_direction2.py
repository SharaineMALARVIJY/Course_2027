#!/usr/bin/env python3
"""Compare les offsets avant et arrière en alternant les déplacements."""

from collections import deque
import math
import os
import select
import time

import yaml

from std_srvs.srv import Trigger

from modules.direction import (
    MesureDirection, DISTANCE_DEPART_M, DISTANCE_MESURE_M,
)
from modules.essai_rectiligne import lancer_interactif
from modules.offsets import SerieDirection


class CalibrationDirection(MesureDirection):
    def __init__(self, clavier=None):
        super().__init__('calibration_direction', {
            'sens': 'deux',
            'candidats_arriere_deg': [-4.7, -4.3, -3.9],
            'distance_comparaison_m': 1.5,
            'cap_max_deg': 25.0,
        })
        if self.reglages['sens'] not in ('deux', 'arriere') or not 0 < self.reglages['cap_max_deg'] <= 45:
            raise ValueError('Utiliser sens=deux ou sens=arriere, et cap_max_deg dans ]0, 45]')
        p = self.reglages
        self.arriere_seul = p['sens'] == 'arriere'
        self.offset_transit_avant = None
        self.courte = min(p['distance_comparaison_m'], p['distance_max_m'])
        if self.courte < DISTANCE_DEPART_M + DISTANCE_MESURE_M + max(
                self.reserve_arret(p['vitesse'], sens) for sens in ('avant', 'arriere')):
            raise ValueError('Distance de comparaison trop courte pour la mesure et l’arrêt')
        self.longue = False
        self.get_logger().info(f'Comparaison et affinage sur {self.courte:g} m maximum. '
                               f'Vérifications sur {p["distance_max_m"]:g} m maximum.')
        self.initial = None
        self.restauration = False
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

    def disponible(self):
        limite = self.reglages['distance_max_m'] if self.longue else self.courte
        return self.x if self.arriere else limite - self.x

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
            actif = self.profil['parametres']
            # Un ancien essai peut avoir laissé des offsets provisoires dans le bridge.
            try:
                sauvegarde = yaml.safe_load(self.yaml_profil)['bridge_stm32']['ros__parameters']
                p = {**actif, **sauvegarde}
                if self.arriere_seul:
                    self.offset_transit_avant = sauvegarde['direction_offset_avant_deg']
                    self.series = {'arriere': SerieDirection(
                        'arriere', p['direction_offset_arriere_deg'], self.reglages,
                        candidats=self.reglages['candidats_arriere_deg'])}
                else:
                    self.series = {
                        sens: SerieDirection(sens, p[f'direction_offset_{sens}_deg'], self.reglages)
                        for sens in ('avant', 'arriere')
                    }
            except (ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
                response.message = str(exc)
                return response
            for sens, serie in self.series.items():
                if serie.reference != actif[serie.champ]:
                    self.get_logger().warn(f'{sens} : offset actif différent du YAML. Référence prise dans le fichier.')
                self.get_logger().info(f'{sens} : référence {serie.reference:+.1f}°, candidats {list(serie.mesures)}.')
        if (self.arriere_seul and self.profil['parametres']['direction_offset_avant_deg']
                != self.offset_transit_avant):
            response.message = 'Offset avant actif différent du YAML. Redémarrer le bridge avec le profil enregistré.'
            return response
        if any(s.phase == 'echec' for s in self.series.values()):
            response.message = 'Aucun candidat utilisable dans un sens. Contrôler la direction avant de relancer.'
            return response
        if self.reprendre_origine:
            self.x = self.y = self.cap = 0.0
            self.prochain_sens = 'avant'
        self.sens = self.prochain_sens
        self.arriere = self.sens == 'arriere'
        self.vitesse = (-1 if self.arriere else 1) * self.reglages['vitesse']
        serie = self.series.get(self.sens)
        self.champ = f'direction_offset_{self.sens}_deg'
        # Les vérifications longues commencent sur une branche avant, une fois
        # les deux recherches terminées. Entre-temps le côté prêt sert au transit.
        if not self.arriere and not self.longue and all(
                s.phase in ('verification', 'terminee') for s in self.series.values()):
            self.longue = True
            self.get_logger().info("Comparaisons terminées. Début des vérifications finales.")
            self.annoncer_distance()
        if serie is None:
            self.phase = 'transit'
            self.passages = deque([self.offset_transit_avant])
        elif serie.phase == 'terminee' or (serie.phase == 'verification' and not self.longue):
            self.phase = 'transit'
            self.passages = deque([serie.meilleur()])
        else:
            self.phase = serie.phase
            self.passages = serie.passages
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

    def preparer_passage(self, now, response):
        self.offset = self.passages[0]
        actuel = self.profil['parametres'][self.champ]
        if actuel == self.offset:
            self.demarrer_biais(now)
        elif not self.modifier_profil.service_is_ready():
            response.message = 'Service de profil indisponible'
            return response
        else:
            # Un seul offset temporaire à la fois. Le bridge le restaure aussi
            # si le processus disparaît sans pouvoir terminer la transaction.
            self.initial = {self.champ: actuel}
            self.demander_profil({self.champ: self.offset}, now, temporaire=True)
        response.success = True
        response.message = f'{self.sens}, {self.phase}, offset {self.offset:+.1f}°'
        return response

    def restaurer(self):
        self.restauration = True
        self.demander_profil(self.initial, time.monotonic(), temporaire=False)

    def interrompre(self, raison):
        if self.action != 'annuler':
            self.action = 'annuler'
            self.enchainer = False
            if self.etat == 'palier':
                self.lancer_arret(raison, time.monotonic())
            elif self.etat in ('attente', 'biais'):
                self.traiter_arret_operateur()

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
            # Pendant l’arrêt à consigne nulle, conserver le sens du passage.
            deplacement = (-1 if self.arriere else 1) * (self.distance_parcourue - distance)
            self.x += deplacement * math.cos(self.cap + rotation / 2)
            self.y += deplacement * math.sin(self.cap + rotation / 2)
            self.cap += rotation

    def demander_arret(self, action):
        if self.offsets_a_ecrire is not None or self.action in ('q', 'annuler'):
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
        if self.initial is not None:
            self.restaurer()
            return
        if self.action == 'annuler':
            self.etat = 'termine'
            return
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
        if self.restauration:
            self.initial = None
            self.restauration = False
            if self.action:
                self.traiter_arret_operateur()
            else:
                self.fin_passage()
        elif self.action == 'annuler':
            self.traiter_arret_operateur()
        elif self.offsets_a_ecrire is not None:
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
            biais = self.etat == 'biais'
            super().cycle()
            if biais and self.etat == 'attente' and self.initial is not None:
                self.demander_arret('pause')
            return
        now = time.monotonic()
        raison = self.motif_arret(now)
        if not raison and abs(math.degrees(self.cap)) >= self.reglages['cap_max_deg']:
            raison = 'écart de cap maximal'
        if not raison and now - self.debut >= self.reglages['duree_max_s']:
            raison = 'durée maximale'
        if not raison:
            vitesse = max(abs(self.vitesse), abs(self.mesure.speed_m_s))
            limite = self.reglages['distance_max_m'] if self.longue else self.courte
            if min(self.disponible(), limite - self.distance_parcourue) <= self.reserve_arret(vitesse, self.sens):
                raison = 'fin de passage'
        if raison:
            self.lancer_arret(raison, now)
        else:
            self.publier(self.vitesse)

    def fin_passage(self):
        if self.initial is not None:
            self.restaurer()
            return
        if self.action:
            self.traiter_arret_operateur()
            return
        self.etat = 'attente'
        if self.raison == 'écart de cap maximal':
            self.reprendre_origine = True
            self.enchainer = False
            score = (math.degrees(self.rotation_rad) / self.distance_mesuree
                     if self.distance_mesuree >= DISTANCE_MESURE_M else None)
            serie = self.series.get(self.sens)
            if serie is None:
                self.get_logger().warn('Limite de cap en transit avant. Repositionner avant de reprendre avec Entrée.')
                return
            if self.phase == 'transit':
                # Un transit emploie le meilleur offset actuel. Ne pas le réutiliser après échec.
                serie.passages.clear()
                serie.passages.append(self.offset)
                serie.phase = 'verification'
            serie.ajouter(score, self.reglages['verifications'], rejet=True)
            mesure = f'{score:+.2f}°/m' if score is not None else 'distance de mesure insuffisante'
            suite = (f'Prochain candidat {self.sens} {serie.passages[0]:+.1f}°.' if serie.passages
                     else 'Aucun candidat restant dans ce sens.')
            self.get_logger().warn(f'Limite de cap atteinte à {self.offset:+.1f}° ({mesure}). {suite} '
                                   'Repositionner avant de reprendre avec Entrée.')
            return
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
            self.get_logger().info('Vérifications terminées. Appuyer sur q pour enregistrer.')
            return
        self.prochain_sens = 'avant' if self.arriere else 'arriere'
        self.enchainer = True

    def noter_passage(self):
        self.numero_passage += 1
        score = math.degrees(self.rotation_rad) / self.distance_mesuree
        p = self.reglages
        serie = self.series[self.sens]
        candidat = serie.ajouter(score, p['verifications'])
        arriere = self.series['arriere'].decrire(p['tolerance_deg_par_m'])
        avant = (f'{self.offset_transit_avant:+.1f}° (transit)'
                 if self.arriere_seul else self.series['avant'].decrire(p['tolerance_deg_par_m']))
        suite = f' | Prochain candidat {self.sens} : {candidat:+.1f}°' if candidat is not None else ''
        self.get_logger().info(
            f'#{self.numero_passage:02d} {self.sens.upper()} {self.phase} '
            f'{self.offset:+.1f}° → {score:+.2f}°/m ({self.distance_mesuree:.2f} m), '
            f'écart latéral {self.y:+.2f} m{suite}\n'
            f'   Meilleurs    AV {avant} | AR {arriere}'
        )

def lancer():
    lancer_interactif(CalibrationDirection)


if __name__ == '__main__':
    lancer()
