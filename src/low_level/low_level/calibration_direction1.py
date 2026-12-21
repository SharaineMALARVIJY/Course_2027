#!/usr/bin/env python3
"""Mesure à faible vitesse les deux couples butée servo / angle équivalent."""

import math
import os
import select
import time

from low_level_configuration import empattement, section
from std_srvs.srv import Trigger
import yaml

from modules.braquage import Balayage, Trajectoire, angle_equivalent
from modules.direction import MesureDirection, DISTANCE_DEPART_M, DISTANCE_MESURE_M
from modules.essai_rectiligne import lancer_interactif
from modules.profil import ecrire_parametres_profil


class CalibrationDirectionMax(MesureDirection):
    def __init__(self, clavier=None):
        super().__init__('calibration_direction_max', {
            'seuil_plateau_deg': 0.3, 'tolerance_mesures_deg': 0.6,
            'marge_depart_deg': 3,
            'limite_gauche_deg': 30, 'limite_droite_deg': -30,
            'distance_max_m': 1.2, 'duree_max_s': 5.0,
            'derive_max_m': 0.15, 'derive_cap_deg': 10.0, 'cap_max_deg': 110.0,
        })
        p = self.reglages
        self.empattement = empattement(section(yaml.safe_load(self.yaml_profil), 'navigation'))
        if not (0 < p['seuil_plateau_deg'] < 1 and
                p['tolerance_mesures_deg'] > 0 and
                -30 <= p['limite_droite_deg'] < 0 < p['limite_gauche_deg'] <= 30):
            raise ValueError('Seuil, tolérance ou limites de direction invalides')
        if not (0 < p['derive_max_m'] < p['distance_max_m'] and
                0 < p['derive_cap_deg'] < p['cap_max_deg'] <= 180):
            raise ValueError('Vérifier les seuils de dérive et le cap maximal')
        # Laisser au retour une zone de mesure avant de couper la traction.
        self.freinage_retour = (p['vitesse'] * p['latence_arriere_s'] +
                                p['vitesse']**2 / (2 * p['deceleration_arriere_m_s2']))
        self.distance_aller = DISTANCE_DEPART_M + DISTANCE_MESURE_M + self.freinage_retour
        if self.distance_aller + self.reserve_arret(p['vitesse'], 'avant') >= p['distance_max_m']:
            raise ValueError('Distance insuffisante pour un aller-retour à cette vitesse')
        self.pose = Trajectoire()
        self.clavier = clavier
        self.balayages = {}
        self.cote = 'gauche'
        self.cote_en_cours = None
        self.resultats = {}
        self.sauvegarde = False
        self.initial = None
        self.restauration = False
        self.pause = False
        self.create_service(Trigger, '~/enregistrer', self.enregistrer)
        self.get_logger().info(
            f"Plateau {p['seuil_plateau_deg']:g}° par pas, tolérance entre mesures {p['tolerance_mesures_deg']:g}°. "
            f"Empattement {self.empattement} m. Entrée pour lancer les allers-retours ou faire une pause. "
            "Repositionner après arrêt. q pour valider les deux côtés, Ctrl+C pour annuler.")

    def preparer_passage(self, now, response):
        if 'angle_max_gauche_deg' not in self.profil['parametres']:
            response.message = 'Mettre à jour le bridge et le firmware avant cet essai'
            return response
        if not self.balayages:
            centre = self.profil['parametres']['direction_centre_deg']
            if not self.reglages['limite_droite_deg'] < centre < self.reglages['limite_gauche_deg']:
                response.message = 'Limites incompatibles avec le centre'
                return response
            try:
                self.balayages = {
                    cote: Balayage(centre, self.reglages[f'limite_{cote}_deg'],
                                   self.reglages['seuil_plateau_deg'],
                                   butee=self.profil['parametres'][f'direction_{cote}_deg'],
                                   marge=self.reglages['marge_depart_deg'],
                                   tolerance_mesures_deg=self.reglages['tolerance_mesures_deg'])
                    for cote in ('gauche', 'droite')
                }
            except ValueError as exc:
                response.message = str(exc)
                return response
        if len(self.resultats) == 4:
            response.message = 'Mesures terminées, q pour enregistrer'
            return response
        if self.initial is not None:
            # Le profil acquitté est conservé pendant les deux balayages.
            self.demarrer_biais(now)
        else:
            if not self.modifier_profil.service_is_ready():
                response.message = 'Service du bridge indisponible'
                return response
            self.pose = Trajectoire()
            self.choisir_sens(False)
            # Identité sur toute la plage autorisée, sans toucher à la propulsion.
            identite = {'direction_centre_deg': 0, 'direction_offset_avant_deg': 0.0,
                        'direction_offset_arriere_deg': 0.0}
            for cote in ('gauche', 'droite'):
                limite = self.reglages[f'limite_{cote}_deg']
                identite[f'direction_{cote}_deg'] = limite
                identite[f'angle_max_{cote}_deg'] = float(limite)
            self.initial = {k: self.profil['parametres'][k] for k in identite}
            self.demander_profil(identite, now, temporaire=True)
        response.success = True
        response.message = f'{self.cote}, servo {self.balayages[self.cote].position:+d}°'
        return response

    def choisir_sens(self, arriere):
        self.arriere = arriere
        self.sens = 'arriere' if arriere else 'avant'
        self.vitesse = self.reglages['vitesse'] * (-1 if arriere else 1)

    def enchainer(self, arriere):
        # Réutiliser les contrôles d'armement avant chaque départ automatique.
        self.choisir_sens(arriere)
        reponse = self.armer(None, Trigger.Response())
        if not reponse.success:
            self.get_logger().warn(f'Séquence suspendue : {reponse.message}')
            self.restaurer()

    def restaurer(self):
        # Ne pas laisser le dernier angle actif lors du changement de profil.
        super().publier(0.0, 0.0)
        self.restauration = True
        self.demander_profil(self.initial, time.monotonic(), temporaire=False)

    def demarrer_biais(self, now):
        # Appelé après confirmation du service ET du profil publié par le bridge.
        if self.restauration:
            self.restauration = False
            self.initial = None
            self.cote_en_cours = None
            self.etat = 'attente'
            self.choisir_sens(False)
            self.get_logger().info('Profil initial restauré. ' + (
                'q pour enregistrer.' if len(self.resultats) == 4 else
                f'Replacer la voiture au départ puis Entrée pour reprendre à {self.cote}.'))
            return
        if self.pause:
            self.pause = False
            self.restaurer()
            return
        if self.sauvegarde:
            self.ecrire()
            return
        if not self.arriere:
            # Reporter la composante longitudinale du résidu du cycle précédent.
            self.residu = self.pose.x * math.cos(self.pose.cap) + self.pose.y * math.sin(self.pose.cap)
        nouveau_cote = self.cote_en_cours != self.cote
        self.cote_en_cours = self.cote
        self.etat = 'biais'
        self.fin_centrage = now + (0.35 if nouveau_cote else 0.0)
        self.debut_biais = self.fin_centrage + 0.30
        self.gyro_repos.clear()
        self.get_logger().info(f'{self.sens}, {self.cote}, servo {self.balayages[self.cote].position:+d}°. '
                               'Stabilisation puis mesure du biais pendant 2 s avant le départ automatique.')

    def mesurer_biais(self, now):
        # Maintenir la commande à 0 m/s pendant le biais pour éviter le recentrage
        # par le watchdog entre les deux branches ou deux pas du même côté.
        if now < self.debut_biais:
            self.gyro_repos.clear()
        super().mesurer_biais(now)
        if self.etat == 'biais':
            angle = 0.0 if now < self.fin_centrage else math.radians(self.balayages[self.cote].position)
            self.publier(0.0, angle)

    def telemetrie(self, msg):
        avant, reception, distance = self.mesure, self.reception, self.distance_parcourue
        super().telemetrie(msg)
        if self.etat not in ('palier', 'arret'):
            return
        if (not self.frais(reception, self.reception) or not avant.imu_valid or not msg.imu_valid
                or not all(map(math.isfinite, (avant.yaw_rate_rad_s, msg.yaw_rate_rad_s,
                                               avant.speed_m_s, msg.speed_m_s)))):
            self.raison = 'odométrie interrompue'
            return
        ds = self.distance_parcourue - distance
        if ds > 0:
            dt = self.reception - max(self.debut, reception)
            rotation = ((avant.yaw_rate_rad_s + msg.yaw_rate_rad_s) / 2 - self.biais_gyro) * dt
            # Pendant l’arrêt à consigne nulle, conserver le sens du passage.
            self.pose.avancer(-ds if self.arriere else ds, rotation)
            if abs(math.degrees(self.pose.cap)) >= self.reglages['cap_max_deg']:
                self.raison = 'cap maximal'

    def publier(self, vitesse, angle=0.0):
        if self.etat in ('palier', 'arret'):
            angle = math.radians(self.balayages[self.cote].position)
        super().publier(vitesse, angle)

    def interrompre(self, raison):
        # La boucle de signaux sort dès le retour en attente. Laisser finir
        # l'arrêt puis la transaction de restauration, même pendant le biais.
        if self.initial is not None:
            self.demander_pause()
        else:
            super().interrompre(raison)

    def demander_pause(self):
        if self.etat == 'palier':
            self.lancer_arret('pause', time.monotonic())
        elif self.etat in ('attente', 'biais') and self.initial is not None:
            self.restaurer()
        elif self.etat == 'arret':
            self.raison = 'pause'
        elif self.etat == 'application' and not self.restauration and not self.sauvegarde:
            self.pause = True

    def arreter(self, request, response):
        self.demander_pause()
        response.success = True
        response.message = 'Attendre la confirmation de l’arrêt avant de repositionner'
        return response

    def cycle(self):
        if self.clavier is not None and select.select([self.clavier], [], [], 0)[0]:
            touches = os.read(self.clavier, 32)
            if b'q' in touches or b'\n' in touches or b'\r' in touches:
                action = self.arreter
                if self.etat == 'attente':
                    action = self.enregistrer if b'q' in touches else self.armer
                self.get_logger().info(action(None, Trigger.Response()).message)
        if self.etat != 'palier':
            mesure_biais = self.etat == 'biais'
            super().cycle()
            if mesure_biais and self.etat == 'attente':  # biais rejeté
                self.restaurer()
            return
        now = time.monotonic()
        raison = self.raison or self.motif_arret(now)
        vitesse = max(abs(self.vitesse), abs(self.mesure.speed_m_s))
        if not raison and now - self.debut >= self.reglages['duree_max_s']:
            raison = 'durée maximale'
        reserve = self.reserve_arret(vitesse, self.sens)
        if not raison and self.distance_parcourue + reserve >= self.reglages['distance_max_m']:
            raison = 'distance maximale'
        if not raison and self.arriere:
            if self.distance_parcourue >= self.cible_retour - self.freinage_retour:
                raison = 'fin de passage'
        elif not raison and self.distance_parcourue >= self.distance_aller and self.distance_mesuree >= DISTANCE_MESURE_M:
            raison = 'fin de passage'
        if raison:
            if self.arriere:
                self.distance_coupure = self.distance_parcourue
            self.lancer_arret(raison, now)
        else:
            self.publier(self.vitesse)

    def fin_passage(self):
        if self.annule:
            return
        self.etat = 'attente'
        if self.raison != 'fin de passage' or self.distance_parcourue > self.reglages['distance_max_m']:
            self.restaurer()
            self.get_logger().warn(f'Paire écartée ({self.raison}). Reprendre après repositionnement.')
            return
        p = self.reglages
        if not self.arriere:
            self.angle_aller = angle_equivalent(self.empattement, self.rotation_rad, self.distance_mesuree)
            self.cible_retour = self.distance_parcourue + self.residu
            if not self.freinage_retour < self.cible_retour < p['distance_max_m']:
                self.get_logger().warn('Distance de retour incompatible avec la zone disponible.')
                self.restaurer()
                return
            self.enchainer(True)
            return

        # La roue libre arrière varie selon le sol. Adapter la prochaine coupure.
        roue_libre = self.distance_parcourue - self.distance_coupure
        self.freinage_retour = min(self.distance_aller / 2, max(0.0, roue_libre))
        diagnostic = 'indisponible'
        if self.distance_mesuree >= DISTANCE_MESURE_M:
            retour = angle_equivalent(self.empattement, -self.rotation_rad, self.distance_mesuree)
            diagnostic = f'{retour:+.2f}°'
        essai = self.balayages[self.cote]
        self.get_logger().info(
            f'{self.cote} servo {essai.position:+d}° | AV {self.angle_aller:+.2f}°, AR {diagnostic} | '
            f'x {self.pose.x:+.2f} m, y {self.pose.y:+.2f} m, cap {math.degrees(self.pose.cap):+.1f}°')
        repetition = bool(essai.mesures)
        try:
            essai.mesurer(self.angle_aller)
        except ValueError as exc:
            essai.recommencer()
            self.get_logger().error(f'{exc}. Reprendre le côté {self.cote} depuis le début. '
                                    'Les côtés terminés sont conservés en mémoire. YAML inchangé.')
            self.restaurer()
            return
        if essai.resultat:
            position, angle = essai.resultat
            self.resultats[f'direction_{self.cote}_deg'] = position
            self.resultats[f'angle_max_{self.cote}_deg'] = angle
            if essai.plafonne:
                self.get_logger().warn('Limite de sécurité atteinte, butée mécanique non démontrée.')
            self.get_logger().info(f'=== {self.cote.upper()} TERMINÉE === '
                                   f'Servo {position:+d}°, véhicule {angle:+.1f}°. Résultat conservé en mémoire.')
            if self.cote == 'droite':
                self.restaurer()
                self.get_logger().info(f'DEUX CÔTÉS TERMINÉS. {self.resultats}. Attendre la restauration avant de valider.')
                return
            self.cote = 'droite'
        elif essai.retour:
            self.get_logger().info('Plateau dès le départ. Retour par pas de 1° vers le centre.')
        elif len(essai.mesures) == 2:
            self.get_logger().info('Mesures divergentes. Troisième passage au même angle pour la médiane.')
        elif essai.mesures:
            self.get_logger().info('Confirmation au même angle, sans augmenter le braquage.')
        elif repetition:
            self.get_logger().info(f'Plateau non confirmé. Poursuite à {essai.position:+d}°.')
        if self.pose.derive(p['derive_max_m'], p['derive_cap_deg']):
            self.get_logger().warn(f'PAUSE DE REPOSITIONNEMENT. Paire conservée. '
                                   f'Reprise à {self.cote} après repositionnement.')
            self.restaurer()
            return
        if essai.resultat:
            self.get_logger().info('Passage automatique à droite après recentrage.')
        self.enchainer(False)

    def enregistrer(self, request, response):
        now = time.monotonic()
        if (self.etat != 'attente' or len(self.resultats) != 4 or self.motif_arret(now)
                or self.mesure.speed_m_s != 0 or not self.mesure.speed_sign_confirmed):
            response.message = 'Deux côtés terminés, profil stable et immobilité confirmée nécessaires'
            return response
        if not self.modifier_profil.service_is_ready():
            response.message = 'Service du bridge indisponible'
            return response
        self.sauvegarde = True
        if all(self.profil['parametres'][k] == v for k, v in self.resultats.items()):
            self.ecrire()
        else:
            self.demander_profil(self.resultats, now)
        response.success = True
        response.message = 'Validation demandée. Vérifier le résultat dans le journal.'
        return response

    def ecrire(self):
        self.etat = 'termine'
        try:
            ecrire_parametres_profil(self.chemin_profil, self.yaml_profil, self.resultats)
        except (OSError, ValueError, yaml.YAMLError) as exc:
            self.get_logger().error(f'Profil actif, écriture YAML refusée : {exc}')
            return
        self.get_logger().info(f'Calibration enregistrée dans {self.chemin_profil}')


if __name__ == '__main__':
    lancer_interactif(CalibrationDirectionMax)
