"""Sélection des offsets de direction, indépendante de ROS."""

from collections import deque
import math
from statistics import median


def meilleur_offset(mesures, reference):
    mesures_utiles = {offset: scores for offset, scores in mesures.items() if scores}
    if not mesures_utiles:
        return None
    return min(mesures_utiles, key=lambda offset: (
        median(map(abs, mesures_utiles[offset])), abs(offset - reference)
    ))


def prochain_offset(mesures, reference, pas_deg, rejetes, tolerance):
    """Affiner sur la grille en dixièmes, sans répéter un offset déjà mesuré."""
    origine = round(reference * 10)
    pas = round(pas_deg * 10)
    signes = {
        round(offset * 10): median(scores) if min(scores) * max(scores) >= 0 else 0.0
        for offset, scores in mesures.items() if scores
    }
    # Un essai interrompu donne une borne de signe, jamais un gagnant.
    for offset, score in rejetes.items():
        signes[round(offset * 10)] = score if score is not None else 0.0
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
    # Si la dérive diminue au bord de la plage sans changer de signe,
    # élargir d'un degré avant de chercher un dixième près du bord.
    if len(limites) >= 2 and abs(signes[meilleur]) > tolerance:
        for bord, interieur, direction in ((limites[0], limites[1], -1),
                                            (limites[-1], limites[-2], 1)):
            candidat = bord + 10 * direction
            if (meilleur == bord and signes[bord] * signes[interieur] > 0
                    and abs(signes[bord]) < abs(signes[interieur])
                    and -250 <= candidat <= 250):
                return candidat / 10

    voisins = [offset for offset in (meilleur - pas, meilleur + pas)
               if -250 <= offset <= 250 and offset not in signes]
    return min(voisins, key=lambda offset: abs(offset - origine)) / 10 if voisins else None


class SerieDirection:
    def __init__(self, sens, reference, reglages, *, candidats=None):
        self.champ = f'direction_offset_{sens}_deg'
        self.reference = reference
        explicites = candidats is not None
        if not explicites:
            candidats = list(dict.fromkeys([reference] + [
                round(reference + variation, 1) for variation in reglages['variations_deg']
            ]))
        if (not candidats or any(not math.isfinite(offset) or not -25 <= offset <= 25 or
                                 not math.isclose(offset, round(offset, 1), abs_tol=1e-9)
                                 for offset in candidats) or len(set(candidats)) != len(candidats)):
            raise ValueError(f'Offsets candidats invalides ou dupliqués pour la marche {sens}')
        self.rejetes = {}
        self.mesures = {offset: [] for offset in candidats}
        self.passages = deque(candidats * reglages['repetitions'])
        self.verifications = []
        self.phase = 'comparaison'
        self.essais_fins_restants = 0 if explicites else reglages['raffinements']
        self.pas_fin = reglages['pas_fin_deg']
        self.tolerance = reglages['tolerance_deg_par_m']
        self.repetitions = reglages['repetitions']

    def meilleur(self):
        return meilleur_offset(self.mesures, self.reference)

    def ajouter(self, score, repetitions_verification, *, rejet=False):
        offset = self.passages.popleft()
        if rejet:
            self.rejetes[offset] = score
            self.mesures.pop(offset, None)
            self.passages = deque(x for x in self.passages if x != offset)
            self.verifications.clear()
        elif self.phase == 'verification':
            self.verifications.append(score)
            if not self.passages:
                self.phase = 'terminee'
            return None
        else:
            self.mesures[offset].append(score)
        if self.passages:
            return None
        meilleur = self.meilleur()
        if meilleur is None:
            self.phase = 'echec'
            return None
        if self.essais_fins_restants and self.phase != 'verification':
            candidat = prochain_offset(
                self.mesures, self.reference, self.pas_fin, self.rejetes, self.tolerance)
            if candidat is not None:
                self.essais_fins_restants -= 1
                self.phase = 'raffinement'
                self.mesures[candidat] = []
                self.passages.extend([candidat] * self.repetitions)
                return candidat
        self.phase = 'verification'
        self.passages.extend([meilleur] * repetitions_verification)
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
