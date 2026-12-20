"""Recherche bornée d'une butée, indépendante de ROS."""

import math
from statistics import median


def angle_equivalent(empattement, rotation, distance):
    if not all(map(math.isfinite, (empattement, rotation, distance))) or min(empattement, distance) <= 0:
        raise ValueError('Mesure géométrique invalide')
    return math.degrees(math.atan(empattement * rotation / distance))


class Balayage:
    """Un appel par passage validé. Confirmer tout plateau suspect avant de progresser."""

    def __init__(self, centre, limite, seuil, butee=None, marge=3, *, tolerance_mesures_deg=0.6):
        if not -30 <= limite <= 30 or abs(limite - centre) < 2 or not 0 < seuil < 1:
            raise ValueError('Vérifier les limites servo et le seuil du plateau')
        self.signe = 1 if limite > centre else -1
        if type(marge) is not int or marge < 1:
            raise ValueError('La marge de départ doit être un nombre entier positif')
        self.centre = centre
        amplitude = abs(limite - centre)
        if butee is not None:
            amplitude = min(amplitude, self.signe * (butee - centre))
        self.depart = centre + self.signe * (max(1, amplitude - marge) if butee is not None else 1)
        self.limite = limite
        if not math.isfinite(tolerance_mesures_deg) or tolerance_mesures_deg <= 0:
            raise ValueError('La tolérance de répétabilité doit être positive et finie')
        self.tolerance_mesures_deg = tolerance_mesures_deg
        self.seuil = seuil
        self.recommencer()

    def recommencer(self):
        self.position = self.depart
        self.retour = False
        self.precedent = None
        self.mesures = []
        self.resultat = None
        self.plafonne = False

    def retenir(self, position, valeur):
        if self.signe * valeur <= 0 or not 0 < abs(round(valeur, 1)) < 90:
            raise ValueError('Angle final incohérent avec le côté testé')
        self.resultat = position, round(valeur, 1)

    def mesurer(self, angle):
        if self.resultat is not None or not math.isfinite(angle):
            raise ValueError('Balayage terminé ou mesure invalide')
        # Éviter qu’un gain de 0,30° dépasse le seuil par arrondi binaire.
        def gain(valeur):
            return round(self.signe * (valeur - self.precedent), 10)

        if self.retour:
            if gain(angle) < -self.seuil:
                self.retenir(self.position + self.signe, self.precedent)
            elif gain(angle) > self.seuil or self.position == self.centre:
                raise ValueError('Impossible de distinguer la butée du centre')
            else:
                self.precedent = angle
                self.position -= self.signe
            return

        if not self.mesures:
            if self.position == self.limite or (self.precedent is not None and gain(angle) <= self.seuil):
                self.mesures.append(angle)
                return
        else:
            self.mesures.append(angle)
            valeurs = sorted(self.mesures)
            ecart_min = min(round(b - a, 10) for a, b in zip(valeurs, valeurs[1:]))
            if ecart_min > self.tolerance_mesures_deg:
                if len(valeurs) == 2:
                    return  # Troisième aller-retour à la même position.
                raise ValueError(f'Trois mesures sans paire cohérente (écart minimal {ecart_min:.3f}°, '
                                 f'tolérance {self.tolerance_mesures_deg:g}°)')
            angle = median(valeurs)
            self.mesures.clear()
            if gain(angle) < -self.seuil:
                raise ValueError('Recul du braquage confirmé')
            if gain(angle) <= self.seuil:
                position = self.position - self.signe
                if position == self.depart:
                    self.retour = True
                    self.position = position - self.signe
                else:
                    self.retenir(position, self.precedent)
                return
            if self.position == self.limite:
                self.retenir(self.position, angle)
                self.plafonne = True
                return

        self.precedent = angle
        self.position += self.signe


class Trajectoire:
    """Pose relative à la dernière mise en place, en mètres et radians."""

    def __init__(self):
        self.x = self.y = self.cap = 0.0

    def avancer(self, distance_signee, rotation):
        milieu = self.cap + rotation / 2
        self.x += distance_signee * math.cos(milieu)
        self.y += distance_signee * math.sin(milieu)
        self.cap += rotation

    def derive(self, rayon_m, cap_deg):
        return math.hypot(self.x, self.y) >= rayon_m or abs(math.degrees(self.cap)) >= cap_deg
