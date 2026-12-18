"""Recherche bornée d'une butée, indépendante de ROS."""

import math


def angle_equivalent(empattement, rotation, distance):
    if not all(map(math.isfinite, (empattement, rotation, distance))) or min(empattement, distance) <= 0:
        raise ValueError('Mesure géométrique invalide')
    return math.degrees(math.atan(empattement * rotation / distance))


class Balayage:
    """Un appel par passage validé. Ne jamais dépasser le premier plateau suspect."""

    def __init__(self, centre, limite, seuil, butee=None, marge=3):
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
        self.position = self.depart
        self.retour = False
        self.limite = limite
        self.seuil = seuil
        self.precedent = None
        self.confirmation = None
        self.resultat = None
        self.plafonne = False

    def retenir(self, position, valeur):
        if self.signe * valeur <= 0 or not 0 < abs(round(valeur, 1)) < 90:
            raise ValueError('Angle final incohérent avec le côté testé')
        self.resultat = position, round(valeur, 1)

    def mesurer(self, angle):
        if self.resultat is not None or not math.isfinite(angle):
            raise ValueError('Balayage terminé ou mesure invalide')
        gain = None if self.precedent is None else self.signe * (angle - self.precedent)
        if self.retour:
            # La première paire était déjà sur le plateau. Rechercher son bord intérieur.
            if gain < -self.seuil:
                self.retenir(self.position + self.signe, self.precedent)
            elif gain > self.seuil or self.position == self.centre:
                raise ValueError('Impossible de distinguer la butée du centre')
            else:
                self.precedent = angle
                self.position -= self.signe
            return
        if self.confirmation is not None:
            if abs(angle - self.confirmation) > self.seuil:
                raise ValueError('Confirmation instable, aucun pas supplémentaire')
            if abs(gain) <= self.seuil and abs(self.confirmation - self.precedent) <= self.seuil:
                position, valeur = self.position - self.signe, self.precedent
                if position == self.depart:
                    self.retour = True
                    self.confirmation = None
                    self.position = position - self.signe
                    return
            elif (self.position == self.limite and gain > self.seuil and
                  self.signe * (self.confirmation - self.precedent) > self.seuil):
                # La limite autorisée est atteinte sans démontrer une butée mécanique.
                position, valeur = self.position, (self.confirmation + angle) / 2
                self.plafonne = True
            else:
                raise ValueError('Réponse non monotone ou plateau non confirmé')
            self.retenir(position, valeur)
        elif self.position == self.limite or (gain is not None and gain <= self.seuil):
            self.confirmation = angle
        else:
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
