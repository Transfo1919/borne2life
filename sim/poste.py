"""Retour au poste : le robot ne doit pas s'éloigner de l'endroit où on l'a posé.

À force de pivoter, la marche du G1 dérive (surtout vers l'arrière). Avec la position lue par la
caméra du plafond (barriere.py), on le ramène : au-delà de DEPART de son poste il marche vers lui,
sans changer d'orientation (la rotation reste celle du suivi des visages), et s'arrête à moins
d'ARRIVEE. Entre les deux, il ne bouge pas : pas de petits pas incessants.

Module pur, sans accès au robot. Sans position (caméra muette, marqueur caché), il ne fait rien.
"""
import math

import accueil

DEPART = 0.35        # m : au-delà, il revient
ARRIVEE = 0.12       # m : en deçà, il s'arrête
VITESSE = 0.25       # m/s : sous ~0,2 m/s la politique de marche piétine


class Poste:
    def __init__(self, x=0.0, y=0.0, depart=DEPART, arrivee=ARRIVEE, vitesse=VITESSE):
        self.x, self.y = x, y
        self.depart, self.arrivee, self.vitesse = depart, arrivee, vitesse
        self.actif = False

    def pas(self, position, cap):
        """Renvoie (vx, vy, raison) dans le repère du robot ; (0, 0, None) s'il n'a pas à bouger."""
        if position is None or cap is None:
            self.actif = False
            return 0.0, 0.0, None
        dx, dy = self.x - position[0], self.y - position[1]
        d = math.hypot(dx, dy)
        if d > self.depart:
            self.actif = True
        elif d < self.arrivee:
            self.actif = False
        if not self.actif:
            return 0.0, 0.0, None
        ux, uy = self.vitesse * dx / d, self.vitesse * dy / d          # dans la pièce
        c, s = math.cos(cap), math.sin(cap)
        return c * ux + s * uy, -s * ux + c * uy, f'revient à son poste ({d:.2f} m)'


def eloigne_des_limites(position, cap, vx, vy, pas=0.1):
    """Vrai si ce déplacement éloigne le robot de la limite la plus proche (permis même figé)."""
    c, s = math.cos(cap), math.sin(cap)
    n = math.hypot(vx, vy)
    if n < 1e-9:
        return False
    suivant = (position[0] + pas * (c * vx - s * vy) / n, position[1] + pas * (s * vx + c * vy) / n)
    return min(accueil.distances_limites(suivant).values()) > min(accueil.distances_limites(position).values())
