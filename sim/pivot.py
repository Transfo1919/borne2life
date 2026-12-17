"""borne2life : le robot voit quelqu'un dans son champ de vision, il se tourne vers lui.

Module pur : aucun accès au robot. À chaque pas on lui donne les visages vus par la
caméra ; il rend la vitesse de rotation à envoyer, la même consigne que le stick de
rotation de la télécommande (LocoClient.Move(0, 0, vitesse), robot en mode actif).

Angles en radians, positifs vers la gauche du robot.
"""
from dataclasses import dataclass, field
import math


@dataclass
class Reglages:
    champ_camera: float = math.radians(80)   # ce que la caméra voit
    zone_morte: float = math.radians(8)      # visiteur assez centré : on ne bouge pas
    vitesse: float = 0.3                     # rad/s


@dataclass
class Visiteur:
    angle: float        # direction du visage dans l'image (rad, + à gauche)
    distance: float     # m, estimée d'après la taille du visage


@dataclass
class Pivot:
    r: Reglages = field(default_factory=Reglages)

    def pas(self, visiteurs):
        """Rend (vitesse de rotation, état)."""
        vus = [v for v in visiteurs if abs(v.angle) <= self.r.champ_camera / 2]
        if not vus:
            return 0.0, 'personne'
        cible = min(vus, key=lambda v: v.distance)       # le plus proche
        if abs(cible.angle) <= self.r.zone_morte:
            return 0.0, 'en face'
        return math.copysign(self.r.vitesse, cible.angle), 'se tourne'
