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
    arret: float = math.radians(3)           # une fois lancé, on tourne jusqu'à être bien en face
    vitesse: float = 0.3                     # rad/s


@dataclass
class Visiteur:
    angle: float        # direction du visage dans l'image (rad, + à gauche)
    distance: float     # m, estimée d'après la taille du visage


@dataclass
class Pivot:
    r: Reglages = field(default_factory=Reglages)
    tourne: bool = False

    def pas(self, visiteurs):
        """Rend (vitesse de rotation, état)."""
        vus = [v for v in visiteurs if abs(v.angle) <= self.r.champ_camera / 2]
        if not vus:
            self.tourne = False
            return 0.0, 'personne'
        cible = min(vus, key=lambda v: v.distance)       # le plus proche
        # démarre au-delà de la zone morte, s'arrête seulement une fois bien en face :
        # pas de va-et-vient quand le visiteur est pile à la limite
        seuil = self.r.arret if self.tourne else self.r.zone_morte
        self.tourne = abs(cible.angle) > seuil
        if not self.tourne:
            return 0.0, 'en face'
        return math.copysign(self.r.vitesse, cible.angle), 'se tourne'
