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
    trop_pres: float = 0.8                   # m : quelqu'un plus près, on ne tourne plus...
    repart: float = 1.0                      # m : ...et on ne repart qu'une fois qu'il est au-delà (pas d'à-coups)
    retour_apres: float = 5.0                # s sans personne -> retour face à l'entrée (None : jamais)


def ramener(a):
    """Angle ramené entre -pi et +pi."""
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class Visiteur:
    angle: float        # direction du visage dans l'image (rad, + à gauche)
    distance: float     # m, estimée d'après la taille du visage


@dataclass
class Pivot:
    r: Reglages = field(default_factory=Reglages)
    tourne: bool = False
    bloque: bool = False         # quelqu'un est (encore) trop près
    revient: bool = False        # en train de revenir face à l'entrée
    seul_depuis: float = 0.0

    def pas(self, visiteurs, lacet=None, dt=0.05):
        """Rend (vitesse de rotation, état).

        lacet : orientation du robot par rapport à l'entrée (rad, + à gauche), mesurée par la
        centrale du robot ; 0 = face à l'entrée. Sans lacet, pas de retour face à l'entrée.
        dt : temps depuis l'appel précédent (s).
        """
        vus = [v for v in visiteurs if abs(v.angle) <= self.r.champ_camera / 2]
        if not vus:
            self.tourne = self.bloque = False
            self.seul_depuis += dt
            if lacet is not None and self.r.retour_apres is not None and self.seul_depuis >= self.r.retour_apres:
                ecart = ramener(-lacet)
                seuil = self.r.arret if self.revient else self.r.zone_morte
                self.revient = abs(ecart) > seuil
                if self.revient:
                    return math.copysign(self.r.vitesse, ecart), "revient face à l'entrée"
            return 0.0, 'personne'
        self.seul_depuis = 0.0
        self.revient = False
        cible = min(vus, key=lambda v: v.distance)       # le plus proche
        # seuil de distance à deux niveaux : stop sous 0,8 m, repart seulement au-delà de 1 m
        self.bloque = cible.distance < (self.r.repart if self.bloque else self.r.trop_pres)
        if self.bloque:
            self.tourne = False
            return 0.0, 'trop près, ne tourne pas'
        # démarre au-delà de la zone morte, s'arrête seulement une fois bien en face :
        # pas de va-et-vient quand le visiteur est pile à la limite
        seuil = self.r.arret if self.tourne else self.r.zone_morte
        self.tourne = abs(cible.angle) > seuil
        if not self.tourne:
            return 0.0, 'en face'
        return math.copysign(self.r.vitesse, cible.angle), 'se tourne'


# ---------------------------------------------------------------------------
# Phase 1 : seul le torse tourne, les pieds ne bougent pas.

@dataclass
class ReglagesBuste:
    champ_camera: float = math.radians(80)
    zone_morte: float = math.radians(8)
    arret: float = math.radians(3)
    limite: float = math.radians(45)         # butée du torse de chaque côté
    vitesse: float = 0.5                     # rad/s, vitesse max du torse
    retour_apres: float = 3.0                # s sans personne -> retour face à l'entrée


@dataclass
class Buste:
    """La caméra est sur la tête, qui tourne avec le torse : les angles vus sont
    relatifs au torse. Rend l'angle de taille à viser (rad, + à gauche)."""
    r: ReglagesBuste = field(default_factory=ReglagesBuste)
    taille: float = 0.0
    tourne: bool = False
    seul_depuis: float = 0.0

    def _vers(self, cible, dt):
        ecart = cible - self.taille
        self.taille += max(-self.r.vitesse * dt, min(self.r.vitesse * dt, ecart))

    def pas(self, visiteurs, dt):
        """Rend (angle de taille, état)."""
        vus = [v for v in visiteurs if abs(v.angle) <= self.r.champ_camera / 2]
        if not vus:
            self.tourne = False
            self.seul_depuis += dt
            if self.seul_depuis >= self.r.retour_apres and self.taille != 0:
                self._vers(0.0, dt)
                return self.taille, 'revient face à l\'entrée'
            return self.taille, 'personne'
        self.seul_depuis = 0.0
        cible = min(vus, key=lambda v: v.distance)
        seuil = self.r.arret if self.tourne else self.r.zone_morte
        self.tourne = abs(cible.angle) > seuil
        if not self.tourne:
            return self.taille, 'en face'
        voulu = max(-self.r.limite, min(self.r.limite, self.taille + cible.angle))
        if abs(voulu - self.taille) < 1e-6:
            return self.taille, 'en butée'      # au-delà : c'est la phase 2 (pivoter)
        self._vers(voulu, dt)
        return self.taille, 'tourne le torse'
