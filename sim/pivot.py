"""Décision de rotation du G1 vers le visiteur (borne2life, phases 1 et 2).

Module pur : aucun accès au robot. À chaque pas on lui donne ce que voit la caméra
et l'orientation du robot ; il rend le regard, l'angle de la taille et la vitesse
de pivot. Le même code servira en simulation puis, plus tard, sur le robot.

Conventions : angles en radians, positifs vers la gauche du robot (sens trigonométrique).
`lacet` = orientation du bassin par rapport à sa position de départ (face à l'entrée).
"""
from dataclasses import dataclass, field
import math


@dataclass
class Reglages:
    pivot_actif: bool = True          # False : seulement le regard et la taille (phase 1)
    champ_camera: float = math.radians(80)   # champ horizontal de la caméra de tête
    taille_max: float = math.radians(25)     # rotation de la taille, pieds fixes
    seuil_pivot: float = math.radians(25)    # au-delà (après la taille), on pense à pivoter
    attente_pivot: float = 1.5        # s : le visiteur doit rester sur le côté ce temps-là
    vitesse: float = 0.3              # rad/s, rotation des pieds
    arrivee: float = math.radians(6)  # précision visée en fin de pivot
    lacet_max: float = math.radians(45)      # jamais plus loin de la position de départ
    distance_min: float = 0.8         # m : personne plus près -> aucun pivot
    retour_apres: float = 20.0        # s sans visiteur -> retour face à l'entrée
    lissage_taille: float = 2.5       # rad/s max pour la taille


@dataclass
class Visiteur:
    angle: float        # direction du visage dans l'image de la tête (rad, + à gauche)
    distance: float     # m, estimée d'après la taille du visage


@dataclass
class Commande:
    regard: float = 0.0       # direction du regard (yeux OLED), relative à la tête
    taille: float = 0.0       # consigne de la taille (waist yaw), relative au bassin
    vitesse_pivot: float = 0.0  # rad/s envoyé à LocoClient.Move(0, 0, vitesse)
    etat: str = 'repos'


@dataclass
class Pivot:
    r: Reglages = field(default_factory=Reglages)
    taille: float = 0.0
    _cote_depuis: float = 0.0
    _sans_visiteur: float = 0.0
    _en_pivot: bool = False
    _cible_lacet: float = 0.0

    def pas(self, dt, visiteurs, lacet, bloque=False):
        """visiteurs : liste de Visiteur vus par la caméra de tête.
        lacet : orientation actuelle du bassin. bloque : télécommande, geste, appel... -> pas de pivot."""
        r, c = self.r, Commande()
        vus = [v for v in visiteurs if abs(v.angle) <= r.champ_camera / 2]
        cible = min(vus, key=lambda v: v.distance) if vus else None

        if cible is None:
            self._sans_visiteur += dt
            self._cote_depuis = 0.0
            consigne_taille = 0.0
            if self._sans_visiteur >= r.retour_apres and abs(lacet) > r.arrivee and not bloque and r.pivot_actif:
                self._en_pivot, self._cible_lacet = True, 0.0
            c.etat = 'retour' if self._en_pivot else 'repos'
        else:
            self._sans_visiteur = 0.0
            # direction du visiteur par rapport au bassin = tête (taille) + angle dans l'image
            direction = self.taille + cible.angle
            c.regard = cible.angle
            consigne_taille = max(-r.taille_max, min(r.taille_max, direction))
            reste = direction - consigne_taille            # ce que la taille ne peut pas rattraper
            trop_pres = cible.distance < r.distance_min
            if abs(direction) > r.seuil_pivot and not trop_pres:
                self._cote_depuis += dt
            else:
                self._cote_depuis = 0.0
            if (r.pivot_actif and not self._en_pivot and not bloque and not trop_pres
                    and self._cote_depuis >= r.attente_pivot and abs(reste) > 0):
                self._en_pivot = True
                self._cible_lacet = max(-r.lacet_max, min(r.lacet_max, lacet + direction))
            if trop_pres:
                self._en_pivot = False
            c.etat = 'pivot' if self._en_pivot else ('trop près' if trop_pres else 'suit du regard')

        if bloque:
            self._en_pivot = False
            c.etat = 'bloqué'

        if self._en_pivot:
            ecart = self._cible_lacet - lacet
            if abs(ecart) <= r.arrivee or abs(lacet) >= r.lacet_max and ecart * lacet > 0:
                self._en_pivot = False
                self._cote_depuis = 0.0
            else:
                # la taille continue de viser le visiteur : elle revient d'elle-même
                # dans l'axe à mesure que le bassin tourne vers lui
                c.vitesse_pivot = math.copysign(r.vitesse, ecart)

        pas_max = r.lissage_taille * dt
        self.taille += max(-pas_max, min(pas_max, consigne_taille - self.taille))
        c.taille = self.taille
        return c
