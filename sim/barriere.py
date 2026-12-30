"""Barrière invisible : le robot ne doit jamais s'approcher des limites (couloir, escalier).

Module pur, sans accès au robot. Chaîne :
  image de la caméra du plafond -> marqueur AprilTag sur la tête du robot -> position du robot
  dans la pièce -> distance aux limites -> le robot a-t-il le droit de bouger ?

Les passants ne portent pas de marqueur : ils ne sont jamais pris pour le robot.
Tout ce qui est douteux fige le robot : pas d'image, marqueur caché, marqueur près d'une limite.
« Figé » veut dire : plus de consigne de marche (vitesse 0), le robot reste debout. Jamais Damp.
"""
import math
import time
from dataclasses import dataclass

import cv2
import numpy as np

import accueil


class Calibration:
    """Pixel de l'image -> point au sol, à la hauteur du marqueur (homographie).

    Sur le vrai robot : poser le marqueur, à hauteur de tête, sur 4 points marqués au sol, et noter
    le pixel où la caméra le voit. Dans le jumeau : on calcule ces 4 pixels avec le modèle de la caméra.
    """

    def __init__(self, pixels, points_sol):
        self.H = cv2.getPerspectiveTransform(np.float32(points_sol), np.float32(pixels))
        self.H_inv = np.linalg.inv(self.H)

    @classmethod
    def jumeau(cls):
        sol = [(-0.3, -2.8), (-0.3, 0.3), (1.8, 0.3), (1.8, -2.8)]
        z = accueil.HAUTEUR_MARQUEUR
        return cls(accueil.projeter([(x, y, z) for x, y in sol]), sol)

    def vers_sol(self, u, v):
        p = self.H_inv @ np.array([u, v, 1.0])
        return p[0] / p[2], p[1] / p[2]


class Detecteur:
    def __init__(self, ident=accueil.MARQUEUR_ID):
        dico = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        self.det = cv2.aruco.ArucoDetector(dico, cv2.aruco.DetectorParameters())
        self.ident = ident

    def chercher(self, image):
        """Renvoie (u, v, angle_image) du marqueur du robot, ou None."""
        gris = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        coins, ids, _ = self.det.detectMarkers(gris)
        if ids is None:
            return None
        for c, i in zip(coins, ids.flatten()):
            if i == self.ident:
                c = c.reshape(4, 2)
                u, v = c.mean(axis=0)
                haut = (c[0] + c[1]) / 2 - (c[3] + c[2]) / 2        # vers le haut du marqueur
                return float(u), float(v), math.atan2(-haut[1], haut[0])
        return None


def masquer(image):
    """Confidentialité : noircit la partie de l'image derrière le bureau d'accueil, avant tout traitement."""
    l, h = image.shape[1], image.shape[0]
    (u0, v0), (u1, v1) = accueil.projeter([(accueil.X_MASQUE, 3.0, 1.8), (accueil.X_MASQUE, -4.0, 1.8)],
                                          taille=(l, h))
    v = int(max(0, min(h, max(v0, v1))))
    image[v:, :] = 0
    return image


@dataclass
class Etat:
    bouge_permis: bool
    raison: str
    position: tuple = None          # (x, y) du robot dans la pièce, m
    cap: float = None               # direction du robot (rad), donnée par le marqueur
    distances: dict = None          # distance du robot à chaque limite


class Barriere:
    """Décide à chaque image.

    Marqueur absent de la dernière image : figé tout de suite (on ne roule jamais sur une position
    ancienne, c'est justement près des limites que le marqueur risque de sortir de l'image).
    PERTE : secondes sans aucune image avant de déclarer la caméra muette.
    """
    PERTE = 0.5

    def __init__(self, calibration=None, marge=accueil.MARGE, reprise=accueil.REPRISE):
        self.cal = calibration or Calibration.jumeau()
        self.det = Detecteur()
        self.marge, self.reprise = marge, reprise
        self.vu_a = None             # dernière fois que le marqueur a été vu
        self.image_a = None          # dernière image reçue
        self.trop_pres = False
        self.dernier = Etat(False, 'démarrage : pas encore vu le marqueur')

    def image(self, image, t=None):
        t = time.time() if t is None else t
        self.image_a = t
        r = self.det.chercher(masquer(image.copy()))
        if r is None:
            self.dernier = Etat(False, 'marqueur du robot caché ou introuvable', None, None, None)
            return self.dernier
        u, v, angle = r
        x, y = self.cal.vers_sol(u, v)
        # angle dans l'image (droite, haut) -> cap dans la pièce : haut de l'image = +x, droite = -y.
        # Le haut du marqueur est collé vers l'avant du robot.
        cap = math.atan2(math.sin(angle - math.pi / 2), math.cos(angle - math.pi / 2))
        self.vu_a = t
        d = accueil.distances_limites((x, y))
        proche = min(d, key=d.get)
        if self.trop_pres:
            self.trop_pres = d[proche] < self.reprise
        else:
            self.trop_pres = d[proche] < self.marge
        if self.trop_pres:
            self.dernier = Etat(False, f'trop près de la limite {proche} ({d[proche]:.2f} m)', (x, y), cap, d)
        else:
            self.dernier = Etat(True, f'dans la zone (limite {proche} à {d[proche]:.2f} m)', (x, y), cap, d)
        return self.dernier

    def etat(self, t=None):
        """À appeler aussi sans image : c'est ce qui détecte une caméra muette."""
        t = time.time() if t is None else t
        if self.image_a is None or t - self.image_a > self.PERTE:
            self.dernier = Etat(False, 'caméra du plafond muette', None, None, None)
        return self.dernier
