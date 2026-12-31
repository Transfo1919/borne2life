"""L'accueil de l'agence, pour le jumeau : murs, mobilier, limites, caméra au plafond, marqueur.

Tiré du plan docs/schemas/plan_accueil.drawio. Échelle ESTIMÉE (pas de mesures) : la pièce fait
environ 4 x 4,5 m, plafond à 2,5 m. À corriger avec les vraies cotes (constantes ci-dessous).

Repère du jumeau : le G1 est à l'origine, face à +x (vers l'escalier et l'entrée), +y à sa gauche.
Sur le plan (x vers la droite, y vers le bas, en pixels du dessin) : X = (py - 170) / 60, Y = (px - 340) / 60.
"""
import math

import numpy as np

ECHELLE = 60.0                  # pixels du plan par mètre (estimation)
PLAFOND = 2.5                   # m


def plan(px, py):
    """Point du plan (pixels) -> repère du jumeau (m)."""
    return (py - 170) / ECHELLE, (px - 340) / ECHELLE


# ---- pièce (repère du jumeau, m) ----
X_HAUT = plan(0, 0)[0]                 # mur derrière le bureau d'accueil
Y_GAUCHE = plan(163, 0)[1]             # mur de la table (côté droit du robot)
Y_DROITE = plan(403, 0)[1]             # mur de la porte (côté gauche du robot)
X_COULOIR = plan(0, 200)[0]            # haut de l'ouverture vers les bureaux
X_ESCALIER = plan(0, 270)[0]           # garde-corps de l'escalier
Y_FIN_GARDE_CORPS = plan(322, 0)[1]
PORTE = (plan(0, 213)[0], plan(0, 268)[0])   # X de la porte, dans le mur Y_DROITE

# ---- limites à ne jamais franchir : segments (nom, (x0, y0), (x1, y1)) ----
LIMITES = [
    ('couloir', (X_COULOIR, Y_GAUCHE), (X_ESCALIER, Y_GAUCHE)),
    ('escalier', (X_ESCALIER, Y_GAUCHE), (X_ESCALIER, Y_DROITE)),
]
MARGE = 0.5                     # m : le robot se fige si le marqueur passe à moins de MARGE d'une limite
REPRISE = 0.6                   # m : il ne repart qu'au-delà (évite le clignotement)

# ---- caméra au plafond ----
# Au-dessus de la zone du robot, regard vers le bas. Image : droite = droite du robot (-y), haut = +x.
CAMERA_POS = (0.7, -1.3, PLAFOND - 0.02)   # au-dessus du milieu de la zone, pour voir au-delà des deux limites
CAMERA_FOVY = 100.0          # objectif grand angle (vertical) : ~125° en diagonale (à vérifier sur la vraie caméra)
CAMERA_TAILLE = (1600, 1200)    # UXGA, la plus grande image d'une ESP32-CAM (OV2640)
CAMERA_HZ = 5

# ---- marqueur sur le dessus de la tête ----
MARQUEUR_ID = 0                 # AprilTag 36h11
MARQUEUR_COTE = 0.12            # m, bord noir compris
MARQUEUR_DANS_TORSE = (0.004, 0.0, 0.482)   # dessus de la tête, dans le repère torso_link
HAUTEUR_MARQUEUR = 1.33         # m au-dessus du sol, robot debout (plan de calibration)

# zone de l'image masquée (confidentialité) : tout ce qui est derrière le bureau d'accueil
X_MASQUE = plan(0, 100)[0]      # avant du bureau


def distance_segment(p, a, b):
    p, a, b = (np.asarray(v, float) for v in (p, a, b))
    ab = b - a
    u = 0.0 if not ab.any() else float(np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0, 1))
    return float(np.linalg.norm(p - (a + u * ab)))


def distances_limites(p):
    return {nom: distance_segment(p, a, b) for nom, a, b in LIMITES}


# ---- trajets de visiteurs dans la pièce (t, x, y) : x=None hors scène ----
ENTREE = (sum(PORTE) / 2, Y_DROITE + 0.6)          # juste dehors, devant la porte
DANS_ENTREE = (sum(PORTE) / 2, Y_DROITE - 0.4)
COULOIR_LOIN = ((X_COULOIR + X_ESCALIER) / 2, Y_GAUCHE - 1.5)
ESCALIER_BAS = (X_ESCALIER + 0.7, -1.0)


def _t(t, p):
    return (t, p[0], p[1])


DEVANT_BUREAU = (-0.25, 0.6)        # visiteur au guichet, à côté du robot (côté porte)
MILIEU = (0.9, 0.3)                  # milieu de la zone, devant le robot
HAUT_ESCALIER = (X_ESCALIER + 0.4, Y_FIN_GARDE_CORPS + 0.3)
SORTIE = (sum(PORTE) / 2, Y_DROITE + 1.2)


def _fin(t):
    return [(t + 0.02, None, None)]      # le visiteur disparaît (hors de la pièce)


# (durée, [liste de points par visiteur]) : tout part de la porte ou de l'escalier, rien ne traverse
# les murs ni le bureau. Le robot est en (0, 0), face à l'entrée (+x), le bureau derrière lui.
SCENARIOS_ACCUEIL = {
    # entre, vient au guichet à côté du robot, attend, repart par la porte
    'vient_a_l_accueil': (24, [[_t(0, ENTREE), _t(2.5, DANS_ENTREE), _t(5, MILIEU), _t(7.5, DEVANT_BUREAU),
                                _t(15, DEVANT_BUREAU), _t(17.5, MILIEU), _t(20, DANS_ENTREE), _t(22, SORTIE)] + _fin(22)]),
    # entre, salue le robot, part vers les bureaux en coupant la limite du couloir
    'vers_bureaux': (20, [[_t(0, ENTREE), _t(2.5, DANS_ENTREE), _t(5, (1.0, 0.0)), _t(9, (1.0, 0.0)),
                           _t(13, (1.1, Y_GAUCHE + 0.5)), _t(16, COULOIR_LOIN)] + _fin(16)]),
    # entre puis descend l'escalier par le haut des marches (après le garde-corps)
    'vers_escalier': (16, [[_t(0, ENTREE), _t(2.5, DANS_ENTREE), _t(5, (1.2, 0.1)), _t(7.5, HAUT_ESCALIER),
                            _t(11, ESCALIER_BAS)] + _fin(11)]),
    # monte l'escalier, traverse devant le robot et sort par la porte
    'monte_et_sort': (16, [[_t(0, ESCALIER_BAS), _t(3, HAUT_ESCALIER), _t(6, (1.2, -0.1)), _t(9, DANS_ENTREE),
                            _t(11, SORTIE)] + _fin(11)]),
    # un visiteur attend au guichet, un autre entre et part vers les bureaux
    'deux_visiteurs': (22, [[_t(0, DEVANT_BUREAU), _t(18, DEVANT_BUREAU), _t(20.5, DANS_ENTREE), _t(22, SORTIE)] + _fin(22),
                            [_t(0, SORTIE), _t(3, ENTREE), _t(5.5, DANS_ENTREE), _t(8, MILIEU), _t(11, MILIEU),
                             _t(15, (1.1, Y_GAUCHE + 0.5)), _t(18, COULOIR_LOIN)] + _fin(18)]),
    # quelqu'un vient tout contre le robot, entre lui et la caméra
    'colle_au_robot': (14, [[_t(0, ENTREE), _t(3, (0.8, -0.3)), _t(5, (0.25, -0.3)), _t(10, (0.25, -0.3)),
                             _t(12, ENTREE)] + _fin(12)]),
}


def ajouter(spec, mujoco):
    """Ajoute la pièce, les limites, la caméra et le marqueur au modèle du jumeau."""
    wb = spec.worldbody
    G = mujoco.mjtGeom

    def boite(nom, x0, x1, y0, y1, z0, z1, rgba, contact=True):
        g = wb.add_geom(name=nom, type=G.mjGEOM_BOX, size=[(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2],
                        pos=[(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], rgba=rgba)
        if not contact:
            g.contype = g.conaffinity = 0
        return g

    mur, ep, h = [0.92, 0.91, 0.88, 1], 0.08, 2.4
    boite('mur_haut', X_HAUT - ep, X_HAUT, Y_GAUCHE - ep, Y_DROITE + ep, 0, h, mur)
    boite('mur_table', X_HAUT, X_COULOIR, Y_GAUCHE - ep, Y_GAUCHE, 0, h, mur)
    boite('mur_porte_1', X_HAUT, PORTE[0], Y_DROITE, Y_DROITE + ep, 0, h, mur)
    boite('mur_porte_2', PORTE[1], X_ESCALIER + 1.0, Y_DROITE, Y_DROITE + ep, 0, h, mur)
    boite('mur_couloir', X_COULOIR - ep, X_COULOIR, Y_GAUCHE - 3.0, Y_GAUCHE, 0, h, mur)
    boite('garde_corps', X_ESCALIER, X_ESCALIER + 0.05, Y_GAUCHE - 3.0, Y_FIN_GARDE_CORPS, 0, 1.0, [0.3, 0.3, 0.32, 1])
    # escalier (visuel : marches qui descendent, dessinées en gris au niveau du sol)
    for k in range(10):
        y0 = Y_GAUCHE - 3.0 + k * (Y_FIN_GARDE_CORPS - Y_GAUCHE + 3.0) / 10
        boite(f'marche{k}', X_ESCALIER + 0.08, X_ESCALIER + 0.9, y0, y0 + 0.27, 0, 0.004,
              [0.55 + 0.03 * (k % 2), 0.55, 0.57, 1], contact=False)
    # mobilier
    bois = [0.72, 0.6, 0.45, 1]
    x0, y0 = plan(163, 45); x1, y1 = plan(212, 165)
    boite('table', x0, x1, y0, y1, 0, 0.75, bois)
    x0, y0 = plan(282, 100); x1, y1 = plan(388, 140)
    boite('bureau_accueil', x0, x1, y0, y1, 0, 1.05, bois)
    # personne de l'accueil (assise derrière le bureau, sans contact)
    xa, ya = plan(335, 45)
    wb.add_geom(name='accueil_corps', type=G.mjGEOM_CAPSULE, size=[0.18, 0.35, 0], pos=[xa, ya, 0.75],
                rgba=[0.3, 0.45, 0.6, 1], contype=0, conaffinity=0)
    wb.add_geom(name='accueil_tete', type=G.mjGEOM_SPHERE, size=[0.11, 0, 0], pos=[xa, ya, 1.3],
                rgba=[0.96, 0.8, 0.68, 1], contype=0, conaffinity=0)
    # limites (rouge) et marge (orange), peintes au sol
    for nom, a, b in LIMITES:
        boite(f'limite_{nom}', min(a[0], b[0]) - 0.025, max(a[0], b[0]) + 0.025,
              min(a[1], b[1]) - 0.025, max(a[1], b[1]) + 0.025, 0, 0.006, [0.85, 0.05, 0.1, 1], contact=False)
    boite('marge_couloir', X_COULOIR, X_ESCALIER - MARGE, Y_GAUCHE + MARGE - 0.012, Y_GAUCHE + MARGE + 0.012,
          0, 0.005, [0.95, 0.6, 0.1, 1], contact=False)
    boite('marge_escalier', X_ESCALIER - MARGE - 0.012, X_ESCALIER - MARGE + 0.012, Y_GAUCHE + MARGE, Y_DROITE,
          0, 0.005, [0.95, 0.6, 0.1, 1], contact=False)
    # caméra au plafond (boîtier visible + caméra MuJoCo)
    cx, cy, cz = CAMERA_POS
    boite('boitier_camera', cx - 0.04, cx + 0.04, cy - 0.04, cy + 0.04, cz, cz + 0.02, [0.1, 0.1, 0.1, 1], contact=False)
    c = wb.add_camera(name='plafond', pos=[cx, cy, cz], fovy=CAMERA_FOVY)
    c.quat = [0.7071068, 0, 0, -0.7071068]  # droite de l'image = -y, haut de l'image = +x, regard vers le bas
    # marqueur AprilTag sur le dessus de la tête : une plaque blanche et des carrés noirs
    import cv2
    motif = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),
                                          MARQUEUR_ID, 8)
    torse = spec.body('torso_link')
    ox, oy, oz = MARQUEUR_DANS_TORSE
    cote = MARQUEUR_COTE / 8
    blanc = torse.add_geom(name='marqueur_fond', type=G.mjGEOM_BOX, size=[MARQUEUR_COTE * 0.65, MARQUEUR_COTE * 0.65, 0.001],
                           pos=[ox, oy, oz], rgba=[1, 1, 1, 1], mass=0)
    blanc.contype = blanc.conaffinity = 0
    for i in range(8):            # ligne de l'image : vers +x (haut de l'image de la caméra)
        for j in range(8):        # colonne : vers -y (droite de l'image)
            if motif[i, j] < 128:
                g = torse.add_geom(type=G.mjGEOM_BOX, size=[cote / 2, cote / 2, 0.0012],
                                   pos=[ox + (3.5 - i) * cote, oy - (j - 3.5) * cote, oz + 0.0004],
                                   rgba=[0, 0, 0, 1], mass=0)
                g.contype = g.conaffinity = 0


def projeter(points, cam_pos=CAMERA_POS, fovy=CAMERA_FOVY, taille=CAMERA_TAILLE):
    """Points du monde -> pixels de la caméra du plafond (modèle sténopé, sans distorsion)."""
    l, h = taille
    f = (h / 2) / math.tan(math.radians(fovy) / 2)
    out = []
    for x, y, z in points:
        dx, dy, dz = x - cam_pos[0], y - cam_pos[1], z - cam_pos[2]
        xc, yc, zc = -dy, dx, dz              # axes de la caméra (xyaxes 0 -1 0 1 0 0)
        out.append((l / 2 + f * xc / -zc, h / 2 - f * yc / -zc))
    return out
