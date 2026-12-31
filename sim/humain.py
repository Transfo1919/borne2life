"""Personnages du jumeau : visiteurs qui marchent et personne assise à l'accueil.

Pas de physique : rien ne touche le robot ni le sol. Le corps (bassin, torse, tête) est un corps
« mocap » posé à chaque pas ; chaque bras et chaque jambe est un autre corps mocap qui pivote à
l'épaule ou à la hanche, pour le balancement de la marche. Le personnage regarde là où il va ;
arrêté, il se tourne doucement vers le robot.

Repère d'un personnage : x vers l'avant, y vers sa gauche, z vers le haut, pieds au sol en (0, 0, 0).
Adulte d'environ 1,75 m.
"""
import math

import numpy as np

PEAU = [0.93, 0.76, 0.62, 1]
YEUX = [0.12, 0.1, 0.1, 1]
CHAUSSURES = [0.15, 0.13, 0.12, 1]

HANCHE = (0.0, 0.09, 0.92)       # pivot des jambes (y : ± selon le côté)
EPAULE = (0.0, 0.215, 1.41)      # pivot des bras
PAS = 1.3                        # m parcourus par cycle complet (deux pas)
BALANCE_JAMBES = math.radians(24)
BALANCE_BRAS = math.radians(18)
VITESSE_MARCHE = 1.0             # m/s : balancement complet à partir de cette vitesse
VIRAGE = 4.0                     # rad/s au plus pour se tourner


def _sans_contact(g):
    g.contype = g.conaffinity = 0
    return g


def _haut_du_corps(corps, G, haut, cheveux, dz=0.0):
    """Torse, épaules, cou et tête. dz : décalage vertical (personnage assis)."""
    def geom(**k):
        return _sans_contact(corps.add_geom(**k))
    geom(type=G.mjGEOM_ELLIPSOID, size=[0.105, 0.2, 0.17], pos=[0, 0, 1.29 + dz], rgba=haut)          # poitrine
    geom(type=G.mjGEOM_ELLIPSOID, size=[0.1, 0.165, 0.17], pos=[0, 0, 1.1 + dz], rgba=haut)           # ventre
    geom(type=G.mjGEOM_CAPSULE, fromto=[0, -0.18, 1.41 + dz, 0, 0.18, 1.41 + dz], size=[0.06, 0, 0], rgba=haut)
    geom(type=G.mjGEOM_ELLIPSOID, size=[0.07, 0.11, 0.04], pos=[-0.01, 0, 1.45 + dz], rgba=haut)      # col
    geom(type=G.mjGEOM_CAPSULE, fromto=[0, 0, 1.45 + dz, 0.01, 0, 1.53 + dz], size=[0.055, 0, 0], rgba=PEAU)
    geom(type=G.mjGEOM_ELLIPSOID, size=[0.098, 0.082, 0.118], pos=[0.015, 0, 1.62 + dz], rgba=PEAU)
    geom(type=G.mjGEOM_ELLIPSOID, size=[0.103, 0.088, 0.075], pos=[-0.008, 0, 1.675 + dz], rgba=cheveux)
    geom(type=G.mjGEOM_ELLIPSOID, size=[0.04, 0.078, 0.07], pos=[-0.04, 0, 1.63 + dz], rgba=cheveux)  # arrière du crâne
    geom(type=G.mjGEOM_SPHERE, size=[0.014, 0, 0], pos=[0.113, 0, 1.61 + dz], rgba=PEAU)                 # nez
    for c in (1, -1):
        geom(type=G.mjGEOM_SPHERE, size=[0.012, 0, 0], pos=[0.1, 0.033 * c, 1.64 + dz], rgba=YEUX)
        geom(type=G.mjGEOM_SPHERE, size=[0.017, 0, 0], pos=[0.012, 0.09 * c, 1.62 + dz], rgba=PEAU)    # oreilles


def _jambe(corps, G, bas):
    """Jambe droite, pendante depuis la hanche (origine du corps)."""
    _sans_contact(corps.add_geom(type=G.mjGEOM_CAPSULE, fromto=[0, 0, 0, 0, 0, -0.45], size=[0.072, 0, 0], rgba=bas))
    _sans_contact(corps.add_geom(type=G.mjGEOM_CAPSULE, fromto=[0, 0, -0.45, 0, 0, -0.84], size=[0.056, 0, 0], rgba=bas))
    _sans_contact(corps.add_geom(type=G.mjGEOM_BOX, size=[0.13, 0.05, 0.035], pos=[0.05, 0, -0.885], rgba=CHAUSSURES))


def _bras(corps, G, haut, c):
    """Bras pendant depuis l'épaule (origine du corps), un peu écarté du torse. c = +1 gauche, -1 droite."""
    _sans_contact(corps.add_geom(type=G.mjGEOM_CAPSULE, fromto=[0, 0, 0, 0, 0.025 * c, -0.29],
                                 size=[0.047, 0, 0], rgba=haut))
    _sans_contact(corps.add_geom(type=G.mjGEOM_CAPSULE, fromto=[0, 0.025 * c, -0.29, 0.04, 0.035 * c, -0.54],
                                 size=[0.04, 0, 0], rgba=haut))
    _sans_contact(corps.add_geom(type=G.mjGEOM_ELLIPSOID, size=[0.035, 0.022, 0.055],
                                 pos=[0.045, 0.037 * c, -0.6], rgba=PEAU))


class Visiteur:
    """Un visiteur qui marche. Le corps principal garde le nom donné (utilisé par la caméra simulée)."""

    def __init__(self, spec, mujoco, nom, haut, bas, cheveux):
        G = mujoco.mjtGeom
        self.mj = mujoco
        self.nom = nom
        wb = spec.worldbody
        corps = wb.add_body(name=nom, mocap=True, pos=[0, 0, -10])
        _sans_contact(corps.add_geom(type=G.mjGEOM_ELLIPSOID, size=[0.11, 0.17, 0.11], pos=[0, 0, 0.95], rgba=bas))
        _haut_du_corps(corps, G, haut, cheveux)
        self.membres = []        # (nom, pivot dans le repère du personnage, côté, est_un_bras)
        for c, cote in ((1, 'g'), (-1, 'd')):
            b = wb.add_body(name=f'{nom}_jambe_{cote}', mocap=True, pos=[0, 0, -10])
            _jambe(b, G, bas)
            self.membres.append((b.name, (HANCHE[0], HANCHE[1] * c, HANCHE[2]), c, False))
            b = wb.add_body(name=f'{nom}_bras_{cote}', mocap=True, pos=[0, 0, -10])
            _bras(b, G, haut, c)
            self.membres.append((b.name, (EPAULE[0], EPAULE[1] * c, EPAULE[2]), c, True))
        self.cap = None
        self.phase = 0.0
        self.avant = None

    def lier(self, m):
        self.id = m.body(self.nom).mocapid[0]
        self.ids = [m.body(n).mocapid[0] for n, *_ in self.membres]

    def cacher(self, d):
        d.mocap_pos[self.id] = [0, 0, -10]
        for i in self.ids:
            d.mocap_pos[i] = [0, 0, -10]
        self.cap, self.avant = None, None

    def poser(self, d, x, y, dt, regard=(0.0, 0.0)):
        """Place le visiteur en (x, y). dt : temps depuis l'appel précédent. regard : point vers lequel
        se tourner une fois arrêté (le robot)."""
        v, cap_vise = 0.0, None
        if self.avant is not None and dt > 0:
            dx, dy = x - self.avant[0], y - self.avant[1]
            v = math.hypot(dx, dy) / dt
            if v > 0.15:
                cap_vise = math.atan2(dy, dx)
            self.phase = (self.phase + 2 * math.pi * math.hypot(dx, dy) / PAS) % (2 * math.pi)
        if cap_vise is None:                # arrêté (ou vient d'apparaître) : regarde le robot
            cap_vise = math.atan2(regard[1] - y, regard[0] - x)
        if self.cap is None:
            self.cap = cap_vise
        else:
            e = math.atan2(math.sin(cap_vise - self.cap), math.cos(cap_vise - self.cap))
            self.cap += max(-VIRAGE * dt, min(VIRAGE * dt, e))
        self.avant = (x, y)

        c, s = math.cos(self.cap), math.sin(self.cap)
        q_lacet = np.array([math.cos(self.cap / 2), 0, 0, math.sin(self.cap / 2)])
        d.mocap_pos[self.id] = [x, y, 0]
        d.mocap_quat[self.id] = q_lacet
        force = min(1.0, v / VITESSE_MARCHE)
        q = np.zeros(4)
        for i, (_, (px, py, pz), cote, bras) in zip(self.ids, self.membres):
            # jambe gauche et bras droit vont ensemble ; un angle négatif envoie le membre vers l'avant
            sens = cote * (-1 if bras else 1)
            a = sens * force * (BALANCE_BRAS if bras else BALANCE_JAMBES) * math.sin(self.phase)
            d.mocap_pos[i] = [x + c * px - s * py, y + s * px + c * py, pz]
            self.mj.mju_mulQuat(q, q_lacet, np.array([math.cos(a / 2), 0, math.sin(a / 2), 0]))
            d.mocap_quat[i] = q


def personne_assise(spec, mujoco, nom, x, y, cap, haut, bas, cheveux):
    """Personne assise sur une chaise, immobile (accueil). Regarde dans la direction cap."""
    G = mujoco.mjtGeom
    corps = spec.worldbody.add_body(name=nom, pos=[x, y, 0], quat=[math.cos(cap / 2), 0, 0, math.sin(cap / 2)])
    dz = -0.45                              # assise : tout le haut du corps descend de 45 cm

    def geom(**k):
        return _sans_contact(corps.add_geom(**k))
    # chaise
    bois = [0.25, 0.25, 0.28, 1]
    geom(type=G.mjGEOM_BOX, size=[0.22, 0.22, 0.03], pos=[0.08, 0, 0.44], rgba=bois)
    geom(type=G.mjGEOM_BOX, size=[0.03, 0.21, 0.25], pos=[-0.15, 0, 0.75], rgba=bois)
    geom(type=G.mjGEOM_CYLINDER, size=[0.025, 0.2, 0], pos=[0.05, 0, 0.21], rgba=bois)
    # corps
    geom(type=G.mjGEOM_ELLIPSOID, size=[0.13, 0.17, 0.1], pos=[0, 0, 0.55], rgba=bas)
    _haut_du_corps(corps, G, haut, cheveux, dz)
    for c in (1, -1):
        geom(type=G.mjGEOM_CAPSULE, fromto=[0, 0.1 * c, 0.53, 0.43, 0.1 * c, 0.53], size=[0.072, 0, 0], rgba=bas)
        geom(type=G.mjGEOM_CAPSULE, fromto=[0.43, 0.1 * c, 0.53, 0.45, 0.1 * c, 0.1], size=[0.056, 0, 0], rgba=bas)
        geom(type=G.mjGEOM_BOX, size=[0.13, 0.05, 0.035], pos=[0.5, 0.1 * c, 0.035], rgba=CHAUSSURES)
        # bras : coudes le long du corps, avant-bras posés vers l'avant
        ex, ey, ez = 0.02, 0.24 * c, EPAULE[2] + dz
        geom(type=G.mjGEOM_CAPSULE, fromto=[ex, ey, ez, 0.05, 0.23 * c, ez - 0.28], size=[0.047, 0, 0], rgba=haut)
        geom(type=G.mjGEOM_CAPSULE, fromto=[0.05, 0.23 * c, ez - 0.28, 0.3, 0.12 * c, ez - 0.22],
             size=[0.04, 0, 0], rgba=haut)
        geom(type=G.mjGEOM_ELLIPSOID, size=[0.055, 0.035, 0.022], pos=[0.36, 0.1 * c, ez - 0.21], rgba=PEAU)
    return corps
