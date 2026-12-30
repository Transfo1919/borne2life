"""Tests de la barrière invisible (barriere.py, accueil.py).

    python -m pytest test_barriere.py -q

Les tests avec rendu MuJoCo ne tournent que là où le modèle du G1 est installé (PC de calcul).
"""
import math
import os

import numpy as np
import pytest

import accueil
from barriere import Barriere, Calibration


def test_distances_aux_limites():
    d = accueil.distances_limites((0.0, 0.0))
    assert d['escalier'] == pytest.approx(accueil.X_ESCALIER, abs=1e-6)
    assert d['couloir'] > 2.5


def test_calibration_aller_retour():
    cal = Calibration.jumeau()
    for x, y in [(0.0, 0.0), (1.1, -2.3), (0.5, 0.4)]:
        (u, v), = accueil.projeter([(x, y, accueil.HAUTEUR_MARQUEUR)])
        assert cal.vers_sol(u, v) == pytest.approx((x, y), abs=1e-6)


class FausseBarriere(Barriere):
    """Barrière dont on impose la position lue, sans image."""

    def voir(self, x, y, t):
        self.image_a = self.vu_a = t
        d = accueil.distances_limites((x, y))
        proche = min(d, key=d.get)
        self.trop_pres = d[proche] < (self.reprise if self.trop_pres else self.marge)
        self.dernier = type(self.dernier)(not self.trop_pres, proche, (x, y), 0.0, d)
        return self.dernier


def test_marge_et_reprise():
    b = FausseBarriere()
    assert b.voir(0.0, 0.0, 0).bouge_permis
    assert not b.voir(accueil.X_ESCALIER - 0.45, 0.0, 1).bouge_permis      # dans la marge : figé
    assert not b.voir(accueil.X_ESCALIER - 0.55, 0.0, 2).bouge_permis      # entre 0,5 et 0,6 m : toujours figé
    assert b.voir(accueil.X_ESCALIER - 0.65, 0.0, 3).bouge_permis          # au-delà de 0,6 m : repart


def test_marqueur_perdu_puis_camera_muette():
    b = FausseBarriere()
    assert b.voir(0.0, 0.0, 0).bouge_permis
    e = b.image(np.zeros((1200, 1600), np.uint8), t=0.2)       # image sans marqueur : figé tout de suite
    assert not e.bouge_permis and 'marqueur' in e.raison
    assert b.voir(0.0, 0.0, 0.4).bouge_permis
    assert b.etat(0.8).bouge_permis                            # 0,4 s sans image : on attend encore
    assert not b.etat(1.0).bouge_permis and 'caméra' in b.etat(1.0).raison


def test_demarrage_fige():
    assert not Barriere().dernier.bouge_permis


MODELE = os.path.expanduser('~/unitree_mujoco/unitree_robots/g1/scene_29dof.xml')


@pytest.mark.skipif(not os.path.exists(MODELE), reason='modèle du G1 absent (tourne sur le PC de calcul)')
@pytest.mark.parametrize('x,y,lacet', [(0.0, 0.0, 0.0), (0.9, -0.5, 40.0), (1.0, -2.0, -90.0), (1.2, -2.6, -60.0), (1.8, -1.0, 0.0)])
def test_le_marqueur_est_retrouve_dans_l_image(x, y, lacet):
    import mujoco
    from jumeau import POSE, construire
    m = construire(True)
    d = mujoco.MjData(m)
    d.qpos[:3] = [x, y, 0.79]
    d.qpos[3:7] = [math.cos(math.radians(lacet) / 2), 0, 0, math.sin(math.radians(lacet) / 2)]
    for i, n in enumerate(['left_hip_pitch', 'left_hip_roll', 'left_hip_yaw', 'left_knee', 'left_ankle_pitch',
                           'left_ankle_roll', 'right_hip_pitch', 'right_hip_roll', 'right_hip_yaw', 'right_knee',
                           'right_ankle_pitch', 'right_ankle_roll']):
        d.qpos[m.joint(n + '_joint').qposadr[0]] = POSE[i]
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, accueil.CAMERA_TAILLE[1], accueil.CAMERA_TAILLE[0])
    opt = mujoco.MjvOption(); opt.flags[mujoco.mjtVisFlag.mjVIS_TENDON] = 0
    r.update_scene(d, 'plafond', opt)
    im = r.render()
    b = Barriere()
    e = b.image(im[:, :, ::-1].copy(), t=0)
    assert e.position is not None, e.raison
    vrai = d.body('torso_link').xpos[:2]
    assert np.hypot(*(np.array(e.position) - vrai)) < 0.05          # moins de 5 cm d'erreur
    ecart = (e.cap - math.radians(lacet) + math.pi) % (2 * math.pi) - math.pi
    assert abs(math.degrees(ecart)) < 5
