"""Tests du retour au poste (poste.py).    python -m pytest test_poste.py -q"""
import math

import pytest

import accueil
from poste import Poste, eloigne_des_limites


def test_reste_sur_place_pres_du_poste():
    p = Poste()
    assert p.pas((0.2, -0.1), 0.0)[2] is None          # 22 cm : il ne bouge pas


def test_revient_puis_s_arrete():
    p = Poste()
    vx, vy, r = p.pas((0.0, -0.5), 0.0)               # dérivé de 50 cm sur sa droite
    assert r and vy > 0 and abs(vx) < 1e-9
    assert p.pas((0.0, -0.2), 0.0)[2]                 # en route : il continue jusqu'à 12 cm
    assert p.pas((0.0, -0.1), 0.0)[2] is None


@pytest.mark.parametrize('cap', [0.0, math.pi / 2, -2.5])
def test_direction_dans_le_repere_du_robot(cap):
    vx, vy, _ = Poste().pas((-0.6, 0.0), cap)         # le poste est vers +x dans la pièce
    c, s = math.cos(cap), math.sin(cap)
    assert c * vx - s * vy == pytest.approx(0.25) and s * vx + c * vy == pytest.approx(0.0, abs=1e-9)


def test_sans_position_rien():
    assert Poste().pas(None, None)[2] is None


def test_retour_permis_seulement_s_il_eloigne_de_la_limite():
    pres = (accueil.X_ESCALIER - 0.4, 0.0)
    vers_poste = Poste().pas(pres, 0.0)
    assert eloigne_des_limites(pres, 0.0, vers_poste[0], vers_poste[1])
    assert not eloigne_des_limites(pres, 0.0, 0.25, 0.0)     # vers l'escalier : refusé
