"""Tests : le robot voit quelqu'un dans son champ de vision, il se tourne vers lui.

python sim/test_pivot.py
"""
import math
from monde import simuler

D = math.degrees


def direction_visiteur(e, k=0):
    x, y = e['visiteurs'][k]
    return math.atan2(y, x)


def test_en_face():
    assert all(e['vitesse'] == 0 for e in simuler('en_face')), 'visiteur en face : il ne bouge pas'


def test_sur_le_cote():
    e = simuler('sur_le_cote')[-1]
    assert abs(D(direction_visiteur(e) - e['lacet'])) <= 8, 'il finit face au visiteur'


def test_suit_quelqu_un_qui_tourne_autour():
    e = simuler('tourne_autour')[-1]
    assert abs(D(direction_visiteur(e) - e['lacet'])) <= 8, D(e['lacet'])


def test_pas_de_va_et_vient():
    j = simuler('sur_le_cote')
    departs = sum(1 for a, b in zip(j, j[1:]) if a['vitesse'] == 0 and b['vitesse'] != 0)
    assert departs == 1, f'il tourne une fois puis se fige ({departs} départs)'


def test_derriere():
    assert all(e['vitesse'] == 0 for e in simuler('derriere')), 'hors du champ : il ne bouge pas'


def test_deux_visiteurs():
    e = simuler('deux_visiteurs')[-1]
    assert abs(D(direction_visiteur(e, 1) - e['lacet'])) <= 8, 'il se tourne vers le plus proche'


if __name__ == '__main__':
    tests = [(n, f) for n, f in globals().items() if n.startswith('test_')]
    ok = 0
    for n, f in tests:
        try:
            f(); ok += 1; print('ok  ', n)
        except AssertionError as e:
            print('ÉCHEC', n, ':', e)
    print(f'{ok}/{len(tests)} tests réussis')
