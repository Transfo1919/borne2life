"""Tests sans robot de essai_pivot.py : python robot/test_essai_pivot.py"""
import math
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import essai_pivot as e


def simuler(cible_deg, vitesse):
    """Robot idéal qui tourne exactement à la consigne : où s'arrête-t-on, quelle consigne max ?"""
    o, v, vmax, n = 0.0, 0.0, 0.0, 0
    while n < 10000:
        reste = math.radians(cible_deg - o)
        v_av = v
        v = e.consigne(reste, v, vitesse)
        assert abs(v - v_av) <= e.RAMPE * e.DT + 1e-9, 'rampe dépassée'
        vmax = max(vmax, abs(v))
        o += math.degrees(v * e.DT)
        n += 1
        if abs(v) < 1e-6 and abs(math.radians(cible_deg - o)) <= math.radians(e.TOLERANCE):
            return o, vmax
    raise AssertionError('jamais arrivé')


def test_arrive_sur_la_cible():
    for cible in (15, -15, 45, -90):
        for vit in (0.15, 0.3):
            o, vmax = simuler(cible, vit)
            assert abs(o - cible) <= e.TOLERANCE + 0.5, (cible, vit, o)
            assert vmax <= vit + 1e-9, (cible, vit, vmax)


def test_plan_revient_toujours_a_zero():
    for cote in ('gauche', 'droite', 'les_deux'):
        etapes = e.plan(45, cote, 3)
        assert etapes[-1][1] == 0.0
        assert all(abs(c) <= 45 for _, c in etapes)


def test_reglages_refuses():
    for angle, vit in ((91, 0.1), (-1, 0.1), (45, 0.31), (45, 0)):
        try:
            e.verifier_reglages(angle, vit)
        except SystemExit:
            continue
        raise AssertionError((angle, vit))


def test_refuse_hors_mode_actif():
    assert e.mode_ok(500) and e.mode_ok(501)
    for fsm in (None, 0, 1, 4):
        assert not e.mode_ok(fsm)


if __name__ == '__main__':
    tests = [(n, f) for n, f in globals().items() if n.startswith('test_')]
    ok = 0
    for n, f in tests:
        try:
            f(); ok += 1; print('ok  ', n)
        except AssertionError as err:
            print('ÉCHEC', n, ':', err)
    print(f'{ok}/{len(tests)} tests réussis')
