"""Tests de essai_taille.py sans robot : trajectoire et limites.

python robot/test_essai_taille.py
"""
import math
import essai_taille as e


def test_vitesse_de_pointe_respectee():
    for v in (0.2, 0.5):
        c = e.profil(0.0, math.radians(45), v)
        vmax = max(abs(b - a) for a, b in zip([0.0] + c, c)) / e.DT
        assert vmax <= v * 1.02, (v, vmax)


def test_profil_arrive_exactement():
    c = e.profil(0.1, 0.1 + math.radians(30), 0.3)
    assert abs(c[-1] - (0.1 + math.radians(30))) < 1e-12


def test_plan_revient_toujours_a_la_base():
    base = 0.07
    for nom, cons in e.plan(base, 20, 0.2, 'les_deux', 5, 2):
        if nom.startswith('retour') or nom.startswith('pause'):
            assert abs(cons[-1] - base) < 1e-12


def test_plan_ne_depasse_jamais_45_degres():
    for _, cons in e.plan(0.0, 45, 0.5, 'les_deux', 5, 3):
        assert max(abs(math.degrees(c)) for c in cons) <= 45 + 1e-9


def test_reglages_refuses():
    for angle, vitesse in ((46, 0.2), (-1, 0.2), (10, 0.6), (10, 0)):
        try:
            e.verifier_reglages(angle, vitesse)
        except SystemExit:
            continue
        raise AssertionError(f'{angle}°, {vitesse} rad/s aurait dû être refusé')


def test_la_taille_est_bien_l_articulation_12():
    assert e.ARTICULATIONS[e.I_LACET] == 12



def test_refuse_hors_mode_actif():
    assert e.mode_ok(500) and e.mode_ok(501)
    for fsm in (None, 0, 1, 4, 2, 3):
        assert not e.mode_ok(fsm), fsm

if __name__ == '__main__':
    tests = [(n, f) for n, f in globals().items() if n.startswith('test_')]
    ok = 0
    for n, f in tests:
        try:
            f(); ok += 1; print('ok  ', n)
        except AssertionError as err:
            print('ÉCHEC', n, ':', err)
    print(f'{ok}/{len(tests)} tests réussis')
