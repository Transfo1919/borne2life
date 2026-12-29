"""Tests de l'étirement des coudes (sans robot).

python robot/test_etirement.py
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import etirement as et

# positions de départ possibles des bras (rad) : tout à zéro, bras le long du corps coudes tendus, un peu de travers
DEPARTS = [[0.0] * 17,
           [0.0, 0.1, 0.0, 1.4, 0.0, 0.0, 0.0, 0.0, -0.1, 0.0, 1.4, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
           [0.2, 0.15, -0.1, 0.5, 0.1, 0.0, 0.0, 0.25, -0.2, 0.1, 0.6, -0.1, 0.0, 0.0, 0.05, -0.02, 0.01]]


def test_la_taille_ne_bouge_jamais():
    for base in DEPARTS:
        for q, _ in et.echantillons(base):
            assert q[14:] == base[14:], 'la taille a bougé'


def test_dans_les_butees():
    for base in DEPARTS:
        for q, _ in et.echantillons(base):
            for cote in (0, 7):
                for i, (lo, hi) in et.BUTEES.items():
                    v = math.degrees(q[cote + i])
                    assert lo <= v <= hi, f'articulation {cote + i} à {v:.0f}° hors butée'
                lo, hi = et.BUTEES_ROULIS[cote]
                assert lo <= math.degrees(q[cote + et.ROULIS]) <= hi, 'roulis hors butée'


def test_jamais_trop_vite():
    for base in DEPARTS:
        avant = list(base)
        for q, nom in et.echantillons(base):
            vmax = max(abs(q[i] - avant[i]) / et.DT for i in range(17))
            assert vmax <= et.VITESSE_MAX, f'{nom} : {math.degrees(vmax):.0f}°/s'
            avant = q


def test_finit_a_la_position_de_depart():
    for base in DEPARTS:
        dernier = list(et.echantillons(base))[-1][0]
        assert max(abs(a - b) for a, b in zip(dernier, base)) < 1e-12


def test_duree():
    total = sum(d for d, _, _ in et.sequence([0.0] * 17))
    assert 10 <= total <= 16, total


def _faux_robot(base):
    envoye = []
    e = et.Etirement(lambda q, poids: envoye.append((list(q), poids)), lambda: list(base))
    return e, envoye


def test_jouer_rend_la_main_en_douceur():
    et.time.sleep = lambda s: None          # pas d'attente réelle dans les tests
    base = DEPARTS[1]
    e, envoye = _faux_robot(base)
    e.jouer(afficher=lambda *_: None)
    poids = [p for _, p in envoye]
    assert poids[0] == 1.0 and poids[-1] == 0.0
    fin = [p for p in poids if p < 1.0]
    assert all(a >= b for a, b in zip(fin, fin[1:])), 'le poids redescend sans remonter'
    assert envoye[-1][0] == base and not e.en_cours


def test_interrompu_les_bras_redescendent():
    et.time.sleep = lambda s: None
    base = DEPARTS[0]
    e, envoye = _faux_robot(base)
    vrai_publier = e.publier

    def publier(q, poids):
        vrai_publier(q, poids)
        if len(envoye) == 200:               # au milieu de l'étirement : quelqu'un arrive
            e.stop.set()
    e.publier = publier
    e.jouer(afficher=lambda *_: None)
    assert len(envoye) < 200 + round(1.5 / et.DT) + round(et.DUREE_RENDU / et.DT) + 2
    assert envoye[-1] == (base, 0.0)
    # pas de saut pendant la redescente
    for (a, _), (b, _) in zip(envoye, envoye[1:]):
        assert max(abs(x - y) for x, y in zip(a, b)) / et.DT <= et.VITESSE_MAX * 1.6


if __name__ == '__main__':
    tests = [(n, f) for n, f in list(globals().items()) if n.startswith('test_')]
    ok = 0
    for n, f in tests:
        try:
            f(); ok += 1; print('ok  ', n)
        except AssertionError as e:
            print('ÉCHEC', n, ':', e)
    print(f'{ok}/{len(tests)} tests réussis')
