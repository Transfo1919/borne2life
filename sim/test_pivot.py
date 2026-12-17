"""Tests de la décision de pivot sur les scénarios du monde simulé.

python sim/test_pivot.py
"""
import math
from monde import simuler
from pivot import Reglages

D = math.degrees


def fin(j):
    return j[-1]


def max_lacet(j):
    return max(abs(e['lacet']) for e in j)


def test_en_face():
    j = simuler('en_face')
    assert max_lacet(j) < 1e-6, 'aucun pivot pour un visiteur en face'


def test_sur_le_cote():
    j = simuler('sur_le_cote')
    e = fin(j)
    assert 30 <= D(e['lacet']) <= 45.01, D(e['lacet'])
    assert abs(D(e['lacet'] + e['taille']) - 38) < 6, 'la tête finit tournée vers le visiteur'
    debut = next(x['t'] for x in j if x['vitesse'] != 0)
    assert debut >= 1.5, 'le pivot attend que le visiteur reste sur le côté'


def test_passe_vite():
    assert max_lacet(simuler('passe_vite')) < 1e-6, 'quelqu\'un qui passe ne fait pas pivoter'


def test_trop_pres():
    j = simuler('trop_pres')
    pres = [e for e in j if e['visiteurs'] and math.hypot(*e['visiteurs'][0]) < 0.8]
    assert all(e['vitesse'] == 0 for e in pres), 'jamais de pivot avec quelqu\'un à moins de 0,8 m'


def test_derriere():
    j = simuler('derriere')
    assert max_lacet(j) < 1e-6 and all(abs(e['taille']) < 1e-6 for e in j), 'hors champ : rien ne bouge'


def test_retour():
    j = simuler('part_puis_retour')
    assert max_lacet(j) > math.radians(30)
    assert abs(D(fin(j)['lacet'])) < 7, 'revient face à l\'entrée'
    premier_retour = next(e['t'] for e in j if e['etat'] == 'retour')
    assert premier_retour >= 15 + 20 - 0.1, premier_retour


def test_telecommande():
    j = simuler('telecommande')
    assert all(e['vitesse'] == 0 for e in j if e['t'] > 3), 'la télécommande bloque tout pivot'


def test_deux_visiteurs():
    e = fin(simuler('deux_visiteurs'))
    assert abs(D(e['lacet'] + e['taille']) - 15) < 4, 'il regarde le plus proche'


def test_phase1_sans_pivot():
    j = simuler('sur_le_cote', Reglages(pivot_actif=False))
    assert max_lacet(j) < 1e-6
    assert abs(D(fin(j)['taille']) - 25) < 0.5, 'la taille seule va en butée'


def test_limites():
    for nom in ['sur_le_cote', 'part_puis_retour', 'deux_visiteurs', 'passe_vite']:
        j = simuler(nom)
        assert all(abs(e['lacet']) <= math.radians(45) + 0.01 for e in j), nom
        assert all(abs(e['taille']) <= math.radians(25) + 1e-9 for e in j), nom
        assert all(abs(e['vitesse']) <= 0.3 + 1e-9 for e in j), nom


if __name__ == '__main__':
    tests = [(n, f) for n, f in globals().items() if n.startswith('test_')]
    ok = 0
    for n, f in tests:
        try:
            f(); ok += 1; print('ok  ', n)
        except AssertionError as e:
            print('ÉCHEC', n, ':', e)
    print(f'{ok}/{len(tests)} tests réussis')
