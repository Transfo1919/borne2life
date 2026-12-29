"""Tests : le robot voit quelqu'un dans son champ de vision, il se tourne vers lui.
Phase 1 : le torse seul. Phase 2 : il pivote sur ses pieds.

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


def distance_visiteur(e, k=0):
    x, y = e['visiteurs'][k]
    return math.hypot(x, y)


def test_revient_face_a_l_entree():
    j = simuler('passe_et_part')
    assert max(D(e['lacet']) for e in j) > 20, "il s'est tourné vers le visiteur"
    assert abs(D(j[-1]['lacet'])) <= 3, f"il est revenu face à l'entrée ({D(j[-1]['lacet']):+.1f}°)"
    parti = next(e['t'] for e in j if not e['visiteurs'])
    retour = next(e['t'] for e in j if e['etat'] == "revient face à l'entrée")
    assert 4.9 <= retour - parti <= 5.1, f'il attend 5 s avant de revenir ({retour - parti:.2f} s)'


def test_trop_pres_seuil_a_deux_niveaux():
    j = simuler('trop_pres')
    for e in j:
        if e['visiteurs'] and distance_visiteur(e) < 0.8:
            assert e['vitesse'] == 0, f"t={e['t']:.1f} : à {distance_visiteur(e):.2f} m il ne doit pas tourner"
    # à 0,9 m après être passé sous 0,8 m : toujours bloqué (pas de reprise entre 0,8 et 1 m)
    recule = [e for e in j if 8.5 <= e['t'] <= 10]
    assert all(e['vitesse'] == 0 and e['etat'] == 'trop près, ne tourne pas' for e in recule)
    # au-delà de 1 m il repart et finit face au visiteur
    assert any(e['vitesse'] != 0 for e in j if e['t'] > 10)
    assert abs(D(direction_visiteur(j[-1]) - j[-1]['lacet'])) <= 8


def test_pas_de_retour_sans_orientation():
    from pivot import Pivot
    p = Pivot()
    for _ in range(200):
        v, etat = p.pas([], lacet=None, dt=0.05)
        assert v == 0 and etat == 'personne'


# --- phase 1 : le torse ---------------------------------------------------------

def vu_par_la_tete(e, k=0):
    return D(direction_visiteur(e, k) - e['lacet'] - e['taille'])


def test_buste_pieds_fixes():
    for nom in ('en_face', 'sur_le_cote', 'tourne_autour', 'deux_visiteurs', 'passe_et_part'):
        assert all(e['lacet'] == 0 for e in simuler(nom, phase=1)), f'{nom} : les pieds ont bougé'


def test_buste_en_face():
    assert all(e['taille'] == 0 for e in simuler('en_face', phase=1))


def test_buste_sur_le_cote():
    e = simuler('sur_le_cote', phase=1)[-1]
    assert abs(vu_par_la_tete(e)) <= 8 and e['taille'] > 0, 'le torse finit face au visiteur'


def test_buste_butee():
    j = simuler('tourne_autour', phase=1)
    assert max(abs(D(e['taille'])) for e in j) <= 45 + 1e-6, 'le torse dépasse sa butée'
    assert any(e['etat'] == 'en butée' for e in j), 'il atteint la butée'
    # torse à 45° + demi-champ caméra 40° : au-delà de 85° le visiteur est perdu (phase 2)
    assert j[-1]['etat'] in ('personne', "revient face à l'entrée")


def test_buste_derriere():
    assert all(e['taille'] == 0 for e in simuler('derriere', phase=1))


def test_buste_deux_visiteurs():
    e = simuler('deux_visiteurs', phase=1)[-1]
    assert abs(vu_par_la_tete(e, 1)) <= 8, 'le torse se tourne vers le plus proche'


def test_buste_revient_face_a_l_entree():
    j = simuler('passe_et_part', phase=1)
    assert max(D(e['taille']) for e in j) > 20 and abs(j[-1]['taille']) < 1e-9


if __name__ == '__main__':
    tests = [(n, f) for n, f in globals().items() if n.startswith('test_')]
    ok = 0
    for n, f in tests:
        try:
            f(); ok += 1; print('ok  ', n)
        except AssertionError as e:
            print('ÉCHEC', n, ':', e)
    print(f'{ok}/{len(tests)} tests réussis')
