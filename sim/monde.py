"""Monde simulé : le robot au centre, face à l'entrée (axe +x), des visiteurs qui bougent.

Phase 1 : seul le torse tourne (pieds fixes).
Phase 2 : le robot pivote en faisant des pas ; la rotation demandée est appliquée telle
quelle, comme le ferait le contrôleur de marche Unitree avec le stick de la télécommande.
"""
import math
from pivot import Buste, Pivot, Reglages, Visiteur, ramener


def lisser(t, t0, t1):
    if t <= t0: return 0.0
    if t >= t1: return 1.0
    u = (t - t0) / (t1 - t0)
    return u * u * (3 - 2 * u)


def trajet(points):
    """points : [(t, x, y), ...] ; x=None : hors de la scène."""
    def pos(t):
        if t < points[0][0] or t > points[-1][0]:
            return None
        for (t0, x0, y0), (t1, x1, y1) in zip(points, points[1:]):
            if t0 <= t <= t1:
                if x0 is None or x1 is None:
                    return None
                u = lisser(t, t0, t1)
                return x0 + (x1 - x0) * u, y0 + (y1 - y0) * u
        return None
    return pos


def _p(t, dist, angle_deg):
    a = math.radians(angle_deg)
    return t, dist * math.cos(a), dist * math.sin(a)


SCENARIOS = {
    'en_face': (10, [trajet([_p(0, 5, 0), _p(4, 1.5, 0), _p(10, 1.5, 0)])]),
    'sur_le_cote': (12, [trajet([_p(0, 5, 60), _p(4, 2, 35), _p(12, 2, 35)])]),
    'tourne_autour': (20, [trajet([_p(0, 2, 30), _p(6, 2, 90), _p(12, 2, 150), _p(20, 2, 150)])]),
    'passe_et_part': (14, [trajet([_p(0, 4, 50), _p(3, 2, 30), _p(6, 2, 30), (6.02, None, None), (14, None, None)])]),
    'passe_devant': (12, [trajet([(0, 2.5, 4.0), (2, 2.5, 2.0), (4, 2.5, 0.0), (6, 2.5, -2.0), (8, 2.5, -4.0),
                                  (8.02, None, None), (12, None, None)])]),
    # s'approche sur le côté jusqu'à 0,7 m, recule à 0,9 m (reste trop près), puis à 1,5 m
    'trop_pres': (16, [trajet([_p(0, 3, 20), _p(3, 0.7, 30), _p(6, 0.7, 30), _p(8, 0.9, 40), _p(10, 0.9, 40),
                               _p(12, 1.5, 40), _p(16, 1.5, 40)])]),
    'derriere': (8, [trajet([_p(0, 3, 130), _p(8, 2, 120)])]),
    'deux_visiteurs': (12, [trajet([_p(0, 5, -20), _p(4, 3, -20), _p(12, 3, -20)]),
                            trajet([_p(0, 5, 15), _p(4, 1.6, 15), _p(12, 1.6, 15)])]),
}


def simuler(nom, reglages=None, dt=0.02, phase=2):
    duree, trajets = SCENARIOS[nom]
    piv = Pivot(reglages or Reglages()) if phase == 2 else Buste()
    lacet, taille, t, journal = 0.0, 0.0, 0.0, []
    while t <= duree:
        positions = [p for p in (f(t) for f in trajets) if p is not None]
        # la caméra est sur la tête : angle vu = direction - bassin - torse
        vus = [Visiteur(ramener(math.atan2(y, x) - lacet - taille), math.hypot(x, y)) for x, y in positions]
        if phase == 2:
            vitesse, etat = piv.pas(vus, lacet=lacet, dt=dt)
            lacet += vitesse * dt
        else:
            avant = taille
            taille, etat = piv.pas(vus, dt)
            vitesse = (taille - avant) / dt
        journal.append(dict(t=t, lacet=lacet, taille=taille, vitesse=vitesse, etat=etat, visiteurs=positions))
        t += dt
    return journal
