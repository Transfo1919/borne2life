"""Monde simulé : le robot au centre, face à l'entrée (axe +x), des visiteurs qui bougent.

La rotation demandée est appliquée telle quelle, comme le ferait le contrôleur de marche
Unitree en mode actif avec le stick de rotation de la télécommande.
"""
import math
from pivot import Pivot, Reglages, Visiteur


def ramener(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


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
    'derriere': (8, [trajet([_p(0, 3, 130), _p(8, 2, 120)])]),
    'deux_visiteurs': (12, [trajet([_p(0, 5, -20), _p(4, 3, -20), _p(12, 3, -20)]),
                            trajet([_p(0, 5, 15), _p(4, 1.6, 15), _p(12, 1.6, 15)])]),
}


def simuler(nom, reglages=None, dt=0.02):
    duree, trajets = SCENARIOS[nom]
    piv = Pivot(reglages or Reglages())
    lacet, t, journal = 0.0, 0.0, []
    while t <= duree:
        positions = [p for p in (f(t) for f in trajets) if p is not None]
        vus = [Visiteur(ramener(math.atan2(y, x) - lacet), math.hypot(x, y)) for x, y in positions]
        vitesse, etat = piv.pas(vus)
        lacet += vitesse * dt
        journal.append(dict(t=t, lacet=lacet, taille=0.0, vitesse=vitesse, etat=etat, visiteurs=positions))
        t += dt
    return journal
