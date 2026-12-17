"""Monde simulé simple : le robot au centre, face à l'entrée (axe +x), et des visiteurs qui bougent.

Sert aux tests et à la simulation MuJoCo. Le pivot est idéal (la vitesse demandée est
appliquée telle quelle) : on valide ici la décision, pas la marche.
"""
import math
from pivot import Pivot, Reglages, Visiteur


def ramener(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def lisser(t, t0, t1):
    """0 avant t0, 1 après t1, transition douce entre les deux."""
    if t <= t0: return 0.0
    if t >= t1: return 1.0
    u = (t - t0) / (t1 - t0)
    return u * u * (3 - 2 * u)


def trajet(points):
    """points : [(t, x, y), ...] -> position interpolée, None hors de la scène (x=None)."""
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


def polaire(dist, angle_deg):
    a = math.radians(angle_deg)
    return dist * math.cos(a), dist * math.sin(a)


# Chaque scénario : (durée, [trajets des visiteurs], fonction bloque(t))
def _p(t, d, a):
    return (t, *polaire(d, a))


SCENARIOS = {
    'en_face': (12, [trajet([_p(0, 5, 0), _p(4, 1.5, 0), _p(12, 1.5, 0)])], None),
    'sur_le_cote': (16, [trajet([_p(0, 5, 70), _p(4, 2, 38), _p(16, 2, 38)])], None),
    'passe_vite': (8, [trajet([_p(0, 3, 60), _p(2.5, 3, -60), _p(3.5, 5, -70)])], None),
    'trop_pres': (10, [trajet([_p(0, 3, 55), _p(3, 0.6, 55), _p(10, 0.6, 55)])], None),
    'derriere': (8, [trajet([_p(0, 3, 130), _p(8, 2, 120)])], None),
    'part_puis_retour': (45, [trajet([_p(0, 5, 60), _p(4, 2, 38), _p(12, 2, 38), _p(15, 6, 80), (15.01, None, None), (45, None, None)])], None),
    'telecommande': (12, [trajet([_p(0, 5, 70), _p(4, 2, 38), _p(12, 2, 38)])], lambda t: t > 3),
    'deux_visiteurs': (14, [trajet([_p(0, 5, -20), _p(4, 3, -20), _p(14, 3, -20)]),
                            trajet([_p(0, 5, 15), _p(4, 1.6, 15), _p(14, 1.6, 15)])], None),
}


def simuler(nom, reglages=None, dt=0.02):
    """Joue un scénario ; rend la liste des états (t, lacet, taille, regard, vitesse, état, visiteurs)."""
    duree, trajets, bloque = SCENARIOS[nom]
    piv = Pivot(reglages or Reglages())
    lacet, t, journal = 0.0, 0.0, []
    while t <= duree:
        positions = [p for p in (f(t) for f in trajets) if p is not None]
        tete = lacet + piv.taille
        vus = [Visiteur(ramener(math.atan2(y, x) - tete), math.hypot(x, y)) for x, y in positions]
        c = piv.pas(dt, vus, lacet, bloque(t) if bloque else False)
        lacet += c.vitesse_pivot * dt
        journal.append(dict(t=t, lacet=lacet, taille=c.taille, regard=c.regard, vitesse=c.vitesse_pivot,
                            etat=c.etat, visiteurs=positions))
        t += dt
    return journal
