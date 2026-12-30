"""Remplace un passage mal suivi d'un mouvement GMR (.pkl) par une transition douce.

Quand les bras se croisent devant le corps, ils se cachent l'un l'autre et PromptHMR peut perdre
quel bras est lequel : le bras part du mauvais côté puis revient d'un coup. Ce script garde la pose
juste avant et juste après le passage, et calcule entre les deux une transition sans à-coup
(départ et arrivée à vitesse nulle), pour un bras ou les deux. Le reste du mouvement ne change pas.

  python reparer_passage.py entree.pkl sortie.pkl --de 7.0 --a 8.4 --bras droit

Repérer le passage sur la vidéo de contrôle de GMR, image par image.
"""
import argparse
import pickle

import numpy as np

BRAS = {'gauche': range(15, 22), 'droit': range(22, 29)}   # indices dans dof_pos (modèle g1_29dof)


def reparer(dof, fps, de, a, cotes):
    q = np.array(dof, dtype=float)
    i, j = round(de * fps), round(a * fps)
    u = (1 - np.cos(np.pi * np.arange(1, j - i) / (j - i))) / 2
    for c in cotes:
        for k in BRAS[c]:
            q[i + 1:j, k] = q[i, k] + (q[j, k] - q[i, k]) * u
    return q


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('entree')
    p.add_argument('sortie')
    p.add_argument('--de', type=float, required=True, help='début du passage (s, dans le .pkl)')
    p.add_argument('--a', type=float, required=True, help='fin du passage (s)')
    p.add_argument('--bras', choices=['gauche', 'droit', 'les deux'], default='les deux')
    a = p.parse_args()
    mv = pickle.load(open(a.entree, 'rb'))
    cotes = ['gauche', 'droit'] if a.bras == 'les deux' else [a.bras]
    mv['dof_pos'] = reparer(mv['dof_pos'], mv['fps'], a.de, a.a, cotes)
    mv['reparation'] = f'{a.de}-{a.a} s, bras {a.bras}'
    pickle.dump(mv, open(a.sortie, 'wb'))
    print(f'{a.sortie} : passage {a.de} à {a.a} s remplacé (bras {a.bras})')


if __name__ == '__main__':
    main()
