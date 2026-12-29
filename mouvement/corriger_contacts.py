"""Mouvement GMR (.pkl) -> mouvement des bras pour robot/etirement.py (.json), sans contact.

GMR recopie l'humain, qui plaque un bras contre l'autre : sur le G1 les pièces se rentrent dedans.
Pour chaque image, on cherche la plus petite retouche des épaules et des coudes qui garde au moins
MARGE cm entre les deux bras et entre les avant-bras et le torse (mesure sur les vraies pièces,
pas sur l'enveloppe de MuJoCo), puis on lisse les retouches dans le temps et on revérifie tout.
La taille reste à 0 (le robot la tient à sa position mesurée), les jambes ne sont pas utilisées.

  python corriger_contacts.py etirement_epaule_g1_motion.pkl ../robot/etirement_epaule.json

Calcul long (quelques minutes) : à lancer sur le PC de calcul (python avec mujoco et scipy).
"""
import json
import os
import pickle
import sys
from multiprocessing import Pool

import mujoco
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree

ICI = os.path.dirname(os.path.abspath(__file__))
SCENE = os.path.join(ICI, '..', 'externe', 'unitree_rl_gym', 'resources', 'robots', 'g1_description', 'scene_29dof.xml')
MARGE = 3.0         # cm visés à la correction
MARGE_FINALE = 2.5  # cm à tenir après lissage, sinon on recommence avec une marge plus grande
GRILLE = 0.006     # m : erreur de mesure de quelques mm, négligeable devant la marge
PAS_IMAGES = 3      # une image sur 3 est corrigée, les autres sont interpolées
BRAS = list(range(15, 29))   # indices des bras dans dof_pos (ordre du modèle g1_29dof)
TAILLE = [12, 13, 14]
# articulations retouchées : épaules (tangage, roulis, lacet) et coudes, des deux côtés
RETOUCHE = [15, 16, 17, 18, 22, 23, 24, 25]
PIECES = ['shoulder_yaw_link', 'elbow_link', 'wrist_roll_link', 'wrist_pitch_link', 'wrist_yaw_link']

m = d = None
TORSE = None


def charger():
    global m, d, VERTS, BORNES
    m = mujoco.MjModel.from_xml_path(SCENE)
    d = mujoco.MjData(m)
    VERTS = {}
    for b in ['torso_link'] + [f'{c}_{p}' for c in ('left', 'right') for p in PIECES]:
        bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b)
        VERTS[b] = [(g, alleger(m.mesh_vert[m.mesh_vertadr[m.geom_dataid[g]]:][:m.mesh_vertnum[m.geom_dataid[g]]]))
                    for g in range(m.ngeom) if m.geom_bodyid[g] == bid and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
    BORNES = np.array([m.jnt_range[1 + i] for i in range(29)])
    global PAIRES
    geoms = {c: [g for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and
                 mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) in [f'{c}_{p}' for p in PIECES]]
             for c in ('left', 'right')}
    PAIRES = [(a, b) for a in geoms['left'] for b in geoms['right']]


def alleger(V):
    """Un sommet par cube de GRILLE m : les maillages ont jusqu'à 70 000 sommets, c'est beaucoup trop lent."""
    _, i = np.unique(np.floor(V / GRILLE), axis=0, return_index=True)
    return V[np.sort(i)]


def points(b):
    return np.vstack([V @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g] for g, V in VERTS[b]])


def ecart(q):
    """Plus petit écart (cm), négatif si les pièces se rentrent dedans.
    Bras contre bras : enveloppes des pièces (mj_geomDistance), qui donnent la profondeur d'enfoncement ;
    elles sont un peu plus grosses que les pièces, la mesure est donc prudente.
    Avant-bras contre torse : vrais sommets, car l'enveloppe du torse remplit le creux des épaules.
    L'épaule colle au torse par construction, elle n'est pas comptée contre lui."""
    d.qpos[:] = 0
    d.qpos[2] = 0.79
    d.qpos[3] = 1
    d.qpos[7:] = q
    mujoco.mj_kinematics(m, d)
    global TORSE
    if TORSE is None:                  # la taille est figée à 0 : le torse ne bouge jamais, on le prépare une fois
        TORSE = cKDTree(points('torso_link'))
    torse = TORSE
    e = min(torse.query(points(f'{c}_{p}'))[0].min() for c in ('left', 'right') for p in PIECES[1:])
    for a, b in PAIRES:
        e = min(e, mujoco.mj_geomDistance(m, d, a, b, 0.2, None))
    return e * 100


def corriger(q, marge, avant):
    """Retouche o (rad) des articulations RETOUCHE : petite, proche de celle de l'image d'avant (sinon
    la solution saute d'un côté à l'autre et le lissage retombe dans le contact), écart >= marge."""
    q = np.array(q)
    o = avant.copy()

    def cout(o):
        x = q.copy()
        x[RETOUCHE] = np.clip(q[RETOUCHE] + o, BORNES[RETOUCHE, 0], BORNES[RETOUCHE, 1])
        e = ecart(x)
        return (np.sum(np.degrees(o) ** 2) / 100 + np.sum(np.degrees(o - avant) ** 2) / 10
                + 50 * max(0.0, marge - e) ** 2), e

    c, e = cout(o)
    for pas in np.radians([4, 2, 1]):
        mieux = True
        while mieux:
            mieux = False
            for j in range(len(o)):
                for s in (pas, -pas):
                    o2 = o.copy()
                    o2[j] += s
                    c2, e2 = cout(o2)
                    if c2 < c - 1e-9:
                        o, c, e, mieux = o2, c2, e2, True
    return o, e


def verifier(args):
    if m is None:
        charger()
    return ecart(np.array(args))


def main():
    source, sortie = sys.argv[1], sys.argv[2]
    charger()
    mv = pickle.load(open(source, 'rb'))
    fps = mv['fps']
    q = np.array(mv['dof_pos'], dtype=float)
    q[:, TAILLE] = 0
    q[:, BRAS] = gaussian_filter1d(q[:, BRAS], 2, axis=0)   # enlève les tremblements de l'estimation
    n = len(q)
    cles = list(range(0, n, PAS_IMAGES)) + ([n - 1] if (n - 1) % PAS_IMAGES else [])
    marge = MARGE
    with Pool(os.cpu_count()) as P:
        while True:
            res, o = [], np.zeros(len(RETOUCHE))
            for k, i in enumerate(cles):          # dans l'ordre : chaque image part de la précédente
                o, e = corriger(q[i], marge, o)
                res.append((o, e))
                if k % 20 == 0:
                    print(f'  image {k + 1}/{len(cles)}', flush=True)
            O = np.array([r[0] for r in res])
            Ot = np.stack([np.interp(np.arange(n), cles, O[:, j]) for j in range(len(RETOUCHE))], 1)
            Ot = gaussian_filter1d(Ot, 4, axis=0)
            qc = q.copy()
            qc[:, RETOUCHE] += Ot
            qc[:, RETOUCHE] = np.clip(qc[:, RETOUCHE], BORNES[RETOUCHE, 0], BORNES[RETOUCHE, 1])
            ecarts = P.map(verifier, list(qc), chunksize=8)
            pire = min(ecarts)
            print(f'marge visée {marge:.1f} cm : pire écart après lissage {pire:.1f} cm,'
                  f' retouche maxi {np.degrees(np.abs(Ot)).max():.0f}°')
            if pire >= MARGE_FINALE:
                break
            marge += 1.0
            if marge > MARGE + 4:
                raise SystemExit(f'impossible de tenir {MARGE_FINALE} cm : pire écart {pire:.1f} cm '
                                 f'à {int(np.argmin(ecarts)) / fps:.1f} s')
    noms = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, 1 + i).replace('_joint', '') for i in BRAS]
    json.dump({'source': os.path.basename(source), 'fps': fps, 'articulations': noms,
               'ecart_mini_cm': round(float(pire), 1),
               'images': [[round(float(v), 4) for v in ligne] for ligne in qc[:, BRAS]]},
              open(sortie, 'w'), separators=(',', ':'))
    print(f'{sortie} : {n} images à {fps} images/s, écart mini {pire:.1f} cm')


if __name__ == '__main__':
    main()
