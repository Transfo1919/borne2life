"""Vidéo de l'étirement des coudes : le modèle du G1 (MuJoCo) joue la séquence de robot/etirement.py.

Pose seulement (pas de physique, le bassin est tenu) : sert à voir le geste et à vérifier que les
bras ne touchent ni le corps ni l'autre bras.   python sim/video_etirement.py
"""
import math
import os
import sys

import imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ICI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(ICI, '..', 'robot'))
import etirement as et

SCENE = os.path.join(ICI, '..', 'externe', 'unitree_rl_gym', 'resources', 'robots', 'g1_description', 'scene_29dof.xml')
NOMS = ['left_shoulder_pitch', 'left_shoulder_roll', 'left_shoulder_yaw', 'left_elbow',
        'left_wrist_roll', 'left_wrist_pitch', 'left_wrist_yaw',
        'right_shoulder_pitch', 'right_shoulder_roll', 'right_shoulder_yaw', 'right_elbow',
        'right_wrist_roll', 'right_wrist_pitch', 'right_wrist_yaw',
        'waist_yaw', 'waist_roll', 'waist_pitch']
# bras au repos, à peu près comme le robot debout en mode actif
BASE = [0.2, 0.2, 0.0, 0.9, 0.0, 0.0, 0.0, 0.2, -0.2, 0.0, 0.9, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
L, H, FPS = 1280, 720, 25


def police(t):
    for f in ('C:/Windows/Fonts/segoeui.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'):
        if os.path.exists(f):
            return ImageFont.truetype(f, t)
    return ImageFont.load_default()


def nom_corps(m, b):
    return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)


def paires_a_surveiller(m):
    """Paires (géométrie d'un bras, géométrie d'ailleurs) : toutes les formes, collision ou non.
    On ignore les morceaux voisins d'un même bras (ils se touchent par construction)."""
    def cote(b):
        n = nom_corps(m, b)
        for c in ('left', 'right'):
            if n.startswith(c) and any(k in n for k in ('shoulder', 'elbow', 'wrist', 'hand', 'rubber')):
                return c
        return None
    bras = [g for g in range(m.ngeom) if cote(m.geom_bodyid[g]) and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
    autres = [g for g in range(m.ngeom) if m.geom_bodyid[g] != 0 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
    paires = []
    for g1 in bras:
        b1, c1 = m.geom_bodyid[g1], cote(m.geom_bodyid[g1])
        for g2 in autres:
            b2 = m.geom_bodyid[g2]
            if cote(b2) == c1:
                continue                       # même bras
            if any(k in nom_corps(m, b1) for k in ('shoulder_pitch', 'shoulder_roll')) and 'torso' in nom_corps(m, b2):
                continue                       # l'articulation de l'épaule est collée au torse par construction
            if g2 in bras and g2 < g1:
                continue                       # gauche-droite déjà compté
            paires.append((g1, g2))
    return paires


def ecart_min(m, d, paires):
    meilleur, ou = 1e9, ''
    for g1, g2 in paires:
        e = mujoco.mj_geomDistance(m, d, g1, g2, 0.2, None)
        if e < meilleur:
            meilleur, ou = e, f'{nom_corps(m, m.geom_bodyid[g1])} / {nom_corps(m, m.geom_bodyid[g2])}'
    return meilleur, ou


def main():
    m = mujoco.MjModel.from_xml_path(SCENE)
    m.vis.global_.offwidth, m.vis.global_.offheight = max(m.vis.global_.offwidth, L), max(m.vis.global_.offheight, H)
    d = mujoco.MjData(m)
    adr = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n + '_joint')] for n in NOMS]
    paires = paires_a_surveiller(m)
    r = mujoco.Renderer(m, H, L // 2)
    vues = []
    for az in (180, 125):
        c = mujoco.MjvCamera(); c.lookat[:] = [0, 0, 1.0]; c.distance = 2.6; c.azimuth = az; c.elevation = -8
        vues.append(c)
    f_titre, f_texte = police(34), police(24)
    ecart_mini = [1e9, '', 0.0]
    sortie = os.path.join(ICI, 'videos', 'etirement.mp4')
    pas = round(1 / (FPS * et.DT))
    images = list(et.echantillons(BASE))
    images = [(BASE, 'repos')] * (FPS // 2 * pas) + images + [(BASE, 'repos')] * (FPS * pas)
    with imageio.get_writer(sortie, fps=FPS, codec='libx264', quality=8, macro_block_size=8) as w:
        for k, (q, nom) in enumerate(images):
            mujoco.mj_resetData(m, d)
            d.qpos[2] = 0.79
            for i, a in enumerate(adr):
                d.qpos[a] = q[i]
            mujoco.mj_forward(m, d)
            if k % 5 == 0:
                ecart, ou = ecart_min(m, d, paires)
                if ecart < ecart_mini[0]:
                    ecart_mini[:] = [ecart, ou, k * et.DT]
            if k % pas:
                continue
            moitie = []
            for c in vues:
                r.update_scene(d, c)
                moitie.append(r.render())
            im = Image.fromarray(np.hstack(moitie))
            dr = ImageDraw.Draw(im)
            dr.rectangle((0, 0, 560, 112), fill=(10, 16, 34))
            dr.text((20, 12), 'borne2life · étirement des coudes', font=f_titre, fill=(255, 255, 255))
            dr.text((20, 64), f't = {k * et.DT:4.1f} s   {nom}', font=f_texte, fill=(120, 220, 255))
            w.append_data(np.asarray(im))
    print(f'ok {sortie} | plus petit écart entre un bras et le reste du corps : {ecart_mini[0] * 100:.1f} cm '
          f'({ecart_mini[1]}, à t = {ecart_mini[2]:.1f} s)')


if __name__ == '__main__':
    main()
