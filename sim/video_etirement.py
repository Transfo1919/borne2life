"""Vidéo de l'étirement de l'épaule : le modèle du G1 (MuJoCo) joue la séquence de robot/etirement.py.

Pose seulement (pas de physique, le bassin est tenu) : sert à voir le geste et à vérifier que les
bras ne touchent ni le corps ni l'autre bras. L'écart est mesuré sur les vraies pièces (sommets des
maillages, comme mouvement/corriger_contacts.py), pas sur l'enveloppe de MuJoCo qui est trop grosse.

  python sim/video_etirement.py        (mujoco, scipy, imageio, pillow)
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
sys.path.insert(0, os.path.join(ICI, '..', 'mouvement'))
import corriger_contacts as cc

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


def main():
    m = mujoco.MjModel.from_xml_path(SCENE)
    m.vis.global_.offwidth, m.vis.global_.offheight = max(m.vis.global_.offwidth, L), max(m.vis.global_.offheight, H)
    d = mujoco.MjData(m)
    adr = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n + '_joint')] for n in NOMS]
    cc.charger()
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
                q29 = np.zeros(29)
                q29[15:29], q29[12:15] = q[:14], q[14:17]
                ecart = cc.ecart(q29) / 100
                if ecart < ecart_mini[0]:
                    ecart_mini[:] = [ecart, 'bras/bras ou avant-bras/torse', k * et.DT]
            if k % pas:
                continue
            moitie = []
            for c in vues:
                r.update_scene(d, c)
                moitie.append(r.render())
            im = Image.fromarray(np.hstack(moitie))
            dr = ImageDraw.Draw(im)
            dr.rectangle((0, 0, 560, 112), fill=(10, 16, 34))
            dr.text((20, 12), 'borne2life · étirement de l\'épaule', font=f_titre, fill=(255, 255, 255))
            dr.text((20, 64), f't = {k * et.DT:4.1f} s   {nom}', font=f_texte, fill=(120, 220, 255))
            w.append_data(np.asarray(im))
    print(f'ok {sortie} | plus petit écart entre un bras et le reste du corps : {ecart_mini[0] * 100:.1f} cm '
          f'({ecart_mini[1]}, à t = {ecart_mini[2]:.1f} s)')


if __name__ == '__main__':
    main()
