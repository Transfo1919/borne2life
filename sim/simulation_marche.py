"""Vidéo avec de vrais pas : la décision de pivot.py pilote la marche simulée du G1.

La politique de marche officielle Unitree (unitree_rl_gym, BSD-3) reçoit la consigne
(0, 0, vitesse de rotation), comme le stick de rotation de la télécommande, et la
physique MuJoCo fait les pas. Modèle : G1 12 articulations des jambes (celui pour lequel
la politique a été entraînée ; le haut du corps est rigide).

Prérequis : git clone https://github.com/unitreerobotics/unitree_rl_gym externe/unitree_rl_gym

python sim/simulation_marche.py sur_le_cote      -> sim/videos/marche_sur_le_cote.mp4
python sim/simulation_marche.py tous
"""
import math, os, sys
import numpy as np
import mujoco
import torch
import imageio.v2 as imageio
from PIL import Image, ImageDraw

from monde import SCENARIOS, ramener
from pivot import Pivot, Visiteur
from simulation import carte, F_TITRE, F_TEXTE, CYAN, L, H, FPS

ICI = os.path.dirname(os.path.abspath(__file__))
GYM = os.environ.get('UNITREE_RL_GYM', os.path.join(ICI, '..', 'externe', 'unitree_rl_gym'))
SCENE = os.path.join(GYM, 'resources', 'robots', 'g1_description', 'scene.xml')
POLITIQUE = os.path.join(GYM, 'deploy', 'pre_train', 'g1', 'motion.pt')

# valeurs du fichier deploy/deploy_mujoco/configs/g1.yaml d'Unitree
DT, DECIMATION = 0.002, 10
KP = np.array([100, 100, 100, 150, 40, 40] * 2, dtype=np.float32)
KD = np.array([2, 2, 2, 4, 2, 2] * 2, dtype=np.float32)
DEFAUT = np.array([-0.1, 0, 0, 0.3, -0.2, 0] * 2, dtype=np.float32)
ECHELLE_CMD = np.array([2.0, 2.0, 0.25], dtype=np.float32)


def gravite(q):
    w, x, y, z = q
    return np.array([2 * (-z * x + w * y), -2 * (z * y + w * x), 1 - 2 * (w * w + z * z)])


def lacet_de(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def construire(n_visiteurs):
    spec = mujoco.MjSpec.from_file(SCENE)
    for i in range(n_visiteurs):
        b = spec.worldbody.add_body(name=f'visiteur{i}', mocap=True, pos=[5, 0, -10])
        coul = [0.95, 0.55, 0.15, 1] if i == 0 else [0.55, 0.35, 0.9, 1]
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[0.17, 0.55, 0], pos=[0, 0, 0.75], rgba=coul,
                   contype=0, conaffinity=0)
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.12, 0, 0], pos=[0, 0, 1.55],
                   rgba=[0.96, 0.8, 0.68, 1], contype=0, conaffinity=0)
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.02, 1.2, 0.002], pos=[4.0, 0, 0.002],
                            rgba=[0.13, 0.83, 0.93, 1], contype=0, conaffinity=0)
    spec.visual.global_.offwidth, spec.visual.global_.offheight = L, H
    m = spec.compile()
    m.opt.timestep = DT
    return m


def video(nom):
    duree, trajets = SCENARIOS[nom]
    m = construire(len(trajets))
    d = mujoco.MjData(m)
    d.qpos[7:19] = DEFAUT
    mujoco.mj_forward(m, d)
    pol = torch.jit.load(POLITIQUE)
    action = np.zeros(12, dtype=np.float32)
    cible = DEFAUT.copy()
    mocaps = [m.body(f'visiteur{i}').mocapid[0] for i in range(len(trajets))]
    piv = Pivot()
    r = mujoco.Renderer(m, H, L)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.9, 0.5, 0.75]; cam.distance = 4.4; cam.azimuth = 90; cam.elevation = -18
    sortie = os.path.join(ICI, 'videos', f'marche_{nom}.mp4')
    compteur, image_toutes = 0, round(1 / (FPS * DT * DECIMATION))
    tombe = False
    with imageio.get_writer(sortie, fps=FPS, codec='libx264', quality=8, macro_block_size=8) as w:
        for k in range(int(duree / (DT * DECIMATION))):
            t = k * DT * DECIMATION
            positions = [p for p in (f(t) for f in trajets) if p is not None]
            base = d.qpos[:2]
            lacet = lacet_de(d.qpos[3:7])
            vus = [Visiteur(ramener(math.atan2(y - base[1], x - base[0]) - lacet), math.hypot(x - base[0], y - base[1]))
                   for x, y in positions]
            vitesse, etat = piv.pas(vus)
            cmd = np.array([0, 0, vitesse], dtype=np.float32)
            for i, mid in enumerate(mocaps):
                p = trajets[i](t)
                d.mocap_pos[mid] = [p[0], p[1], 0] if p else [0, 0, -10]
            for _ in range(DECIMATION):
                d.ctrl[:] = (cible - d.qpos[7:]) * KP - d.qvel[6:] * KD
                mujoco.mj_step(m, d)
                compteur += 1
            phase = (compteur * DT) % 0.8 / 0.8
            obs = np.concatenate([d.qvel[3:6] * 0.25, gravite(d.qpos[3:7]), cmd * ECHELLE_CMD,
                                  d.qpos[7:19] - DEFAUT, d.qvel[6:18] * 0.05, action,
                                  [math.sin(2 * math.pi * phase), math.cos(2 * math.pi * phase)]]).astype(np.float32)
            action = pol(torch.from_numpy(obs).unsqueeze(0)).detach().numpy().squeeze()
            cible = action * 0.25 + DEFAUT
            if d.qpos[2] < 0.5:
                tombe = True
            if k % image_toutes == 0:
                cam.lookat[:2] = [d.qpos[0] + 0.9, d.qpos[1] + 0.5]
                r.update_scene(d, cam)
                im = Image.fromarray(r.render()).convert('RGBA')
                e = dict(lacet=lacet, taille=0.0, visiteurs=[(x - base[0], y - base[1]) for x, y in positions])
                im.alpha_composite(carte(e), (L - 320, 20))
                dr = ImageDraw.Draw(im)
                dr.rectangle([0, 0, 600, 150], fill=(10, 14, 22, 200))
                dr.text((20, 14), f'borne2life · marche · {nom.replace("_", " ")}', font=F_TITRE, fill=(255, 255, 255))
                dr.text((20, 58), f't = {t:5.1f} s    état : {etat}', font=F_TEXTE, fill=CYAN)
                dr.text((20, 90), f'orientation {math.degrees(lacet):+6.1f}°   consigne {vitesse:+.2f} rad/s'
                                  f'   hauteur {d.qpos[2]:.2f} m', font=F_TEXTE, fill=(220, 225, 232))
                w.append_data(np.asarray(im.convert('RGB')))
    r.close()
    print('ok', os.path.relpath(sortie, ICI), '| TOMBÉ' if tombe else '| debout tout du long',
          f'| dérive {np.linalg.norm(d.qpos[:2]):.2f} m')


if __name__ == '__main__':
    noms = list(SCENARIOS) if sys.argv[1:] == ['tous'] else sys.argv[1:] or ['sur_le_cote']
    for n in noms:
        video(n)
