"""Vidéo MuJoCo d'un scénario : le modèle G1 suit la décision de pivot.py.

python sim/simulation.py sur_le_cote          -> sim/videos/sur_le_cote.mp4
python sim/simulation.py tous                  -> toutes les vidéos
python sim/simulation.py tous --phase 1        -> phase 1, torse seul : sim/videos/buste_*.mp4

Rendu cinématique : on impose l'orientation du robot. Sur le vrai G1, la rotation est faite
par le contrôleur de marche Unitree (mode actif), comme avec le stick de la télécommande.
Modèle : variable G1_MODELE, sinon le modèle 29 DDL du dépôt g1_controller_app voisin.
"""
import math, os, sys
import numpy as np
import mujoco
import imageio.v2 as imageio
from PIL import Image, ImageDraw, ImageFont

from monde import SCENARIOS, simuler

ICI = os.path.dirname(os.path.abspath(__file__))
MODELE = os.environ.get('G1_MODELE', os.path.join(ICI, '..', '..', 'g1_controller_app', 'g1_controller_app',
                                                    'robot_backend', 'g1_model_rh56', 'g1_29dof_inspire_rh56.xml'))
L, H, FPS = 1280, 720, 25
HAUTEUR_BASSIN = 0.793
CYAN = (34, 211, 238)


def construire(n_visiteurs):
    spec = mujoco.MjSpec.from_file(os.path.abspath(MODELE))
    monde = spec.worldbody
    for i in range(n_visiteurs):
        b = monde.add_body(name=f'visiteur{i}', mocap=True, pos=[5, 0, 0])
        couleur = [0.95, 0.55, 0.15, 1] if i == 0 else [0.55, 0.35, 0.9, 1]
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[0.17, 0.55, 0], pos=[0, 0, 0.75], rgba=couleur,
                   contype=0, conaffinity=0)
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.12, 0, 0], pos=[0, 0, 1.55], rgba=[0.96, 0.8, 0.68, 1],
                   contype=0, conaffinity=0)
    # repère de l'entrée : une bande cyan au sol devant le robot
    monde.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.02, 1.2, 0.002], pos=[4.0, 0, 0.002],
                   rgba=[0.13, 0.83, 0.93, 1], contype=0, conaffinity=0)
    return spec.compile()


def police(taille):
    for f in ('segoeui.ttf', 'arial.ttf', 'DejaVuSans.ttf'):
        try:
            return ImageFont.truetype(f, taille)
        except OSError:
            pass
    return ImageFont.load_default()


F_TITRE, F_TEXTE, F_PETIT = police(30), police(22), police(17)


def carte(e, taille=300, echelle=48):
    """Mini-carte vue de dessus : robot, direction du bassin et de la tête, champ de la caméra, visiteurs."""
    im = Image.new('RGBA', (taille, taille), (10, 14, 22, 215))
    d = ImageDraw.Draw(im)
    cx, cy = taille // 2, taille // 2 + 40

    def pt(x, y):  # monde (x devant, y à gauche) -> image (haut = devant)
        return cx - y * echelle, cy - x * echelle

    for r in (1, 2, 3):
        d.ellipse([cx - r * echelle, cy - r * echelle, cx + r * echelle, cy + r * echelle], outline=(40, 50, 64))
    d.line([pt(4.0, -1.2), pt(4.0, 1.2)], fill=CYAN, width=3)
    tete = e['lacet'] + e['taille']
    demi = math.radians(40)
    a, b = pt(6 * math.cos(tete + demi), 6 * math.sin(tete + demi)), pt(6 * math.cos(tete - demi), 6 * math.sin(tete - demi))
    d.polygon([(cx, cy), a, b], fill=(34, 211, 238, 40))
    for x, y in e['visiteurs']:
        px, py = pt(x, y)
        d.ellipse([px - 7, py - 7, px + 7, py + 7], fill=(245, 140, 40))
    lc = pt(0.9 * math.cos(e['lacet']), 0.9 * math.sin(e['lacet']))
    d.line([(cx, cy), lc], fill=(220, 225, 232), width=5)
    tc = pt(1.3 * math.cos(tete), 1.3 * math.sin(tete))
    d.line([(cx, cy), tc], fill=CYAN, width=3)
    d.ellipse([cx - 9, cy - 9, cx + 9, cy + 9], fill=(220, 225, 232))
    d.text((10, 8), 'vue de dessus', font=F_PETIT, fill=(150, 160, 175))
    d.text((10, taille - 50), '— orientation du robot', font=F_PETIT, fill=(220, 225, 232))
    d.text((10, taille - 28), '— champ de la caméra', font=F_PETIT, fill=CYAN)
    return im


def video(nom, phase=2):
    journal = simuler(nom, phase=phase)
    n_vis = len(SCENARIOS[nom][1])
    m = construire(n_vis)
    d = mujoco.MjData(m)
    j_taille = m.joint('waist_yaw_joint').qposadr[0]
    # bras le long du corps, avant-bras légèrement pliés (pose d'accueil)
    coudes = [m.joint(n).qposadr[0] for n in ('left_elbow_joint', 'right_elbow_joint')]
    mocaps = [m.body(f'visiteur{i}').mocapid[0] for i in range(n_vis)]
    r = mujoco.Renderer(m, H, L)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.9, 0.5, 0.8]; cam.distance = 4.4; cam.azimuth = 90; cam.elevation = -18
    opt = mujoco.MjvOption()
    sortie = os.path.join(ICI, 'videos', ('buste_' if phase == 1 else '') + nom + '.mp4')
    os.makedirs(os.path.dirname(sortie), exist_ok=True)
    pas = max(1, round(1 / (FPS * (journal[1]['t'] - journal[0]['t']))))
    with imageio.get_writer(sortie, fps=FPS, codec='libx264', quality=8, macro_block_size=8) as w:
        for e in journal[::pas]:
            d.qpos[:3] = [0, 0, HAUTEUR_BASSIN]
            d.qpos[3:7] = [math.cos(e['lacet'] / 2), 0, 0, math.sin(e['lacet'] / 2)]
            d.qpos[j_taille] = e['taille']
            for c in coudes:
                d.qpos[c] = 1.1
            for k, mid in enumerate(mocaps):
                p = e['visiteurs'][k] if k < len(e['visiteurs']) else None
                d.mocap_pos[mid] = [p[0], p[1], 0] if p else [0, 0, -10]
            mujoco.mj_forward(m, d)
            r.update_scene(d, cam, opt)
            im = Image.fromarray(r.render()).convert('RGBA')
            im.alpha_composite(carte(e), (L - 320, 20))
            dr = ImageDraw.Draw(im)
            dr.rectangle([0, 0, 700, 150], fill=(10, 14, 22, 200))
            titre = 'phase 1 · torse' if phase == 1 else 'phase 2 · pivot'
            dr.text((20, 14), f'borne2life · {titre} · {nom.replace("_", " ")}', font=F_TITRE, fill=(255, 255, 255))
            dr.text((20, 58), f't = {e["t"]:5.1f} s    état : {e["etat"]}', font=F_TEXTE, fill=CYAN)
            if phase == 1:
                ligne = f'torse {math.degrees(e["taille"]):+6.1f}°   pieds fixes'
            else:
                ligne = f'orientation {math.degrees(e["lacet"]):+6.1f}°   rotation {e["vitesse"]:+.2f} rad/s'
            dr.text((20, 90), ligne, font=F_TEXTE, fill=(220, 225, 232))
            w.append_data(np.asarray(im.convert('RGB')))
    r.close()
    print('ok', os.path.relpath(sortie, ICI))


if __name__ == '__main__':
    args = sys.argv[1:]
    phase = 2
    if '--phase' in args:
        i = args.index('--phase'); phase = int(args[i + 1]); del args[i:i + 2]
    noms = list(SCENARIOS) if args == ['tous'] else args or ['sur_le_cote']
    for n in noms:
        video(n, phase)
