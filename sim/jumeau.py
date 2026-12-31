"""Jumeau numérique du G1 (29 articulations) pour tester les programmes d'essai sans le robot.

Il suit les mêmes règles que le robot :
- même réseau (DDS, SDK Unitree) : publie rt/lowstate, écoute rt/arm_sdk (poids en motor_cmd[29].q) ;
- mêmes modes, demandés par le même service « sport » (lecture 7001, changement 7101) ou par les
  boutons de la page web, qui jouent le rôle de la télécommande :
    0   couple nul     : aucun couple, le robot s'effondre
    1   Damp           : moteurs amortis seulement, le robot ne se tient PAS, il tombe
    4   Locked Standing: se relève (depuis Damp, s'il pend au harnais) et tient debout
    500 Start (actif)  : debout, rt/arm_sdk pris en compte
    501 Regular        : idem 500
  Ordre accepté : Damp -> 4 -> 500, comme à la télécommande. 4 est refusé si le robot est au sol.
- démarrage en Damp, comme le robot à l'allumage.
- harnais (par défaut) : corde attachée au haut du torse, avec un peu de mou quand il est debout.
  En Damp il pend au harnais ; avec --sans-harnais il tombe par terre.

Hypothèses (le contrôleur Unitree est fermé) :
- en 4 / 500 / 501 l'équilibre est remplacé par un bassin tenu : l'équilibre n'est PAS simulé ;
- rt/arm_sdk n'est pris en compte qu'en 500 / 501, mélangé avec la pose tenue selon le poids :
    cible = (1 - poids) * pose + poids * consigne,  kp et kd mélangés de la même façon.

Réseau : domaine DDS 1, interface lo. Il ne peut pas parler au vrai robot (domaine 0, eth0).
Flux en direct : http://<pc>:8765/

Lancement (PC de calcul) :
  MUJOCO_GL=egl ~/miniconda3/envs/jumeau/bin/python jumeau.py
Options : --sans-harnais        démarre sans harnais (bouton « Enlever le harnais » sur la page en cours de route,
                                POST /harnais?etat=enlever ; « Raccrocher » = remise à zéro avec harnais, en Damp)
          --penche 6 --a 20     bassin incliné de 6° à t = 20 s (pour déclencher les sécurités)
          --coupure garde|relache  ce que fait le contrôleur si rt/arm_sdk se tait
          --accueil           le robot dans l'accueil de l'agence (accueil.py) : murs, limites couloir et
                              escalier, caméra au plafond (GET /plafond), marqueur AprilTag sur la tête
"""
import argparse
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import mujoco
import numpy as np
import torch

import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from humain import Visiteur
from monde import SCENARIOS, trajet  # trajets de visiteurs (même fichier que les vidéos de simulation)
import accueil
import unitree_sdk2py.core.channel as canal
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.rpc.server import Server

MODELE = os.path.expanduser('~/unitree_mujoco/unitree_robots/g1/scene_29dof.xml')
DT = 0.002                 # pas physique
ETAT_TOUTES = 5            # rt/lowstate à 100 Hz
IMAGE_TOUTES = 25          # image à 20 Hz
L, H = 960, 540
SILENCE = 0.1              # s sans rt/arm_sdk = canal considéré muet
MOU = 0.03                 # m de mou de la corde quand le robot est debout
RELEVE = 2.0               # s pour se relever en Locked Standing
AU_SOL = 0.45              # m : bassin plus bas = robot au sol

# Marche (API 7105 SetVelocity, LocoClient.Move) : le contrôleur Unitree est fermé ; on le remplace
# par la politique de marche publiée par Unitree (unitree_rl_gym, deploy/pre_train/g1/motion.pt, BSD-3),
# avec les valeurs de deploy/deploy_mujoco/configs/g1.yaml. Pas le vrai contrôleur : une doublure.
POLITIQUE = os.path.expanduser(os.environ.get('G1_POLITIQUE', '~/unitree_rl_gym/deploy/pre_train/g1/motion.pt'))
DECIMATION = 10                                   # politique à 50 Hz
KP_PAS = np.array([100, 100, 100, 150, 40, 40] * 2, dtype=float)
KD_PAS = np.array([2, 2, 2, 4, 2, 2] * 2, dtype=float)
JAMBES = np.array([-0.1, 0, 0, 0.3, -0.2, 0] * 2, dtype=np.float32)
ECHELLE_CMD = np.array([2.0, 2.0, 0.25], dtype=np.float32)
PERIODE = 0.8              # cycle de pas de la politique (s)
FIN_DE_PAS = 0.4           # s de consigne nulle avant de se figer, au prochain double appui
RAMPE_MARCHE = 1.0         # rad/s² et m/s² : la consigne monte et descend progressivement
VITESSE_MAX = (0.6, 0.3, 1.0)   # bornes vx, vy, vyaw appliquées par le jumeau (hypothèse)
CHAMP_CAMERA = math.radians(80)   # caméra du nez, tourne avec le torse
N_VISITEURS = 2
TENUES = [([0.85, 0.45, 0.15, 1], [0.18, 0.22, 0.35, 1], [0.2, 0.13, 0.08, 1]),     # pull orange, jean
          ([0.45, 0.3, 0.7, 1], [0.25, 0.25, 0.27, 1], [0.08, 0.07, 0.07, 1])]      # veste violette, pantalon gris
VISITEURS = []                # remplie par construire()

NOMS = ['left_hip_pitch', 'left_hip_roll', 'left_hip_yaw', 'left_knee', 'left_ankle_pitch', 'left_ankle_roll',
        'right_hip_pitch', 'right_hip_roll', 'right_hip_yaw', 'right_knee', 'right_ankle_pitch', 'right_ankle_roll',
        'waist_yaw', 'waist_roll', 'waist_pitch',
        'left_shoulder_pitch', 'left_shoulder_roll', 'left_shoulder_yaw', 'left_elbow',
        'left_wrist_roll', 'left_wrist_pitch', 'left_wrist_yaw',
        'right_shoulder_pitch', 'right_shoulder_roll', 'right_shoulder_yaw', 'right_elbow',
        'right_wrist_roll', 'right_wrist_pitch', 'right_wrist_yaw']

MODES = {0: 'couple nul', 1: 'Damp', 4: 'Locked Standing', 500: 'Start (actif)', 501: 'Regular'}
DEBOUT = (4, 500, 501)
ARM_SDK_ACCEPTE = (500, 501)

# pose tenue par le « contrôleur Unitree » simplifié
POSE = np.zeros(29)
POSE[0:6] = POSE[6:12] = [-0.1, 0, 0, 0.3, -0.2, 0]
POSE[15:19] = [0.2, 0.25, 0, 0.9]
POSE[22:26] = [0.2, -0.25, 0, 0.9]
KP = np.array([150] * 12 + [200] * 3 + [60] * 14, dtype=float)
KD = np.array([4] * 12 + [5] * 3 + [1.5] * 14, dtype=float)
KD_DAMP = np.array([3] * 12 + [3] * 3 + [1] * 14, dtype=float)


def construire(avec_accueil=False):
    spec = mujoco.MjSpec.from_file(MODELE)
    pos_bassin = list(spec.body('pelvis').pos)
    # tenue du bassin (remplace l'équilibre en mode debout) ; quaternion relatif nul = MuJoCo garde
    # la pose relative initiale (anchor 3, relpose 7, torquescale 1, réserve 1)
    spec.worldbody.add_body(name='tenue', mocap=True, pos=pos_bassin)
    spec.add_equality(type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_BODY,
                      name1='pelvis', name2='tenue', data=[0] * 10 + [1, 0])
    # harnais : corde attachée au haut du torse ; longueur mesurée robot debout, plus un peu de mou.
    # Toujours présente dans le modèle, activée ou non (on peut l'enlever en cours de route).
    m = spec.compile(); d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    haut = d.body('torso_link').xpos + [0, 0, 0.35 + 0.6]
    spec.body('torso_link').add_site(name='harnais_bas', pos=[0, 0, 0.35])
    spec.worldbody.add_site(name='harnais_haut', pos=list(haut))
    corde = spec.add_tendon(name='corde', limited=mujoco.mjtLimited.mjLIMITED_TRUE,
                            range=[0, 0.6 + MOU], width=0.006, rgba=[0.95, 0.6, 0.1, 1])
    corde.wrap_site('harnais_haut'); corde.wrap_site('harnais_bas')
    VISITEURS.clear()                 # visiteurs : personnages sans contact, déplacés par scénario (humain.py)
    for i, (haut, bas, cheveux) in enumerate(TENUES[:N_VISITEURS]):
        VISITEURS.append(Visiteur(spec, mujoco, f'visiteur{i}', haut, bas, cheveux))
    spec.visual.global_.offwidth, spec.visual.global_.offheight = L, H
    if avec_accueil:
        accueil.ajouter(spec, mujoco)
        spec.visual.global_.offwidth = max(L, accueil.CAMERA_TAILLE[0])
        spec.visual.global_.offheight = max(H, accueil.CAMERA_TAILLE[1])
    m = spec.compile()
    m.opt.timestep = DT
    return m


def gravite(q):
    w, x, y, z = q
    return np.array([2 * (-z * x + w * y), -2 * (z * y + w * x), 1 - 2 * (w * w + z * z)])


def quat_lacet(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Jumeau:
    def __init__(self, a):
        self.a = a
        self.m = construire(a.accueil)
        self.scenarios = dict(SCENARIOS)
        if a.accueil:
            self.scenarios.update({n: (d, [trajet(p) for p in lst]) for n, (d, lst) in accueil.SCENARIOS_ACCUEIL.items()})
        self.plafond = b''                    # dernière image de la caméra du plafond (jpeg)
        self.plafond_coupe = False
        self.derive = False                   # glissement lent vers l'escalier (bouton de test)
        self.etat_barriere = None             # (heure, dict) envoyé par le suiveur
        self.vue = None                       # vue choisie à la souris sur la page ; None = vue automatique
        self.id_corde = self.m.tendon('corde').id
        self.harnais = True
        self.mettre_harnais(not a.sans_harnais)
        self.d = mujoco.MjData(self.m)
        # correspondance index DDS -> articulation / actionneur du modèle (vérifiée par nom)
        self.qadr, self.vadr, self.act = [], [], []
        for n in NOMS:
            j = self.m.joint(n + '_joint')
            self.qadr.append(j.qposadr[0]); self.vadr.append(j.dofadr[0])
            act = [k for k in range(self.m.nu) if self.m.actuator_trnid[k, 0] == j.id]
            assert act, f'pas d\'actionneur pour {n}'
            self.act.append(act[0])
        self.d.qpos[self.qadr] = POSE
        mujoco.mj_forward(self.m, self.d)
        self.id_tenue = self.m.body('tenue').mocapid[0]
        self.bassin_debout = self.d.body('pelvis').xpos.copy()
        self.verrou = threading.RLock()
        self.cmd = None                       # (heure, poids, q[17], kp[17], kd[17])
        self.n_cmd = 0
        self.image = b''
        self.t = 0.0
        self.journal = []                     # derniers changements de mode, affichés
        self.vitesse_dem = (0.0, 0.0, 0.0, 0.0)   # vx, vy, vyaw demandés, heure de fin
        self.v = np.zeros(3)                  # consigne après rampe
        self.pas = False                      # True = la politique fait des pas
        self.calme = 0.0
        self.politique = None
        self.pose_fin = POSE.copy()
        self.releve_duree = RELEVE
        self.scenario = None                  # (nom, t de départ)
        self.id_visiteurs = [self.m.body(f'visiteur{i}').mocapid[0] for i in range(N_VISITEURS)]
        self.visiteurs = list(VISITEURS)
        for v in self.visiteurs:
            v.lier(self.m)
        self.t_visiteurs = 0.0
        self.passer_en(1, 'démarrage')        # comme le robot à l'allumage

    # --- harnais --------------------------------------------------------------------
    def mettre_harnais(self, oui):
        with getattr(self, 'verrou', threading.RLock()):
            self.harnais = oui
            self.m.tendon_limited[self.id_corde] = 1 if oui else 0
            self.m.tendon_rgba[self.id_corde, 3] = 1.0 if oui else 0.0
            if hasattr(self, 'journal'):
                self.journal = (self.journal + [f't={self.t:5.1f} s  harnais {"remis" if oui else "enlevé"}'])[-3:]
                print(self.journal[-1], flush=True)

    # --- modes (mêmes règles que la télécommande) -----------------------------------
    def hauteur(self):
        return float(self.d.body('pelvis').xpos[2])

    def demander(self, fsm, source):
        """Renvoie (code, message). code 0 = accepté."""
        with self.verrou:
            if fsm not in MODES:
                return 1, f'mode {fsm} non simulé par le jumeau'
            if fsm == 4 and self.fsm not in (1, 4, 500, 501):
                return 1, f'Locked Standing refusé depuis {MODES[self.fsm]} (passer par Damp)'
            if fsm == 4 and self.fsm == 1 and self.hauteur() < AU_SOL:
                return 1, 'Locked Standing refusé : robot au sol'
            if fsm in (500, 501) and self.fsm not in DEBOUT:
                return 1, f'{MODES[fsm]} refusé depuis {MODES[self.fsm]} (passer par Locked Standing)'
            self.passer_en(fsm, source)
            return 0, MODES[fsm]

    def passer_en(self, fsm, source):
        precedent = getattr(self, 'fsm', None)
        self.fsm = fsm
        debout = fsm in DEBOUT
        self.d.eq_active[0] = 1 if debout else 0
        if fsm not in ARM_SDK_ACCEPTE:            # hors mode actif : plus de marche
            self.pas, self.v[:] = False, 0.0
            self.vitesse_dem = (0.0, 0.0, 0.0, 0.0)
        if debout and precedent not in DEBOUT:
            # se relève : bassin et articulations vont de la pose actuelle à la pose debout
            p = self.d.body('pelvis').xpos.copy()
            haut = self.bassin_debout.copy(); haut[:2] = p[:2]
            self.figer(POSE.copy(), haut, RELEVE)
        self.journal = (self.journal + [f't={self.t:5.1f} s  {MODES[fsm]} ({fsm})  par {source}'])[-3:]
        print(self.journal[-1], flush=True)

    def figer(self, pose, p_cible, duree):
        """Tenue du bassin (remplace l'équilibre) : de la pose actuelle vers pose / p_cible en duree s."""
        self.releve_t0, self.releve_duree = self.t, duree
        self.releve_q = self.d.qpos[self.qadr].copy()
        self.releve_p = self.d.body('pelvis').xpos.copy()
        self.tenue_p = p_cible
        self.pose_fin = pose
        lacet = quat_lacet(self.d.body('pelvis').xquat)
        self.releve_quat = np.array([math.cos(lacet / 2), 0, 0, math.sin(lacet / 2)])
        self.releve_q0 = self.d.body('pelvis').xquat.copy()
        if np.dot(self.releve_q0, self.releve_quat) < 0:
            self.releve_q0 = -self.releve_q0
        self.d.mocap_pos[self.id_tenue] = self.releve_p
        self.d.mocap_quat[self.id_tenue] = self.releve_q0
        self.d.eq_active[0] = 1

    def demander_vitesse(self, p):
        """API 7105 (LocoClient.Move / SetVelocity) : {"velocity": [vx, vy, vyaw], "duration": s}."""
        with self.verrou:
            if self.fsm not in ARM_SDK_ACCEPTE:
                return 1, f'Move refusé : robot en {MODES[self.fsm]}, pas en mode actif'
            if self.politique is None:
                return 1, 'Move refusé : politique de marche absente (G1_POLITIQUE)'
            vx, vy, w = (float(v) for v in p['velocity'])
            vx, vy, w = (max(-b, min(b, v)) for v, b in zip((vx, vy, w), VITESSE_MAX))
            self.vitesse_dem = (vx, vy, w, time.time() + float(p.get('duration', 1.0)))
            return 0, ''

    def marcher(self):
        """À 50 Hz : rampe de la consigne, départ / arrêt des pas, politique."""
        vx, vy, w, fin = self.vitesse_dem
        dem = np.array([vx, vy, w]) if time.time() < fin else np.zeros(3)
        pas_max = RAMPE_MARCHE * DT * DECIMATION
        self.v = self.v + np.clip(dem - self.v, -pas_max, pas_max)
        if np.abs(self.v).max() > 1e-6:
            self.calme = 0.0
            if not self.pas:
                self.pas, self.pas_t0 = True, self.t
                self.action = np.zeros(12, dtype=np.float32)
                self.cible_jambes = self.d.qpos[self.qadr[:12]].astype(np.float32)
                self.d.eq_active[0] = 0                 # bassin libre : la politique marche
        else:
            self.calme += DT * DECIMATION
            ph = ((self.t - getattr(self, 'pas_t0', 0.0)) % PERIODE) / PERIODE
            if self.pas and self.calme >= FIN_DE_PAS and (ph % 0.5) < 0.05:
                # se fige pieds à plat (double appui), jambes en pose debout en gardant l'angle des pieds
                self.pas = False
                pose = POSE.copy(); pose[[2, 8]] = self.d.qpos[[self.qadr[2], self.qadr[8]]]
                self.figer(pose, self.d.body('pelvis').xpos.copy(), 0.5)
        if self.pas:
            q = self.d.qpos[self.qadr[:12]]; dq = self.d.qvel[self.vadr[:12]]
            ph = ((self.t - self.pas_t0) % PERIODE) / PERIODE
            obs = np.concatenate([self.d.qvel[3:6] * 0.25, gravite(self.d.qpos[3:7]),
                                  self.v.astype(np.float32) * ECHELLE_CMD, q - JAMBES, dq * 0.05, self.action,
                                  [math.sin(2 * math.pi * ph), math.cos(2 * math.pi * ph)]]).astype(np.float32)
            self.action = self.politique(torch.from_numpy(obs).unsqueeze(0)).detach().numpy().squeeze()
            self.cible_jambes = self.action * 0.25 + JAMBES

    # --- visiteurs et caméra simulée ---------------------------------------------------
    def lancer_scenario(self, nom):
        if nom not in self.scenarios:
            return 1, f'scénario inconnu ({", ".join(self.scenarios)})'
        with self.verrou:
            self.scenario = (nom, self.t)
            self.journal = (self.journal + [f't={self.t:5.1f} s  scénario {nom}'])[-3:]
        return 0, f'scénario {nom} lancé'

    def placer_visiteurs(self):
        pos = []
        if self.scenario:
            nom, t0 = self.scenario
            duree, trajets = self.scenarios[nom]
            if self.t - t0 > duree:
                self.scenario = None
            else:
                pos = [f(self.t - t0) for f in trajets]
        dt, self.t_visiteurs = self.t - self.t_visiteurs, self.t
        robot = self.d.body('pelvis').xpos[:2]
        for i, v in enumerate(self.visiteurs):
            p = pos[i] if i < len(pos) else None
            if p:
                v.poser(self.d, p[0], p[1], dt, regard=robot)
            else:
                v.cacher(self.d)

    def camera(self):
        """Ce que verrait la caméra du nez : angle (rad, + à gauche) et distance de chaque visage,
        relatifs au torse, dans le champ de 80°. Remplace la détection de visages du vrai robot."""
        with self.verrou:
            torse = self.d.body('torso_link')
            o, cap = torse.xpos[:2].copy(), quat_lacet(torse.xquat)
            vus = []
            for mid in self.id_visiteurs:
                x, y, z = self.d.mocap_pos[mid]
                if z < -1:
                    continue
                a = (math.atan2(y - o[1], x - o[0]) - cap + math.pi) % (2 * math.pi) - math.pi
                if abs(a) <= CHAMP_CAMERA / 2:
                    vus.append({'angle': a, 'distance': math.hypot(x - o[0], y - o[1])})
            return vus

    # --- réseau -------------------------------------------------------------------
    def sur_arm_sdk(self, msg):
        idx = list(range(12, 29))
        c = (time.time(), float(msg.motor_cmd[29].q),
             np.array([msg.motor_cmd[i].q for i in idx]),
             np.array([msg.motor_cmd[i].kp for i in idx]),
             np.array([msg.motor_cmd[i].kd for i in idx]))
        with self.verrou:
            self.cmd = c
            self.n_cmd += 1

    def service_sport(self):
        srv = Server('sport')
        srv._RegistHandler(7001, lambda p: (0, json.dumps({'data': self.fsm})), False)
        srv._RegistHandler(7002, lambda p: (0, json.dumps({'data': 0})), False)

        def changer(p):
            fsm = int(json.loads(p)['data'])
            code, msg = self.demander(fsm, 'SDK (7101)')
            if code:
                print('refusé :', msg, flush=True)
            return code, ''
        srv._RegistHandler(7101, changer, False)

        def vitesse(p):
            code, msg = self.demander_vitesse(json.loads(p))
            if code:
                print(msg, flush=True)
            return code, ''
        srv._RegistHandler(7105, vitesse, False)
        srv.Init(); srv.Start(False)
        return srv

    def publier(self, pub, tick):
        s = unitree_hg_msg_dds__LowState_()
        s.tick = tick
        s.mode_machine = 5
        q = self.d.qpos[self.qadr]; dq = self.d.qvel[self.vadr]
        for i in range(29):
            ms = s.motor_state[i]
            ms.q, ms.dq, ms.tau_est = float(q[i]), float(dq[i]), float(self.d.actuator_force[self.act[i]])
            ms.temperature = [40, 40]
            ms.vol = 50.0
        w, x, y, z = self.d.qpos[3:7]
        s.imu_state.quaternion = [float(w), float(x), float(y), float(z)]
        s.imu_state.rpy = [float(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))),
                           float(math.asin(max(-1, min(1, 2 * (w * y - z * x))))),
                           float(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))]
        s.imu_state.gyroscope = [float(v) for v in self.d.qvel[3:6]]
        pub.Write(s)

    # --- « contrôleur » -------------------------------------------------------------
    def couples(self):
        q = self.d.qpos[self.qadr]; dq = self.d.qvel[self.vadr]
        with self.verrou:
            c, fsm = self.cmd, self.fsm
        age = None if c is None else time.time() - c[0]
        if fsm == 0:
            self.d.ctrl[self.act] = 0.0
            return 0.0, age, None
        if fsm == 1:
            self.d.ctrl[self.act] = -KD_DAMP * dq
            return 0.0, age, None
        kp, kd = KP.copy(), KD.copy()
        if self.pas:
            # pas : jambes par la politique de marche, bassin libre, haut du corps tenu
            cible = POSE.copy(); cible[:12] = self.cible_jambes
            kp[:12], kd[:12] = KP_PAS, KD_PAS
            k = 1.0
        else:
            # debout : relève ou fin de pas progressive, puis pose tenue
            k = min(1.0, (self.t - self.releve_t0) / self.releve_duree)
            k = (1 - math.cos(math.pi * k)) / 2
            cible = (1 - k) * self.releve_q + k * self.pose_fin
            self.d.mocap_pos[self.id_tenue] = (1 - k) * self.releve_p + k * self.tenue_p
            qm = (1 - k) * self.releve_q0 + k * self.releve_quat
            self.d.mocap_quat[self.id_tenue] = qm / np.linalg.norm(qm)
        if k >= 1 and not self.pas:
            if self.a.penche and self.t >= self.a.a:
                r = math.radians(self.a.penche) / 2
                qp = np.zeros(4)
                mujoco.mju_mulQuat(qp, self.releve_quat, np.array([math.cos(r), math.sin(r), 0, 0]))
                self.d.mocap_quat[self.id_tenue] = qp
        poids, lacet_cons = 0.0, None
        if c is not None and fsm in ARM_SDK_ACCEPTE and k >= 1:
            poids = min(1.0, max(0.0, c[1]))
            if age > SILENCE and self.a.coupure == 'relache':
                poids = 0.0
            sl = slice(12, 29)
            cible[sl] = (1 - poids) * cible[sl] + poids * c[2]
            kp[sl] = (1 - poids) * KP[sl] + poids * c[3]
            kd[sl] = (1 - poids) * KD[sl] + poids * c[4]
            if poids > 0:   # consigne affichée seulement si elle agit encore
                lacet_cons = c[2][0]
        self.d.ctrl[self.act] = kp * (cible - q) - kd * dq
        return poids, age, lacet_cons

    # --- boucle -------------------------------------------------------------------
    def tourner(self):
        # le SDK écrit son journal DDS dans /tmp/cdds.LOG, parfois à un autre utilisateur : journal à part
        canal.ChannelConfigHasInterface = canal.ChannelConfigHasInterface.replace(
            '/tmp/cdds.LOG', os.path.abspath('cdds_jumeau.log'))
        ChannelFactoryInitialize(1, 'lo')
        pub = ChannelPublisher('rt/lowstate', LowState_); pub.Init()
        sub = ChannelSubscriber('rt/arm_sdk', LowCmd_); sub.Init(self.sur_arm_sdk, 10)
        if os.path.exists(POLITIQUE):
            self.politique = torch.jit.load(POLITIQUE)
        else:
            print('politique de marche absente :', POLITIQUE, '-> Move refusé', flush=True)
        self._srv = self.service_sport()
        rend = mujoco.Renderer(self.m, H, L)
        opt = mujoco.MjvOption()
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0, 0, 0.85]; cam.distance = 3.0; cam.azimuth = 150; cam.elevation = -12
        self.cam = cam
        rend_plafond = mujoco.Renderer(self.m, accueil.CAMERA_TAILLE[1], accueil.CAMERA_TAILLE[0]) if self.a.accueil else None
        plafond_toutes = int(round(1 / (accueil.CAMERA_HZ * DT)))
        opt_plafond = mujoco.MjvOption()
        opt_plafond.flags[mujoco.mjtVisFlag.mjVIS_TENDON] = 0      # pas de corde de harnais sur le vrai robot
        t0, k = time.time(), 0
        while True:
            self.t = k * DT
            with self.verrou:
                if k % DECIMATION == 0 and self.fsm in ARM_SDK_ACCEPTE and self.politique is not None:
                    self.marcher()
                if k % DECIMATION == 0:
                    self.placer_visiteurs()
                if self.derive and not self.pas and self.fsm in DEBOUT and hasattr(self, 'tenue_p') \
                        and self.tenue_p[0] < accueil.X_ESCALIER - 0.25:
                    self.tenue_p[0] += 0.05 * DT; self.releve_p[0] += 0.05 * DT   # glisse à 5 cm/s
                poids, age, lacet_cons = self.couples()
                mujoco.mj_step(self.m, self.d)
            if k % ETAT_TOUTES == 0:
                self.publier(pub, k)
            if rend_plafond is not None and k % plafond_toutes == 0:
                with self.verrou:
                    rend_plafond.update_scene(self.d, 'plafond', opt_plafond)
                    im_plafond = rend_plafond.render()
                self.plafond_rgb = im_plafond
                self.plafond = b'' if self.plafond_coupe else cv2.imencode(
                    '.jpg', cv2.cvtColor(im_plafond, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
            if k % IMAGE_TOUTES == 0:
                self.image = self.dessiner(rend, cam, opt, poids, age, lacet_cons)
            k += 1
            retard = t0 + k * DT - time.time()
            if retard > 0:
                time.sleep(retard)

    def dessiner(self, rend, cam, opt, poids, age, lacet_cons):
        # avec des visiteurs : vue de derrière et au-dessus du robot, vers l'entrée (+x)
        if self.vue is not None:
            cam.lookat[:] = self.vue['centre']
            cam.distance, cam.azimuth, cam.elevation = self.vue['distance'], self.vue['azimut'], self.vue['elevation']
        elif self.a.accueil:      # vue de haut de tout l'accueil, depuis l'escalier (le bureau est derrière le robot)
            cam.lookat[:] = [0.2, -1.1, 0.0]
            cam.distance, cam.azimuth, cam.elevation = 8.0, 195, -62
        else:
            cam.lookat[:2] = self.d.body('pelvis').xpos[:2] + ([1.3, 0] if self.scenario else [0, 0])
            cam.distance, cam.azimuth, cam.elevation = (6.0, -25, -35) if self.scenario else (3.0, 150, -12)
        rend.update_scene(self.d, cam, opt)
        im = cv2.cvtColor(rend.render(), cv2.COLOR_RGB2BGR)
        if self.a.accueil:
            self.incruster(im)
        lacet = math.degrees(self.d.qpos[self.qadr[12]])
        w, x, y, z = self.d.qpos[3:7]
        roulis = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
        if self.fsm not in ARM_SDK_ACCEPTE:
            etat = 'ignoré dans ce mode' + (f' ({self.n_cmd} reçus)' if self.n_cmd else '')
        else:
            etat = 'muet' if age is None else ('actif' if age <= SILENCE else f'muet depuis {age:.1f} s')
        sol = '   AU SOL' if self.hauteur() < AU_SOL else ''
        lignes = [
            (f'JUMEAU G1   mode : {MODES[self.fsm]} ({self.fsm}){sol}', (238, 211, 34)),
            (f't = {self.t:6.1f} s   harnais : {"oui" if self.harnais else "NON"}   bassin a {self.hauteur():.2f} m', None),
            (f'rt/arm_sdk : {etat}   poids {poids:.2f}', None),
            (f'marche : {"FAIT DES PAS" if self.pas else "pieds immobiles"}   consigne rotation {self.v[2]:+.2f} rad/s'
             f'   orientation {math.degrees(quat_lacet(self.d.qpos[3:7])):+6.1f} deg', (90, 190, 255) if self.pas else None),
            (f'caméra : ' + (', '.join(f'visage à {math.degrees(v["angle"]):+.0f} deg, {v["distance"]:.1f} m' for v in self.camera()) or 'personne'), None),
            (f'taille (lacet) : mesure {lacet:+6.1f} deg' + (f'   consigne {math.degrees(lacet_cons):+6.1f} deg' if lacet_cons is not None else '')
             + f'   bassin roulis {roulis:+5.1f} deg', None),
        ]
        if self.a.accueil:
            lignes.append(self.ligne_barriere())
        cv2.rectangle(im, (0, 0), (L if not self.a.accueil else L - 330, 26 + 26 * len(lignes) - 10), (22, 14, 10), -1)
        for i, (ligne, coul) in enumerate(lignes):
            if i == 0 and (self.fsm in (0, 1) or sol):
                coul = (60, 90, 240)
            cv2.putText(im, ligne, (14, 26 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.62,
                        coul or (232, 225, 220), 1, cv2.LINE_AA)
        for i, ligne in enumerate(self.journal):
            cv2.putText(im, ligne, (14, H - 14 - 22 * (len(self.journal) - 1 - i)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (200, 200, 200), 1, cv2.LINE_AA)
        ok, jpg = cv2.imencode('.jpg', im, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return jpg.tobytes()

    def bouger_vue(self, q):
        """Souris sur la page : tourner (az, el en degrés), zoom (facteur), glisser (px, py en pixels)."""
        f = lambda k: float(q.get(k, ['0'])[0])
        if 'auto' in q:
            self.vue = None
            return 'vue automatique'
        if self.vue is None:          # on part de la vue affichée
            c = self.cam
            self.vue = {'centre': list(c.lookat), 'distance': c.distance, 'azimut': c.azimuth, 'elevation': c.elevation}
        v = self.vue
        if 'robot' in q:              # à hauteur de sa tête, juste devant, dans la direction où il regarde
            p, cap = self.d.body('pelvis').xpos, quat_lacet(self.d.qpos[3:7])
            v.update(centre=[p[0] + 1.5 * math.cos(cap), p[1] + 1.5 * math.sin(cap), 1.2], distance=1.35,
                     azimut=math.degrees(cap), elevation=-5)
            return 'ce que voit le robot'
        v['azimut'] -= f('az')
        v['elevation'] = max(-89.0, min(-2.0, v['elevation'] - f('el')))
        if 'zoom' in q:
            v['distance'] = max(0.6, min(25.0, v['distance'] * f('zoom')))
        a = math.radians(v['azimut'])
        k = v['distance'] * 0.0015
        dx, dy = f('px'), f('py')     # droite et haut de l'image -> déplacement au sol
        v['centre'][0] += k * (-dx * math.sin(a) + dy * math.cos(a))
        v['centre'][1] += k * (dx * math.cos(a) + dy * math.sin(a))
        return 'vue libre'

    def ligne_barriere(self):
        e = self.etat_barriere
        if e is None or time.time() - e[0] > 2:
            return ('barrière : pas de suiveur connecté', (150, 150, 150))
        d = e[1]
        if d['bouge_permis']:
            return (f'barrière : OK, {d["raison"]}', (120, 220, 120))
        return (f'barrière : FIGÉ, {d["raison"]}', (70, 70, 255))

    def incruster(self, im):
        """Image de la caméra du plafond en haut à droite, avec la position lue par la barrière."""
        lw, lh = 320, 240
        if self.plafond_coupe or not hasattr(self, 'plafond_rgb'):
            petit = np.zeros((lh, lw, 3), np.uint8)
            cv2.putText(petit, 'CAMERA COUPEE', (70, 125), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (80, 80, 255), 2, cv2.LINE_AA)
        else:
            petit = cv2.resize(cv2.cvtColor(self.plafond_rgb, cv2.COLOR_RGB2BGR), (lw, lh), interpolation=cv2.INTER_AREA)
            e = self.etat_barriere
            if e and time.time() - e[0] < 2 and e[1].get('position'):
                x, y = e[1]['position']
                (u, v), = accueil.projeter([(x, y, accueil.HAUTEUR_MARQUEUR)])
                sx, sy = lw / accueil.CAMERA_TAILLE[0], lh / accueil.CAMERA_TAILLE[1]
                coul = (80, 220, 80) if e[1]['bouge_permis'] else (60, 60, 255)
                cv2.circle(petit, (int(u * sx), int(v * sy)), 9, coul, 2, cv2.LINE_AA)
        cv2.rectangle(petit, (0, 0), (lw - 1, lh - 1), (200, 200, 200), 1)
        cv2.putText(petit, 'camera du plafond', (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
        im[8:8 + lh, L - lw - 8:L - 8] = petit

    def verite(self):
        with self.verrou:
            p = self.d.body('pelvis').xpos
            return {'x': float(p[0]), 'y': float(p[1]), 'cap': quat_lacet(self.d.qpos[3:7]), 'fsm': self.fsm,
                    'distances': accueil.distances_limites((float(p[0]), float(p[1])))}

    def remettre(self):
        """Comme quand on raccroche le robot au harnais : retour à l'état d'allumage."""
        with self.verrou:
            mujoco.mj_resetData(self.m, self.d)
            self.d.qpos[self.qadr] = POSE
            mujoco.mj_forward(self.m, self.d)
            self.cmd = None
            self.mettre_harnais(True)
            self.passer_en(1, 'remise à zéro')


PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>Jumeau G1</title>
<style>body{margin:0;background:#0e141b;color:#dde;font-family:sans-serif;text-align:center}
img{max-width:100%;margin-top:12px;border-radius:6px}p{color:#9aa;font-size:14px}
button{font-size:15px;margin:6px 4px;padding:8px 14px;border-radius:6px;border:1px solid #456;background:#1b2733;color:#dde;cursor:pointer}
button:hover{background:#25384a}#rep{min-height:20px;color:#fc6}</style></head>
<body><img id="flux" src="/flux" draggable="false" style="cursor:grab">
<div>Vue (souris sur l'image : glisser = tourner, molette = zoom, Maj + glisser ou clic droit = se déplacer) :
<button onclick="vue('auto=1')">Vue automatique</button><button onclick="vue('robot=1')">Ce que voit le robot</button></div>
<div>Télécommande :
<button onclick="m(1)">Damp (1)</button><button onclick="m(4)">Locked Standing (4)</button>
<button onclick="m(500)">Start (500)</button><button onclick="m(0)">Couple nul (0)</button>
</div><div>Harnais :
<button onclick="h('enlever')">Enlever le harnais</button>
<button onclick="fetch('/remettre',{method:'POST'}).then(r=>r.text()).then(t=>rep.textContent=t)">Raccrocher au harnais (remise à zéro, Damp)</button></div>
<div id="visiteurs">Visiteurs :
<button onclick="v('passe_devant')">Un homme passe devant</button><button onclick="v('sur_le_cote')">Arrive sur le côté</button>
<button onclick="v('passe_et_part')">Passe et part</button><button onclick="v('deux_visiteurs')">Deux visiteurs</button></div>
<div id="accueil">Visiteurs de l'accueil :
<button onclick="v('vient_a_l_accueil')">Vient au guichet</button><button onclick="v('vers_bureaux')">Passe vers les bureaux</button>
<button onclick="v('vers_escalier')">Descend l'escalier</button><button onclick="v('monte_et_sort')">Monte l'escalier et sort</button>
<button onclick="v('deux_visiteurs')">Deux visiteurs</button><button onclick="v('colle_au_robot')">Vient tout contre le robot</button>
</div><div id="essais_accueil">Essais de la barrière :
<button onclick="p('/derive?etat=oui')">Le robot glisse vers l'escalier</button><button onclick="p('/derive?etat=non')">Arrêter le glissement</button>
<button onclick="p('/plafond?etat=couper')">Couper la caméra du plafond</button><button onclick="p('/plafond?etat=remettre')">Remettre la caméra</button></div>
<div id="rep"></div>
<p>Jumeau numérique du G1 : simulation MuJoCo, mêmes modes que le robot. En mode debout le bassin est tenu : l'équilibre n'est pas simulé.</p>
<script>function h(e){fetch('/harnais?etat='+e,{method:'POST'}).then(r=>r.text()).then(t=>rep.textContent=t)}
function v(s){fetch('/visiteur?scenario='+s,{method:'POST'}).then(r=>r.text()).then(t=>rep.textContent=t)}
function m(i){fetch('/mode?id='+i,{method:'POST'}).then(r=>r.text()).then(t=>rep.textContent=t)}
function p(u){fetch(u,{method:'POST'}).then(r=>r.text()).then(t=>rep.textContent=t)}
function vue(q){fetch('/vue?'+q,{method:'POST'}).then(r=>r.text()).then(t=>rep.textContent=t)}
const im=document.getElementById('flux');let glisse=null,cumul={x:0,y:0},depl=false;
im.addEventListener('contextmenu',e=>e.preventDefault());
im.addEventListener('mousedown',e=>{glisse={x:e.clientX,y:e.clientY};depl=e.shiftKey||e.button==2;im.style.cursor='grabbing'});
window.addEventListener('mouseup',()=>{glisse=null;im.style.cursor='grab'});
window.addEventListener('mousemove',e=>{if(!glisse)return;cumul.x+=e.clientX-glisse.x;cumul.y+=e.clientY-glisse.y;glisse={x:e.clientX,y:e.clientY}});
setInterval(()=>{if(!cumul.x&&!cumul.y)return;const q=depl?`px=${cumul.x}&py=${cumul.y}`:`az=${cumul.x*0.4}&el=${cumul.y*0.3}`;cumul={x:0,y:0};vue(q)},80);
im.addEventListener('wheel',e=>{e.preventDefault();vue('zoom='+(e.deltaY>0?1.12:0.89))},{passive:false});</script>
</body></html>""".encode('utf-8')


def serveur(j, port):
    class Gestion(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def texte(self, code, t):
            self.send_response(code); self.send_header('Content-Type', 'text/plain; charset=utf-8'); self.end_headers()
            self.wfile.write(t.encode('utf-8'))

        def do_POST(self):
            u = urlparse(self.path)
            if u.path == '/mode':
                code, msg = j.demander(int(parse_qs(u.query)['id'][0]), 'télécommande (page web)')
                self.texte(200, msg if code == 0 else 'refusé : ' + msg)
            elif u.path == '/harnais' and parse_qs(u.query).get('etat') == ['enlever']:
                j.mettre_harnais(False); self.texte(200, 'harnais enlevé : en Damp ou couple nul, le robot tombe')
            elif u.path == '/visiteur':
                code, msg = j.lancer_scenario(parse_qs(u.query).get('scenario', ['passe_devant'])[0])
                self.texte(200, msg if code == 0 else 'refusé : ' + msg)
            elif u.path == '/remettre':
                j.remettre(); self.texte(200, 'raccroché au harnais, mode Damp')
            elif u.path == '/vue':
                with j.verrou:
                    r = j.bouger_vue(parse_qs(u.query, keep_blank_values=True))
                self.texte(200, r)
            elif u.path == '/derive':
                j.derive = parse_qs(u.query).get('etat') == ['oui']
                self.texte(200, 'le robot glisse vers l\'escalier (5 cm/s)' if j.derive else 'glissement arrêté')
            elif u.path == '/plafond':
                j.plafond_coupe = parse_qs(u.query).get('etat') == ['couper']
                self.texte(200, 'caméra du plafond coupée' if j.plafond_coupe else 'caméra du plafond remise')
            elif u.path == '/barriere':
                n = int(self.headers.get('Content-Length', 0))
                j.etat_barriere = (time.time(), json.loads(self.rfile.read(n)))
                self.texte(200, 'ok')
            else:
                self.send_error(404)

        def do_GET(self):
            if self.path == '/':
                self.send_response(200); self.send_header('Content-Type', 'text/html; charset=utf-8'); self.end_headers()
                page = PAGE
                if j.a.accueil:     # dans l'accueil : seuls les trajets qui passent par la porte et l'escalier
                    page = page.replace(b'<div id="visiteurs">', b'<div id="visiteurs" style="display:none">')
                else:
                    for i in (b'accueil', b'essais_accueil'):
                        page = page.replace(b'<div id="' + i + b'">', b'<div id="' + i + b'" style="display:none">')
                self.wfile.write(page); return
            if self.path == '/plafond':
                im = j.plafond
                if not im:
                    self.send_error(503); return
                self.send_response(200); self.send_header('Content-Type', 'image/jpeg'); self.end_headers()
                self.wfile.write(im); return
            if self.path == '/etat':
                self.send_response(200); self.send_header('Content-Type', 'application/json'); self.end_headers()
                self.wfile.write(json.dumps(j.verite()).encode()); return
            if self.path == '/camera':
                self.send_response(200); self.send_header('Content-Type', 'application/json'); self.end_headers()
                self.wfile.write(json.dumps(j.camera()).encode()); return
            if self.path != '/flux':
                self.send_error(404); return
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=image')
            self.end_headers()
            try:
                while True:
                    im = j.image
                    if im:
                        self.wfile.write(b'--image\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(im)).encode() + b'\r\n\r\n' + im + b'\r\n')
                    time.sleep(0.05)
            except (BrokenPipeError, ConnectionResetError):
                pass
    ThreadingHTTPServer(('0.0.0.0', port), Gestion).serve_forever()


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--port', type=int, default=8765)
    p.add_argument('--sans-harnais', action='store_true', help='robot non suspendu : en Damp il tombe par terre')
    p.add_argument('--penche', type=float, default=0.0, help='degrés de roulis imposés au bassin')
    p.add_argument('--a', type=float, default=20.0, help='à partir de t (s)')
    p.add_argument('--accueil', action='store_true', help="le robot dans l'accueil de l'agence (accueil.py)")
    p.add_argument('--coupure', choices=['garde', 'relache'], default='relache',
                   help="si rt/arm_sdk se tait : garder la dernière consigne, ou revenir d'un coup au contrôleur")
    a = p.parse_args()
    j = Jumeau(a)
    threading.Thread(target=serveur, args=(j, a.port), daemon=True).start()
    print(f'jumeau prêt : domaine DDS 1, interface lo ; flux sur http://0.0.0.0:{a.port}/', flush=True)
    j.tourner()
