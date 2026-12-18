"""Jumeau numérique du G1 (29 articulations) pour tester les programmes d'essai sans le robot.

Il parle le même langage réseau que le robot (DDS, SDK Unitree) :
- publie rt/lowstate (positions, vitesses, centrale inertielle, températures) ;
- écoute rt/arm_sdk (consigne du haut du corps + poids de mélange en motor_cmd[29].q).
Il tourne sur le domaine DDS 1 et l'interface lo : il est impossible qu'il parle au vrai robot
(domaine 0, eth0), et un programme d'essai lancé avec --jumeau ne peut parler qu'à lui.

Ce que le jumeau NE simule PAS : l'équilibre. Le contrôleur Unitree est fermé. Ici le bassin est
tenu (comme un robot suspendu harnais tendu) et un « contrôleur » simplifié tient toutes les
articulations à une pose debout. La consigne rt/arm_sdk est mélangée avec lui selon le poids :
    cible = (1 - poids) * pose + poids * consigne,  kp et kd mélangés de la même façon.
C'est une hypothèse raisonnable, pas le comportement exact d'Unitree.

Flux vidéo en direct : http://<pc>:8765/  (page) et http://<pc>:8765/flux (MJPEG).

Lancement (PC de calcul) :
  MUJOCO_GL=egl ~/miniconda3/envs/jumeau/bin/python jumeau.py
Options : --penche 6 --a 20   bassin incliné de 6° à t = 20 s (pour déclencher les sécurités)
          --coupure garde|relache  ce que fait le « contrôleur » si rt/arm_sdk se tait
"""
import argparse
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import mujoco
import numpy as np
import unitree_sdk2py.core.channel as canal
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_

MODELE = os.path.expanduser('~/unitree_mujoco/unitree_robots/g1/scene_29dof.xml')
DT = 0.002                 # pas physique
ETAT_TOUTES = 5            # rt/lowstate à 100 Hz
IMAGE_TOUTES = 25          # image à 20 Hz
L, H = 960, 540
SILENCE = 0.1              # s sans rt/arm_sdk = canal considéré muet

NOMS = ['left_hip_pitch', 'left_hip_roll', 'left_hip_yaw', 'left_knee', 'left_ankle_pitch', 'left_ankle_roll',
        'right_hip_pitch', 'right_hip_roll', 'right_hip_yaw', 'right_knee', 'right_ankle_pitch', 'right_ankle_roll',
        'waist_yaw', 'waist_roll', 'waist_pitch',
        'left_shoulder_pitch', 'left_shoulder_roll', 'left_shoulder_yaw', 'left_elbow',
        'left_wrist_roll', 'left_wrist_pitch', 'left_wrist_yaw',
        'right_shoulder_pitch', 'right_shoulder_roll', 'right_shoulder_yaw', 'right_elbow',
        'right_wrist_roll', 'right_wrist_pitch', 'right_wrist_yaw']

# pose tenue par le « contrôleur Unitree » simplifié
POSE = np.zeros(29)
POSE[0:6] = POSE[6:12] = [-0.1, 0, 0, 0.3, -0.2, 0]
POSE[15:19] = [0.2, 0.25, 0, 0.9]
POSE[22:26] = [0.2, -0.25, 0, 0.9]
KP = np.array([150] * 12 + [200] * 3 + [60] * 14, dtype=float)
KD = np.array([4] * 12 + [5] * 3 + [1.5] * 14, dtype=float)


def construire():
    spec = mujoco.MjSpec.from_file(MODELE)
    # point de tenue à la position de départ du bassin ; quaternion relatif nul = MuJoCo garde
    # la pose relative initiale (anchor 3, relpose 7, torquescale 1, réserve 1)
    spec.worldbody.add_body(name='tenue', mocap=True, pos=list(spec.body('pelvis').pos))
    spec.add_equality(type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_BODY,
                      name1='pelvis', name2='tenue', data=[0] * 10 + [1, 0])
    spec.visual.global_.offwidth, spec.visual.global_.offheight = L, H
    m = spec.compile()
    m.opt.timestep = DT
    return m


class Jumeau:
    def __init__(self, a):
        self.a = a
        self.m = construire()
        self.d = mujoco.MjData(self.m)
        # correspondance index DDS -> articulation / actionneur du modèle (vérifiée par nom)
        self.qadr, self.vadr, self.act = [], [], []
        for i, n in enumerate(NOMS):
            j = self.m.joint(n + '_joint')
            self.qadr.append(j.qposadr[0]); self.vadr.append(j.dofadr[0])
            act = [k for k in range(self.m.nu) if self.m.actuator_trnid[k, 0] == j.id]
            assert act, f'pas d\'actionneur pour {n}'
            self.act.append(act[0])
        self.d.qpos[self.qadr] = POSE
        mujoco.mj_forward(self.m, self.d)
        self.id_tenue = self.m.body('tenue').mocapid[0]
        self.verrou = threading.Lock()
        self.cmd = None                       # (heure, poids, q[17], kp[17], kd[17])
        self.n_cmd = 0
        self.image = b''
        self.etat_texte = ''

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
        cible, kp, kd = POSE.copy(), KP.copy(), KD.copy()
        with self.verrou:
            c = self.cmd
        poids, age = 0.0, None
        if c is not None:
            age = time.time() - c[0]
            poids = min(1.0, max(0.0, c[1]))
            if age > SILENCE and self.a.coupure == 'relache':
                poids = 0.0
            sl = slice(12, 29)
            cible[sl] = (1 - poids) * POSE[sl] + poids * c[2]
            kp[sl] = (1 - poids) * KP[sl] + poids * c[3]
            kd[sl] = (1 - poids) * KD[sl] + poids * c[4]
        q = self.d.qpos[self.qadr]; dq = self.d.qvel[self.vadr]
        tau = kp * (cible - q) - kd * dq
        self.d.ctrl[self.act] = tau
        return poids, age, (c[2][0] if c is not None else None)

    def pencher(self, t):
        if self.a.penche and t >= self.a.a:
            r = math.radians(self.a.penche) / 2
            self.d.mocap_quat[self.id_tenue] = [math.cos(r), math.sin(r), 0, 0]

    # --- boucle -------------------------------------------------------------------
    def tourner(self):
        # le SDK écrit son journal DDS dans /tmp/cdds.LOG, parfois à un autre utilisateur : journal à part
        canal.ChannelConfigHasInterface = canal.ChannelConfigHasInterface.replace(
            '/tmp/cdds.LOG', os.path.abspath('cdds_jumeau.log'))
        ChannelFactoryInitialize(1, 'lo')
        pub = ChannelPublisher('rt/lowstate', LowState_); pub.Init()
        sub = ChannelSubscriber('rt/arm_sdk', LowCmd_); sub.Init(self.sur_arm_sdk, 10)
        rend = mujoco.Renderer(self.m, H, L)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0, 0, 0.95]; cam.distance = 2.6; cam.azimuth = 150; cam.elevation = -12
        t0, k = time.time(), 0
        while True:
            t = k * DT
            self.pencher(t)
            poids, age, lacet_cons = self.couples()
            mujoco.mj_step(self.m, self.d)
            if k % ETAT_TOUTES == 0:
                self.publier(pub, k)
            if k % IMAGE_TOUTES == 0:
                rend.update_scene(self.d, cam)
                im = cv2.cvtColor(rend.render(), cv2.COLOR_RGB2BGR)
                lacet = math.degrees(self.d.qpos[self.qadr[12]])
                rpy = [math.degrees(v) for v in (math.atan2(2 * (self.d.qpos[3] * self.d.qpos[4] + self.d.qpos[5] * self.d.qpos[6]),
                                                             1 - 2 * (self.d.qpos[4] ** 2 + self.d.qpos[5] ** 2)),)]
                etat = 'muet' if age is None else ('actif' if age <= SILENCE else f'muet depuis {age:.1f} s')
                lignes = [
                    f'JUMEAU G1 (simulation, domaine DDS 1)   t = {t:6.1f} s',
                    f'rt/arm_sdk : {etat}   poids {poids:.2f}   messages {self.n_cmd}',
                    f'taille (lacet) : mesure {lacet:+6.1f} deg' + (f'   consigne {math.degrees(lacet_cons):+6.1f} deg' if lacet_cons is not None else ''),
                    f'bassin roulis {rpy[0]:+5.1f} deg' + (f'   (penche a t = {self.a.a:.0f} s)' if self.a.penche else ''),
                ]
                cv2.rectangle(im, (0, 0), (L, 112), (22, 14, 10), -1)
                for i, ligne in enumerate(lignes):
                    cv2.putText(im, ligne, (14, 26 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.62,
                                (238, 211, 34) if i == 0 else (232, 225, 220), 1, cv2.LINE_AA)
                ok, jpg = cv2.imencode('.jpg', im, [cv2.IMWRITE_JPEG_QUALITY, 80])
                self.image = jpg.tobytes()
            k += 1
            retard = t0 + k * DT - time.time()
            if retard > 0:
                time.sleep(retard)


PAGE = b"""<!doctype html><html><head><meta charset="utf-8"><title>Jumeau G1</title>
<style>body{margin:0;background:#0e141b;color:#dde;font-family:sans-serif;text-align:center}
img{max-width:100%;margin-top:12px;border-radius:6px}p{color:#9aa;font-size:14px}</style></head>
<body><img src="/flux"><p>Jumeau numerique du G1 : simulation MuJoCo, bassin tenu, equilibre non simule.</p></body></html>"""


def serveur(j, port):
    class Gestion(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path == '/':
                self.send_response(200); self.send_header('Content-Type', 'text/html; charset=utf-8'); self.end_headers()
                self.wfile.write(PAGE); return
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
    p.add_argument('--penche', type=float, default=0.0, help='degrés de roulis imposés au bassin')
    p.add_argument('--a', type=float, default=20.0, help='à partir de t (s)')
    p.add_argument('--coupure', choices=['garde', 'relache'], default='relache',
                   help="si rt/arm_sdk se tait : garder la dernière consigne, ou revenir d'un coup au contrôleur")
    a = p.parse_args()
    j = Jumeau(a)
    threading.Thread(target=serveur, args=(j, a.port), daemon=True).start()
    print(f'jumeau prêt : domaine DDS 1, interface lo ; flux sur http://0.0.0.0:{a.port}/', flush=True)
    j.tourner()
