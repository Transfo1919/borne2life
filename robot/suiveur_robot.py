"""Le G1 se tourne vers les gens, en direct (Orin). Indépendant de l'agent : main.py n'est pas utilisé.

Chaîne : caméra du nez -> g1_visage (Thor) -> pont_visages.py (UDP) -> ici : angle de chaque visage
-> pivot.py (départ au-delà de 8°, arrêt sous 3°, le plus proche) -> rampe 1 rad/s²
-> SetVelocity(0, 0, v) toutes les 50 ms, validité 0,5 s (consigne du stick de rotation, API 7105).
C'est le contrôleur Unitree qui fait les pas et garde l'équilibre ; aucun moteur n'est commandé ici.

À NE LANCER QUE robot suspendu (émerillon), mode actif (FSM 500), main.py arrêté, télécommande en main.

  python3 suiveur_robot.py --a-blanc                 # n'envoie RIEN : affiche ce qu'il ferait (commencer par là)
  python3 suiveur_robot.py --confirme-suspendu       # le robot se tourne vers les visages

Sécurités : consigne 0 si plus de nouvelles du relais (0,5 s) ; pas de rotation si le visage le plus proche
est à moins de --distance-min, et pas de reprise avant qu'il soit 0,2 m plus loin ; arrêt si le bassin penche
de plus de 10° ou si le robot sort du mode actif ; Ctrl+C ramène la consigne à 0.

Retour face à l'entrée : la direction du robot AU LANCEMENT est prise comme « face à l'entrée » (le placer
face à l'entrée avant de lancer). Après --retour-apres secondes sans personne, il y revient.
--sans-retour pour garder l'ancien comportement.

Étirement : après --etirement-apres secondes sans personne (5 min par défaut), revenu face à l'entrée, le
robot s'étire l'épaule (etirement.py, bras seulement, ~25 s). Si quelqu'un arrive, les bras redescendent
(1,5 s) puis il se tourne vers lui. --etirement-apres 0 : jamais. À blanc, il l'annonce sans bouger.
"""
import argparse
import json
import math
import os
import signal
import socket
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pivot import Pivot, Reglages, Visiteur, ramener
import etirement

PORT = 8771
DT = 0.05
RAMPE = 1.0
DUREE_CONSIGNE = 0.5
SILENCE = 0.5
MEMOIRE = 1.0              # s : un visage qui disparaît un instant est gardé (la détection clignote)
INCLINAISON_MAX = 10.0
LARGEUR_VISAGE = 0.16      # m, pour estimer la distance d'après la largeur du visage dans l'image


def angle_et_distance(cx, l, champ):
    """Centre x et largeur normalisés -> (angle en rad, + à gauche ; distance en m)."""
    t = math.tan(champ / 2)
    angle = math.atan((0.5 - cx) * 2 * t)
    distance = LARGEUR_VISAGE / max(1e-3, 2 * t * l)
    return angle, distance


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--a-blanc', action='store_true', help="n'envoie aucune consigne, affiche seulement")
    p.add_argument('--confirme-suspendu', action='store_true', help='robot suspendu, télécommande en main')
    p.add_argument('--vitesse', type=float, default=0.2, help='rad/s (au plus 0,3)')
    p.add_argument('--champ', type=float, default=70.0, help='champ horizontal de la caméra du nez (degrés, à recaler)')
    p.add_argument('--distance-min', type=float, default=0.8, help="pas de rotation si quelqu'un est plus près (m)")
    p.add_argument('--retour-apres', type=float, default=5.0, help="s sans personne avant de revenir face à l'entrée")
    p.add_argument('--sans-retour', action='store_true', help="ne jamais revenir face à l'entrée")
    p.add_argument('--etirement-apres', type=float, default=300.0, help='s sans personne avant de s\'étirer (0 : jamais)')
    a = p.parse_args()
    if not 0 < a.vitesse <= 0.3:
        raise SystemExit('vitesse refusée : au plus 0,3 rad/s')
    if not a.a_blanc and not a.confirme_suspendu:
        raise SystemExit('refusé : --a-blanc pour essayer sans bouger, ou --confirme-suspendu pour de vrai')
    if subprocess.run(['pgrep', '-f', 'main.py'], capture_output=True, text=True).stdout.strip():
        raise SystemExit('refusé : main.py tourne. Deux programmes enverraient des consignes de marche.')

    sys.path.insert(0, '/home/unitree/unitree_sdk2_python')
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    ChannelFactoryInitialize(0, 'eth0')
    etat = {}
    sub = ChannelSubscriber('rt/lowstate', LowState_)
    sub.Init(lambda m: etat.__setitem__('m', m), 10)
    loco = LocoClient(); loco.SetTimeout(1.0); loco.Init()
    for api in (7001, 7105):
        loco._RegistApi(api, 0)

    def fsm():
        try:
            code, data = loco._Call(7001, '{}')
            return json.loads(data)['data'] if code == 0 else None
        except Exception:
            return None

    def envoyer(v):
        if not a.a_blanc:
            loco._Call(7105, json.dumps({'velocity': [0.0, 0.0, float(v)], 'duration': DUREE_CONSIGNE}))

    if not a.a_blanc and fsm() not in (500, 501):
        raise SystemExit(f'refusé : robot en mode {fsm()}, pas en mode actif (Damp -> 4 -> 500). Rien envoyé.')

    # positions des visages reçues du relais de la Thor
    recu = {'t': 0.0, 'visages': []}
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('0.0.0.0', PORT)); s.settimeout(0.5)

    def ecouter():
        while True:
            try:
                d = json.loads(s.recv(65536))
                recu['visages'], recu['t'] = d['visages'], time.time()
            except socket.timeout:
                pass
            except Exception:
                pass
    threading.Thread(target=ecouter, daemon=True).start()

    stop = {'raison': None}
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__('raison', 'Ctrl+C'))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__('raison', 'SIGTERM'))

    def surveiller():
        while stop['raison'] is None:
            if not a.a_blanc and fsm() not in (500, 501):
                stop['raison'] = 'robot plus en mode actif'
            time.sleep(0.5)
    threading.Thread(target=surveiller, daemon=True).start()

    champ = math.radians(a.champ)
    piv = Pivot(Reglages(champ_camera=champ, vitesse=a.vitesse, trop_pres=a.distance_min,
                         repart=a.distance_min + 0.2, retour_apres=None if a.sans_retour else a.retour_apres))
    # direction de départ = face à l'entrée (lacet de la centrale du robot)
    lacet0 = None
    for _ in range(40):
        if etat.get('m') is not None:
            lacet0 = etat['m'].imu_state.rpy[2]
            break
        time.sleep(0.05)
    if lacet0 is None and not a.sans_retour:
        print("pas de nouvelles de la centrale (rt/lowstate) : pas de retour face à l'entrée", flush=True)
    etire = None
    if a.etirement_apres > 0 and not a.a_blanc:
        publier, lire_bras, _ = etirement.brancher_sdk(0, 'eth0', False, initialiser=False)
        etire = etirement.Etirement(publier, lire_bras)
    fil_etire = None
    t_personne = time.time()               # dernier visage vu (ou dernier étirement)
    v, dernier, t_aff = 0.0, None, 0.0
    memoire, t_memoire = [], 0.0
    print(('À BLANC : aucune consigne envoyée. ' if a.a_blanc else 'EN DIRECT : le robot va se tourner. ')
          + 'Ctrl+C pour arrêter.', flush=True)
    while stop['raison'] is None:
        frais = time.time() - recu['t'] < SILENCE
        vus = [Visiteur(*angle_et_distance(f['cx'], f['l'], champ)) for f in recu['visages']] if frais else []
        if vus:
            memoire, t_memoire = vus, time.time()
        elif frais and time.time() - t_memoire < MEMOIRE:
            vus = memoire                      # trou de détection : on garde le dernier visage vu
        m = etat.get('m')
        lacet = None if lacet0 is None or m is None else ramener(m.imu_state.rpy[2] - lacet0)
        proche = min(vus, key=lambda x: x.distance) if vus else None
        if vus:
            t_personne = time.time()
        if frais:
            voulue, etat_piv = piv.pas(vus, lacet=lacet, dt=DT)
        else:                                  # relais muet : on ne sait pas s'il y a quelqu'un, on ne bouge pas
            voulue, etat_piv = 0.0, 'pas de nouvelles du relais (Thor)'
        # étirement : seulement au calme, face à l'entrée, relais qui répond
        en_etirement = fil_etire is not None and fil_etire.is_alive()
        if en_etirement:
            if vus and not etire.stop.is_set():
                etire.stop.set()               # quelqu'un arrive : les bras redescendent d'abord
            voulue, etat_piv = 0.0, 'étirement' + (' interrompu, les bras redescendent' if etire.stop.is_set() else '')
        elif (a.etirement_apres > 0 and frais and etat_piv == 'personne' and abs(v) < 1e-3
              and time.time() - t_personne >= a.etirement_apres):
            t_personne = time.time()           # le prochain, pas avant un autre délai complet
            if etire is None:
                print(f'{time.strftime("%H:%M:%S")}  (à blanc) lancerait l\'étirement', flush=True)
            else:
                fil_etire = threading.Thread(target=etire.jouer, kwargs={'afficher': lambda t: print(
                    f'{time.strftime("%H:%M:%S")}  {t}', flush=True)}, daemon=True)
                fil_etire.start()
                voulue, etat_piv = 0.0, 'étirement'
        if m is not None:
            r, t, _ = (math.degrees(x) for x in m.imu_state.rpy)
            if max(abs(r), abs(t)) > INCLINAISON_MAX:
                stop['raison'] = f'bassin penché ({r:.1f}° / {t:.1f}°)'
                break
        v += max(-RAMPE * DT, min(RAMPE * DT, voulue - v))
        envoyer(v)
        texte = etat_piv + (f' : visage à {math.degrees(proche.angle):+.0f}°, {proche.distance:.1f} m' if proche else '')
        if lacet is not None:
            texte += f'   (orientation {math.degrees(lacet):+.0f}° par rapport à l\'entrée)'
        if etat_piv != dernier or time.time() - t_aff > 1.0:
            print(f'{time.strftime("%H:%M:%S")}  {texte}   consigne {v:+.2f} rad/s', flush=True)
            dernier, t_aff = etat_piv, time.time()
        time.sleep(DT)
    print(f'ARRÊT : {stop["raison"]} -> consigne ramenée à 0', flush=True)
    if fil_etire is not None and fil_etire.is_alive():
        etire.stop.set()                       # les bras redescendent en douceur avant de quitter
        fil_etire.join(5)
    while abs(v) > 1e-6:
        v -= max(-RAMPE * DT, min(RAMPE * DT, v))
        envoyer(v); time.sleep(DT)
    for _ in range(5):
        envoyer(0.0); time.sleep(DT)


if __name__ == '__main__':
    main()
