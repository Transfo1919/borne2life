"""Le robot se tourne vers les visiteurs, sur le jumeau numérique.

Même chaîne que prévue sur le robot, sauf la caméra :
  visages vus (ici : caméra simulée du jumeau, GET /camera)  ->  pivot.py (zone morte 8°, arrêt 3°)
  ->  rampe 1 rad/s²  ->  SetVelocity(0, 0, v) toutes les 50 ms, validité 0,5 s (API de marche 7105)

Uniquement sur le jumeau (domaine DDS 1, interface lo). Robot du jumeau en mode actif (500).

  ~/miniconda3/envs/jumeau/bin/python suiveur_jumeau.py
puis, sur la page du flux : « Un homme passe devant » (ou POST /visiteur?scenario=passe_devant).
Ctrl+C : consigne ramenée à 0.

  --barriere : jumeau lancé avec --accueil. La caméra du plafond (GET /plafond, 5 images/s) est lue par
  barriere.py : si le marqueur du robot approche d'une limite, si on ne le voit plus, ou si la caméra
  se tait, plus aucune rotation (consigne 0 tout de suite) jusqu'à ce que tout redevienne normal.
  Avec la barrière, le robot revient aussi à son poste s'il a dérivé de plus de 35 cm (poste.py) ;
  même figé près d'une limite, il a le droit de faire ce pas de retour, qui l'en éloigne.
"""
import argparse
import re
import json
import math
import os
import signal
import sys
import threading
import time
import urllib.request

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pivot import Pivot, Visiteur, ramener

URL = 'http://127.0.0.1:8765/camera'
URL_PLAFOND = 'http://127.0.0.1:8765/plafond'
URL_BARRIERE = 'http://127.0.0.1:8765/barriere'
DT = 0.05
RAMPE = 1.0
DUREE_CONSIGNE = 0.5


class Garde(threading.Thread):
    """Lit la caméra du plafond en continu et tient à jour l'état de la barrière."""

    def __init__(self):
        super().__init__(daemon=True)
        from barriere import Barriere
        self.b = Barriere()
        self.etat = self.b.dernier
        self.verrou = threading.Lock()

    def run(self):
        while True:
            t0 = time.time()
            try:
                jpg = urllib.request.urlopen(URL_PLAFOND, timeout=0.5).read()
                e = self.b.image(cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE))
            except Exception:
                e = self.b.etat()                 # pas d'image : au bout de 1 s, figé
            with self.verrou:
                self.etat = e
            try:
                corps = json.dumps({'bouge_permis': e.bouge_permis, 'raison': e.raison, 'position': e.position}).encode()
                urllib.request.urlopen(urllib.request.Request(URL_BARRIERE, data=corps, method='POST'), timeout=0.3)
            except Exception:
                pass
            time.sleep(max(0.0, 0.2 - (time.time() - t0)))

    def permis(self):
        with self.verrou:
            return self.etat


def sans_distance(etat):
    """Pour le journal : '... (0.42 m)' ne compte pas comme un changement d'état."""
    return re.sub(r' [(][0-9.]+ m[)]', '', etat)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('--barriere', action='store_true', help='barrière invisible par la caméra du plafond')
    a = a.parse_args()
    import unitree_sdk2py.core.channel as canal
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    canal.ChannelConfigHasInterface = canal.ChannelConfigHasInterface.replace(
        '/tmp/cdds.LOG', os.path.abspath('cdds_suiveur.log'))
    ChannelFactoryInitialize(1, 'lo')          # jumeau seulement
    etat_bas = {}
    sub = ChannelSubscriber('rt/lowstate', LowState_)
    sub.Init(lambda m: etat_bas.__setitem__('m', m), 10)
    loco = LocoClient(); loco.SetTimeout(1.0); loco.Init()
    for api in (7001, 7105):
        loco._RegistApi(api, 0)
    code, data = loco._Call(7001, '{}')
    fsm = json.loads(data)['data'] if code == 0 else None
    if fsm not in (500, 501):
        raise SystemExit(f'refusé : jumeau en mode {fsm}, pas en mode actif (Damp -> 4 -> 500)')

    stop = {'v': False}
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__('v', True))
    piv, v, etat_avant = Pivot(), 0.0, None
    garde, poste = None, None
    if a.barriere:
        import accueil
        from poste import Poste, eloigne_des_limites
        garde, poste = Garde(), Poste(*accueil.POSTE)
        garde.start()
    time.sleep(0.5)
    lacet0 = etat_bas['m'].imu_state.rpy[2] if 'm' in etat_bas else None   # départ = face à l'entrée
    print('suiveur prêt : lancer un visiteur depuis la page du flux. Ctrl+C pour arrêter.', flush=True)
    while not stop['v']:
        try:
            vus = [Visiteur(x['angle'], x['distance']) for x in json.load(urllib.request.urlopen(URL, timeout=0.5))]
        except Exception:
            vus = []                           # caméra muette = personne : on ne tourne pas
        m = etat_bas.get('m')
        lacet = None if lacet0 is None or m is None else ramener(m.imu_state.rpy[2] - lacet0)
        if garde is not None and garde.permis().cap is not None:
            lacet = garde.permis().cap       # cap vrai lu au plafond (0 = face à l'entrée), ne dérive pas
        voulue, etat = piv.pas(vus, lacet=lacet, dt=DT)
        v += max(-RAMPE * DT, min(RAMPE * DT, voulue - v))
        vx = vy = 0.0
        if garde is not None:
            g = garde.permis()
            vx, vy, retour = poste.pas(g.position, g.cap)
            if retour and g.bouge_permis:
                etat = f'{etat}, {retour}'
            if not g.bouge_permis:
                v, etat = 0.0, f'FIGÉ : {g.raison}'      # pas de rampe : la consigne tombe à 0 tout de suite
                if retour and eloigne_des_limites(g.position, g.cap, vx, vy):
                    etat = f'{etat}, mais {retour}'
                else:
                    vx = vy = 0.0
        loco._Call(7105, json.dumps({'velocity': [vx, vy, v], 'duration': DUREE_CONSIGNE}))
        if sans_distance(etat) != sans_distance(etat_avant or ''):
            cible = min(vus, key=lambda x: x.distance) if vus else None
            print(f'{time.strftime("%H:%M:%S")}  {sans_distance(etat)}' + (f'  (visage à {math.degrees(cible.angle):+.0f}°)' if cible else ''), flush=True)
            etat_avant = etat
        time.sleep(DT)
    while abs(v) > 1e-6:
        v -= max(-RAMPE * DT, min(RAMPE * DT, v))
        loco._Call(7105, json.dumps({'velocity': [0.0, 0.0, v], 'duration': DUREE_CONSIGNE}))
        time.sleep(DT)
    loco._Call(7105, json.dumps({'velocity': [0.0, 0.0, 0.0], 'duration': DUREE_CONSIGNE}))
    print('arrêté, consigne à 0')


if __name__ == '__main__':
    main()
