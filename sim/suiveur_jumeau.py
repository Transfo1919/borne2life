"""Le robot se tourne vers les visiteurs, sur le jumeau numérique.

Même chaîne que prévue sur le robot, sauf la caméra :
  visages vus (ici : caméra simulée du jumeau, GET /camera)  ->  pivot.py (zone morte 8°, arrêt 3°)
  ->  rampe 1 rad/s²  ->  SetVelocity(0, 0, v) toutes les 50 ms, validité 0,5 s (API de marche 7105)

Uniquement sur le jumeau (domaine DDS 1, interface lo). Robot du jumeau en mode actif (500).

  ~/miniconda3/envs/jumeau/bin/python suiveur_jumeau.py
puis, sur la page du flux : « Un homme passe devant » (ou POST /visiteur?scenario=passe_devant).
Ctrl+C : consigne ramenée à 0.
"""
import json
import math
import os
import signal
import sys
import time
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pivot import Pivot, Visiteur, ramener

URL = 'http://127.0.0.1:8765/camera'
DT = 0.05
RAMPE = 1.0
DUREE_CONSIGNE = 0.5


def main():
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
        voulue, etat = piv.pas(vus, lacet=lacet, dt=DT)
        v += max(-RAMPE * DT, min(RAMPE * DT, voulue - v))
        loco._Call(7105, json.dumps({'velocity': [0.0, 0.0, v], 'duration': DUREE_CONSIGNE}))
        if etat != etat_avant:
            cible = min(vus, key=lambda x: x.distance) if vus else None
            print(f'{time.strftime("%H:%M:%S")}  {etat}' + (f'  (visage à {math.degrees(cible.angle):+.0f}°)' if cible else ''), flush=True)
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
