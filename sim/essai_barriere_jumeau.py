"""Essai de la barrière invisible sur le jumeau : on fait marcher le robot vers une limite.

Le robot du jumeau (lancé avec --accueil, en mode actif 500) avance lentement vers l'escalier
ou vers le couloir. La barrière (barriere.py, caméra du plafond) doit le figer avant la marge de 50 cm.
On compare la position lue par la caméra à la vraie position du jumeau (GET /etat).

  ~/miniconda3/envs/jumeau/bin/python essai_barriere_jumeau.py --vers escalier
  ~/miniconda3/envs/jumeau/bin/python essai_barriere_jumeau.py --vers couloir

Uniquement sur le jumeau (domaine DDS 1, interface lo).
"""
import argparse
import json
import math
import os
import sys
import time
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from suiveur_jumeau import Garde

# le robot vise le milieu de la limite : il se tourne d'abord sur place (cap lu par la caméra du plafond),
# puis avance tout droit en corrigeant sa direction. Sous ~0,2 m/s la politique piétine et dérive,
# et en pas chassés elle recule aussi.
import accueil
BUTS = {'escalier': (accueil.X_ESCALIER, 0.0),
        'couloir': ((accueil.X_COULOIR + accueil.X_ESCALIER) / 2, accueil.Y_GAUCHE)}
VX = 0.3
GAIN_CAP = 1.5
URL_ETAT = 'http://127.0.0.1:8765/etat'


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--vers', choices=list(BUTS), default='escalier')
    p.add_argument('--duree', type=float, default=30.0)
    a = p.parse_args()

    import unitree_sdk2py.core.channel as canal
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    canal.ChannelConfigHasInterface = canal.ChannelConfigHasInterface.replace(
        '/tmp/cdds.LOG', os.path.abspath('cdds_essai_barriere.log'))
    ChannelFactoryInitialize(1, 'lo')
    loco = LocoClient(); loco.SetTimeout(1.0); loco.Init()
    for api in (7001, 7105):
        loco._RegistApi(api, 0)
    code, data = loco._Call(7001, '{}')
    if code != 0 or json.loads(data)['data'] not in (500, 501):
        raise SystemExit('refusé : jumeau pas en mode actif (Damp -> 4 -> 500)')

    garde = Garde(); garde.start()
    t_fin = time.time() + 3
    while not garde.permis().bouge_permis and time.time() < t_fin:
        time.sleep(0.1)
    if not garde.permis().bouge_permis:
        raise SystemExit(f'refusé dès le départ : {garde.permis().raison}')

    but = BUTS[a.vers]
    journal, fige_a, t0 = [], None, time.time()
    print(f'le robot se tourne vers {a.vers} puis avance à {VX:.2f} m/s', flush=True)
    while time.time() - t0 < a.duree:
        g = garde.permis()
        cmd, w = (0.0, 0.0), 0.0
        if g.bouge_permis and fige_a is None and g.cap is not None:
            cap_vise = math.atan2(but[1] - g.position[1], but[0] - g.position[0])
            ecart = math.atan2(math.sin(g.cap - cap_vise), math.cos(g.cap - cap_vise))
            w = max(-0.6, min(0.6, -GAIN_CAP * ecart))
            cmd = (VX, 0.0) if abs(ecart) < 0.25 else (0.0, 0.0)
        if not g.bouge_permis and fige_a is None:
            fige_a = time.time()
            print(f'{time.time() - t0:5.1f} s  FIGÉ : {g.raison}', flush=True)
        loco._Call(7105, json.dumps({'velocity': [cmd[0], cmd[1], w], 'duration': 0.5}))
        vrai = json.load(urllib.request.urlopen(URL_ETAT, timeout=0.5))
        journal.append(dict(t=round(time.time() - t0, 2), commande=cmd, permis=g.bouge_permis, raison=g.raison,
                            lu=g.position, cap_lu=g.cap, vrai=(vrai['x'], vrai['y']), cap_vrai=vrai['cap'], distances_vraies=vrai['distances']))
        if fige_a and time.time() - fige_a > 4:
            break
        time.sleep(0.1)
    loco._Call(7105, json.dumps({'velocity': [0.0, 0.0, 0.0], 'duration': 0.5}))

    vrai = json.load(urllib.request.urlopen(URL_ETAT, timeout=0.5))
    ecarts = [((j['lu'][0] - j['vrai'][0]) ** 2 + (j['lu'][1] - j['vrai'][1]) ** 2) ** 0.5
              for j in journal if j['lu']]
    bilan = dict(vers=a.vers, fige=fige_a is not None,
                 fige_apres_s=None if fige_a is None else round(fige_a - t0, 1),
                 distance_finale_limite_m=round(vrai['distances'][a.vers], 3),
                 ecart_camera_moyen_cm=round(100 * sum(ecarts) / len(ecarts), 1) if ecarts else None,
                 ecart_camera_max_cm=round(100 * max(ecarts), 1) if ecarts else None)
    print(json.dumps(bilan, ensure_ascii=False), flush=True)
    os.makedirs('essais', exist_ok=True)
    with open(f'essais/barriere_{a.vers}_{time.strftime("%Y%m%d_%H%M%S")}.json', 'w', encoding='utf-8') as f:
        json.dump(dict(bilan=bilan, journal=journal), f, ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
