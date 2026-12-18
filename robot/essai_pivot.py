"""Essai P2-1 : faire pivoter tout le G1 sur place par l'API de marche Unitree (protocoles/P2-1_pivot_a_la_main.md).

À NE LANCER QUE robot debout et suspendu (accroche avec émerillon), quelqu'un à la télécommande,
agent (main.py) arrêté, robot en mode actif (FSM 500). Refuse sans --confirme-suspendu.

Principe : même consigne que le stick de rotation de la télécommande, LocoClient.SetVelocity(0, 0, v).
C'est le contrôleur Unitree qui fait les pas et garde l'équilibre ; ce script ne touche à aucun moteur.
- consigne renvoyée toutes les 50 ms avec une durée de validité courte (DUREE_CONSIGNE) : si le script
  meurt, le robot ne garde la dernière consigne que ce temps-là (à vérifier à l'étape 8) ;
- rampe de 1 rad/s² à la montée et à la descente ;
- freinage calculé sur l'orientation mesurée (centrale inertielle) pour s'arrêter sur l'angle visé.

Exemples :
  python3 essai_pivot.py --plan --angle 15 --vitesse 0.15
  python  essai_pivot.py --jumeau --angle 45 --vitesse 0.3              # jumeau numérique (PC de calcul)
  python3 essai_pivot.py --immobile 30 --confirme-suspendu               # étape 0 : consigne 0 pendant 30 s
  python3 essai_pivot.py --angle 15 --vitesse 0.15 --cote gauche --confirme-suspendu

Arrêt : Ctrl+C -> consigne ramenée à 0 en rampe. Arrêt automatique si le bassin penche trop, si le
robot sort du mode actif, ou si l'orientation ne bouge pas alors qu'on le commande.
Journal CSV à 20 Hz dans essais/pivot_<date>.csv.
"""
import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

ANGLE_MAX = 90.0          # degrés par rotation (P2-1 va jusqu'à 90°)
VITESSE_MAX = 0.3         # rad/s (vitesse prévue de la phase 2)
INCLINAISON_MAX = 10.0    # degrés de roulis / tangage -> arrêt (en pas, ~5° est normal)
MODES_ACTIFS = (500, 501)
RAMPE = 1.0               # rad/s²
DT = 0.05                 # 20 Hz
DUREE_CONSIGNE = 0.5      # s de validité de chaque consigne envoyée
BLOQUE_APRES = 3.0        # s commandé à pleine vitesse sans tourner -> arrêt
PAUSE = 5.0               # s entre deux rotations
TOLERANCE = 2.0           # degrés : cible atteinte
RETARD = 0.3              # s entre consigne et rotation (vu sur le jumeau ; à recaler sur le robot)


def mode_ok(fsm):
    return fsm in MODES_ACTIFS


def verifier_reglages(angle, vitesse):
    if not 0 <= angle <= ANGLE_MAX:
        raise SystemExit(f'angle {angle}° refusé : entre 0 et {ANGLE_MAX}°')
    if not 0 < vitesse <= VITESSE_MAX:
        raise SystemExit(f'vitesse {vitesse} rad/s refusée : au plus {VITESSE_MAX} rad/s')


def plan(angle_deg, cote, allers_retours):
    """Suite de cibles d'orientation (degrés, relatives au départ). Revient toujours à 0."""
    cibles = {'gauche': [angle_deg], 'droite': [-angle_deg], 'les_deux': [angle_deg, -angle_deg]}[cote]
    etapes = []
    for _ in range(max(1, allers_retours)):
        for c in cibles:
            etapes += [(f'aller {c:+.0f}°', c), ('retour 0°', 0.0)]
    return etapes


def consigne(reste_rad, v_actuelle, vitesse):
    """Vitesse à demander : vers la cible, freinage à RAMPE pour s'arrêter dessus, rampe à la montée."""
    reste_rad = reste_rad - v_actuelle * RETARD       # ce qui sera encore parcouru pendant le retard
    freinage = math.sqrt(2 * RAMPE * abs(reste_rad))
    voulue = math.copysign(min(vitesse, freinage), reste_rad) if abs(reste_rad) > math.radians(TOLERANCE) else 0.0
    pas = RAMPE * DT
    return v_actuelle + max(-pas, min(pas, voulue - v_actuelle))


def ramener(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Robot:
    def __init__(self, domaine=0, interface='eth0'):
        sys.path.insert(0, '/home/unitree/unitree_sdk2_python')
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
        if domaine == 1:   # jumeau : journal DDS à part (/tmp/cdds.LOG peut appartenir à un autre utilisateur)
            import unitree_sdk2py.core.channel as canal
            canal.ChannelConfigHasInterface = canal.ChannelConfigHasInterface.replace(
                '/tmp/cdds.LOG', os.path.abspath('cdds_essai.log'))
        ChannelFactoryInitialize(domaine, interface)
        self.etat = None
        self._sub = ChannelSubscriber('rt/lowstate', LowState_)
        self._sub.Init(lambda m: setattr(self, 'etat', m), 10)
        self._loco = LocoClient()
        self._loco.SetTimeout(1.0)
        self._loco.Init()
        for api in (7001, 7105):      # le SDK du robot n'a pas GetFsmId : appel direct
            self._loco._RegistApi(api, 0)
        t0 = time.time()
        while self.etat is None:
            if time.time() - t0 > 5:
                raise SystemExit('pas de rt/lowstate en 5 s : robot éteint ou réseau absent, rien envoyé')
            time.sleep(0.05)
        fsm = self.fsm()
        if not mode_ok(fsm):
            raise SystemExit(f'refusé : robot en mode {fsm} ({"pas de réponse" if fsm is None else "pas actif"}). '
                             'Mettre en mode actif à la télécommande (Damp -> Locked Standing -> Start, FSM 500). Rien envoyé.')

    def fsm(self):
        try:
            code, data = self._loco._Call(7001, '{}')
            return json.loads(data)['data'] if code == 0 else None
        except Exception:
            return None

    def tourner(self, v):
        p = json.dumps({'velocity': [0.0, 0.0, float(v)], 'duration': DUREE_CONSIGNE})
        code, _ = self._loco._Call(7105, p)
        return code

    def mesures(self):
        r, t, l = self.etat.imu_state.rpy
        return math.degrees(r), math.degrees(t), l


def agent_lance():
    r = subprocess.run(['pgrep', '-f', 'main.py'], capture_output=True, text=True)
    return bool(r.stdout.strip())


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--angle', type=float, default=15.0, help='degrés de chaque côté (0 à 90)')
    p.add_argument('--vitesse', type=float, default=0.15, help='rad/s, vitesse de pointe (au plus 0,3)')
    p.add_argument('--cote', choices=['gauche', 'droite', 'les_deux'], default='les_deux')
    p.add_argument('--allers-retours', type=int, default=1)
    p.add_argument('--immobile', type=float, default=0.0, help='étape 0 : consigne 0 pendant ce temps (s), sans rotation')
    p.add_argument('--plan', action='store_true', help='affiche le plan et sort, sans rien envoyer')
    p.add_argument('--confirme-suspendu', action='store_true', help='robot debout ET suspendu, télécommande en main')
    p.add_argument('--jumeau', action='store_true',
                   help='parle au jumeau numérique (sim/jumeau.py : domaine DDS 1, interface lo), jamais au robot')
    a = p.parse_args()
    verifier_reglages(a.angle, a.vitesse)
    etapes = [] if a.immobile else plan(a.angle, a.cote, a.allers_retours)
    print(f'plan : {"consigne 0 pendant %.0f s" % a.immobile if a.immobile else "%d rotations" % len(etapes)}'
          f', vitesse de pointe {a.vitesse} rad/s')
    for nom, c in etapes[:8]:
        print(f'  {nom}')
    if a.plan:
        return
    if a.jumeau:
        print('JUMEAU : domaine DDS 1, interface lo. Le vrai robot (domaine 0) ne peut pas recevoir ces commandes.')
        robot = Robot(domaine=1, interface='lo')
    else:
        if not a.confirme_suspendu:
            raise SystemExit('refusé : ajouter --confirme-suspendu (robot debout et suspendu, télécommande en main)')
        if agent_lance():
            raise SystemExit('refusé : main.py tourne. Deux programmes enverraient des consignes de marche.')
        robot = Robot()

    _, _, depart = robot.mesures()
    os.makedirs('essais', exist_ok=True)
    journal = os.path.join('essais', time.strftime('pivot_%Y-%m-%d_%H%M%S.csv'))
    arret = {'raison': None}
    signal.signal(signal.SIGINT, lambda *_: arret.__setitem__('raison', 'Ctrl+C'))
    signal.signal(signal.SIGTERM, lambda *_: arret.__setitem__('raison', 'SIGTERM'))
    fini = threading.Event()

    def surveiller_mode():   # quelqu'un repasse en Damp à la télécommande -> on arrête
        while arret['raison'] is None and not fini.is_set():
            fsm = robot.fsm()
            if not mode_ok(fsm):
                arret['raison'] = f'robot plus en mode actif (mode {fsm})'
            fini.wait(0.5)
    threading.Thread(target=surveiller_mode, daemon=True).start()

    with open(journal, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'etape', 'cible_deg', 'consigne_rad_s', 'orientation_deg', 'roulis_deg', 'tangage_deg', 'code'])
        t0 = time.time()
        v = 0.0
        bloque = 0.0

        def pas(nom, cible_deg, v):
            code = robot.tourner(v)
            r, t, l = robot.mesures()
            o = math.degrees(ramener(l - depart))
            w.writerow([f'{time.time() - t0:.3f}', nom, f'{cible_deg:.1f}', f'{v:.3f}', f'{o:.2f}', f'{r:.2f}', f'{t:.2f}', code])
            if arret['raison'] is None and max(abs(r), abs(t)) > INCLINAISON_MAX:
                arret['raison'] = f'bassin penché ({r:.1f}° / {t:.1f}°)'
            time.sleep(DT)
            return o

        if a.immobile:
            while time.time() - t0 < a.immobile and not arret['raison']:
                pas('immobile', 0.0, 0.0)
        for nom, cible in etapes:
            if arret['raison']:
                break
            o = pas(nom, cible, v)
            o_avant = o
            limite = time.time() + 3 * (math.radians(abs(cible - o)) / a.vitesse + a.vitesse / RAMPE) + 10
            while not arret['raison']:
                reste = math.radians(cible - o)
                v = consigne(reste, v, a.vitesse)
                o = pas(nom, cible, v)
                # sécurité : commandé à pleine vitesse sans que l'orientation bouge
                bloque = bloque + DT if abs(v) >= 0.9 * a.vitesse and abs(o - o_avant) < 0.05 else 0.0
                o_avant = o
                if bloque >= BLOQUE_APRES:
                    arret['raison'] = 'le robot ne tourne pas alors qu\'il est commandé'
                if abs(v) < 1e-6 and abs(reste) <= math.radians(TOLERANCE):
                    v = 0.0
                    break
                if time.time() > limite:
                    arret['raison'] = 'cible pas atteinte dans le temps prévu'
            t_pause = time.time()
            while time.time() - t_pause < PAUSE and not arret['raison']:
                pas('pause', cible, 0.0)
        # toujours : consigne ramenée à 0 en rampe, puis quelques zéros
        if arret['raison']:
            print(f'ARRÊT : {arret["raison"]} -> consigne ramenée à 0')
        while abs(v) > 1e-9:
            v = v - max(-RAMPE * DT, min(RAMPE * DT, v))
            pas('arrêt', 0.0, v)
        for _ in range(10):
            pas('arrêt', 0.0, 0.0)
    fini.set()
    _, _, l = robot.mesures()
    print(f'terminé{" (arrêt : " + arret["raison"] + ")" if arret["raison"] else ""}. '
          f'Orientation finale {math.degrees(ramener(l - depart)):+.1f}°. Journal : {journal}')


if __name__ == '__main__':
    main()
