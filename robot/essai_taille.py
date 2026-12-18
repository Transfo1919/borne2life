"""Essai P1-1 : tourner la taille du G1 à la main, palier par palier (voir protocoles/P1-1_taille_a_la_main.md).

À NE LANCER QUE robot debout et suspendu, harnais avec un peu de mou, quelqu'un à la télécommande,
agent (main.py) arrêté, robot en mode actif (FSM 500). Le programme refuse de bouger sans
--confirme-suspendu, ou si le robot n'est pas en mode actif, et s'arrête s'il en sort.

Principe, repris de robot/arm_sdk.py de l'agent (qui fonctionne sur ce robot) :
- canal rt/arm_sdk ; motor_cmd[29].q = poids de mélange avec le contrôleur Unitree (0 à 1) ;
- les 17 articulations du haut du corps (bras + taille) sont TOUJOURS commandées à kp plein,
  jamais kp = 0 (une taille molle a déjà fait perdre l'équilibre au robot) ;
- seule l'articulation 12 (WaistYaw) bouge ; les autres restent à leur position mesurée au départ ;
- poids monté de 0 à 1 en 1 s au début, redescendu de 1 à 0 en 1 s à la fin, taille revenue à
  sa position de départ avant de rendre la main.

Exemples :
  python3 essai_taille.py --plan --angle 20 --vitesse 0.2          # affiche le plan, ne bouge rien
  python  essai_taille.py --jumeau --angle 20 --vitesse 0.2        # sur le jumeau numérique (PC de calcul)
  python3 essai_taille.py --sans-mouvement --confirme-suspendu      # étape 0 : rampe du poids à 0°
  python3 essai_taille.py --angle 10 --vitesse 0.2 --confirme-suspendu
  python3 essai_taille.py --angle 45 --vitesse 0.5 --allers-retours 10 --confirme-suspendu

Arrêt : Ctrl+C -> retour à la position de départ puis rampe du poids. Arrêt automatique (même
retour) si le bassin penche trop ou si la taille ne suit pas la consigne.
Journal CSV à 50 Hz dans essais/taille_<date>.csv.
"""
import argparse
import csv
import json
import threading
import math
import os
import signal
import subprocess
import sys
import time

# --- limites de sécurité (protocole P1-1) ------------------------------------------
ANGLE_MAX = 45.0          # degrés, butée prévue de la phase 1
VITESSE_MAX = 0.5         # rad/s
INCLINAISON_MAX = 5.0     # degrés de roulis ou tangage du bassin -> arrêt
ECART_SUIVI_MAX = 10.0    # degrés entre consigne et mesure de la taille -> arrêt
TEMP_MAX = 70             # °C sur le moteur de taille -> arrêt
MODES_ACTIFS = (500, 501) # rt/arm_sdk n'est utilisé qu'en mode actif ; Damp (1) = robot qui tombe

# --- commande, mêmes valeurs que robot/arm_sdk.py ---------------------------------
ARTICULATIONS = [15, 16, 17, 18, 19, 20, 21,     # bras gauche
                 22, 23, 24, 25, 26, 27, 28,     # bras droit
                 12, 13, 14]                     # taille : lacet, roulis, tangage
I_LACET = 14              # position de WaistYaw (12) dans la liste ci-dessus
POIDS = 29                # motor_cmd[29].q = poids arm_sdk
KP, KD = 60.0, 1.5
DT = 0.02                 # 50 Hz
RAMPE_POIDS = 1.0         # s


# --- trajectoire (pure, testable sans robot) --------------------------------------
def duree_mouvement(ecart_rad, vitesse):
    """Profil en cosinus : vitesse de pointe = vitesse demandée."""
    return math.pi * abs(ecart_rad) / (2 * vitesse) if ecart_rad else 0.0


def profil(depart, arrivee, vitesse):
    """Liste des consignes (rad) de depart à arrivee, une tous les DT, vitesse de pointe <= vitesse."""
    d = duree_mouvement(arrivee - depart, vitesse)
    n = max(1, math.ceil(d / DT))
    return [depart + (arrivee - depart) * (1 - math.cos(math.pi * k / n)) / 2 for k in range(1, n + 1)]


def plan(base, angle_deg, vitesse, cote, tenir, allers_retours):
    """Suite d'étapes (nom, liste de consignes en rad), relative à la position de départ base."""
    a = math.radians(angle_deg)
    cibles = {'gauche': [a], 'droite': [-a], 'les_deux': [a, -a]}[cote]
    etapes = []
    for _ in range(max(1, allers_retours)):
        for c in cibles:
            etapes.append((f'aller {math.degrees(c):+.0f}°', profil(base, base + c, vitesse)))
            etapes.append((f'tenir {tenir:.0f} s', [base + c] * round(tenir / DT)))
            etapes.append(('retour 0°', profil(base + c, base, vitesse)))
            etapes.append(('pause 5 s', [base] * round(5 / DT)))
    return etapes


def mode_ok(fsm):
    return fsm in MODES_ACTIFS


def verifier_reglages(angle, vitesse):
    if not 0 <= angle <= ANGLE_MAX:
        raise SystemExit(f'angle {angle}° refusé : entre 0 et {ANGLE_MAX}° (butée de la phase 1)')
    if not 0 < vitesse <= VITESSE_MAX:
        raise SystemExit(f'vitesse {vitesse} rad/s refusée : au plus {VITESSE_MAX} rad/s')


# --- robot ------------------------------------------------------------------------
class Taille:
    def __init__(self, domaine=0, interface='eth0'):
        sys.path.insert(0, '/home/unitree/unitree_sdk2_python')
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
        from unitree_sdk2py.utils.crc import CRC
        self._nouveau = unitree_hg_msg_dds__LowCmd_
        self._crc = CRC()
        self.etat = None
        if domaine == 1:   # jumeau : journal DDS à part (/tmp/cdds.LOG peut appartenir à un autre utilisateur)
            import unitree_sdk2py.core.channel as canal
            canal.ChannelConfigHasInterface = canal.ChannelConfigHasInterface.replace(
                '/tmp/cdds.LOG', os.path.abspath('cdds_essai.log'))
        ChannelFactoryInitialize(domaine, interface)
        # Mode du robot, lu au service « sport » (API 7001, lecture seule). Le SDK du robot n'a pas
        # de fonction GetFsmId : on appelle l'API directement.
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
        self._loco = LocoClient()
        self._loco.SetTimeout(1.0)
        self._loco.Init()
        self._loco._RegistApi(7001, 0)
        fsm = self.fsm()
        if not mode_ok(fsm):
            raise SystemExit(f'refusé : robot en mode {fsm} ({"pas de réponse" if fsm is None else "pas actif"}). '
                             'Mettre en mode actif à la télécommande (Damp -> Locked Standing -> Start, FSM 500). Rien envoyé.')
        # Personne d'autre ne doit écrire dans rt/arm_sdk : deux consignes contradictoires
        # sur le haut du corps = saccades. On écoute 2 s AVANT d'ouvrir notre propre canal.
        autres = []
        ecoute = ChannelSubscriber('rt/arm_sdk', LowCmd_)
        ecoute.Init(lambda m: autres.append(1), 10)
        time.sleep(2.0)
        ecoute.Close()
        if autres:
            raise SystemExit(f'refusé : un autre programme écrit dans rt/arm_sdk ({len(autres)} messages en 2 s). '
                             'Trouver et arrêter ce programme avant l\'essai. Rien envoyé.')
        self._pub = ChannelPublisher('rt/arm_sdk', LowCmd_)
        self._pub.Init()
        self._sub = ChannelSubscriber('rt/lowstate', LowState_)
        self._sub.Init(lambda m: setattr(self, 'etat', m), 10)
        t0 = time.time()
        while self.etat is None:
            if time.time() - t0 > 5:
                raise SystemExit('pas de rt/lowstate en 5 s : robot éteint ou réseau absent, rien envoyé')
            time.sleep(0.05)

    def fsm(self):
        try:
            code, data = self._loco._Call(7001, '{}')
            return json.loads(data)['data'] if code == 0 else None
        except Exception:
            return None

    def positions(self):
        return [self.etat.motor_state[j].q for j in ARTICULATIONS]

    def mesures(self):
        e = self.etat
        roulis, tangage, _ = (math.degrees(v) for v in e.imu_state.rpy)
        m = e.motor_state[12]
        temp = max(m.temperature) if hasattr(m.temperature, '__len__') else m.temperature
        return dict(lacet_mesure=m.q, roulis=roulis, tangage=tangage, temp=temp)

    def envoyer(self, q, poids):
        cmd = self._nouveau()
        cmd.motor_cmd[POIDS].q = poids
        for i, j in enumerate(ARTICULATIONS):
            c = cmd.motor_cmd[j]
            c.q, c.dq, c.tau, c.kp, c.kd = q[i], 0.0, 0.0, KP, KD
        cmd.crc = self._crc.Crc(cmd)
        self._pub.Write(cmd)


def agent_lance():
    r = subprocess.run(['pgrep', '-f', 'main.py'], capture_output=True, text=True)
    return bool(r.stdout.strip())


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--angle', type=float, default=5.0, help='degrés de chaque côté (0 à 45)')
    p.add_argument('--vitesse', type=float, default=0.2, help='rad/s, vitesse de pointe (au plus 0,5)')
    p.add_argument('--cote', choices=['gauche', 'droite', 'les_deux'], default='les_deux')
    p.add_argument('--tenir', type=float, default=5.0, help='secondes à l\'angle')
    p.add_argument('--allers-retours', type=int, default=1)
    p.add_argument('--sans-mouvement', action='store_true', help='étape 0 : rampe du poids seule, taille immobile')
    p.add_argument('--plan', action='store_true', help='affiche le plan et sort, sans rien envoyer')
    p.add_argument('--confirme-suspendu', action='store_true', help='robot debout ET suspendu, télécommande en main')
    p.add_argument('--jumeau', action='store_true',
                   help='parle au jumeau numérique (sim/jumeau.py : domaine DDS 1, interface lo), jamais au robot')
    a = p.parse_args()
    verifier_reglages(a.angle, a.vitesse)

    etapes = [] if a.sans_mouvement else plan(0.0, a.angle, a.vitesse, a.cote, a.tenir, a.allers_retours)
    duree = sum(len(c) for _, c in etapes) * DT + 2 * RAMPE_POIDS
    print(f'plan : {len(etapes)} étapes, {duree:.0f} s au total')
    for nom, c in etapes[:8]:
        print(f'  {nom:12s} {len(c) * DT:5.1f} s')
    if a.plan:
        return
    if a.jumeau:
        print('JUMEAU : domaine DDS 1, interface lo. Le vrai robot (domaine 0) ne peut pas recevoir ces commandes.')
        robot = Taille(domaine=1, interface='lo')
    else:
        if not a.confirme_suspendu:
            raise SystemExit('refusé : ajouter --confirme-suspendu (robot debout et suspendu, télécommande en main)')
        if agent_lance():
            raise SystemExit('refusé : main.py tourne. Deux programmes sur rt/arm_sdk se disputeraient le haut du corps.')
        robot = Taille()
    base_q = robot.positions()
    base = base_q[I_LACET]
    etapes = [] if a.sans_mouvement else plan(base, a.angle, a.vitesse, a.cote, a.tenir, a.allers_retours)
    os.makedirs('essais', exist_ok=True)
    journal = os.path.join('essais', time.strftime('taille_%Y-%m-%d_%H%M%S.csv'))
    arret = {'raison': None}
    signal.signal(signal.SIGINT, lambda *_: arret.__setitem__('raison', 'Ctrl+C'))
    signal.signal(signal.SIGTERM, lambda *_: arret.__setitem__('raison', 'SIGTERM'))

    def surveiller_mode():   # quelqu'un repasse en Damp à la télécommande -> on arrête
        while arret['raison'] is None and not fini.is_set():
            fsm = robot.fsm()
            if not mode_ok(fsm):
                arret['raison'] = f'robot plus en mode actif (mode {fsm})'
            fini.wait(0.5)
    fini = threading.Event()
    threading.Thread(target=surveiller_mode, daemon=True).start()

    with open(journal, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'etape', 'poids', 'lacet_consigne_deg', 'lacet_mesure_deg', 'roulis_deg', 'tangage_deg', 'temp_taille'])
        t0 = time.time()
        consigne = base

        def pas(nom, cons, poids):
            q = list(base_q)
            q[I_LACET] = cons
            robot.envoyer(q, poids)
            m = robot.mesures()
            w.writerow([f'{time.time() - t0:.3f}', nom, f'{poids:.2f}', f'{math.degrees(cons - base):.2f}',
                        f'{math.degrees(m["lacet_mesure"] - base):.2f}', f'{m["roulis"]:.2f}', f'{m["tangage"]:.2f}', m['temp']])
            if arret['raison'] is None and poids >= 1.0:
                if max(abs(m['roulis']), abs(m['tangage'])) > INCLINAISON_MAX:
                    arret['raison'] = f'bassin penché ({m["roulis"]:.1f}° / {m["tangage"]:.1f}°)'
                elif abs(math.degrees(m['lacet_mesure'] - cons)) > ECART_SUIVI_MAX:
                    arret['raison'] = 'la taille ne suit pas la consigne'
                elif m['temp'] >= TEMP_MAX:
                    arret['raison'] = f'moteur de taille à {m["temp"]} °C'
            time.sleep(DT)

        # 1. prise de main progressive, à la position mesurée
        n = round(RAMPE_POIDS / DT)
        for k in range(1, n + 1):
            pas('prise de main', base, k / n)
        # 2. paliers
        for nom, consignes in etapes:
            for cons in consignes:
                if arret['raison']:
                    break
                consigne = cons
                pas(nom, cons, 1.0)
            if arret['raison']:
                break
        # 3. toujours : retour à la position de départ, puis on rend la main
        if arret['raison']:
            print(f'ARRÊT : {arret["raison"]} -> retour à la position de départ')
        for cons in profil(consigne, base, min(a.vitesse, 0.2)) if abs(consigne - base) > 1e-4 else []:
            pas('retour sécurité', cons, 1.0)
        for k in range(n - 1, -1, -1):
            pas('rend la main', base, k / n)
    fini.set()
    print(f'terminé{" (arrêt : " + arret["raison"] + ")" if arret["raison"] else ""}. Journal : {journal}')


if __name__ == '__main__':
    main()
