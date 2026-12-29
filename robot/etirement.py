"""borne2life : le G1 s'étire les coudes après un moment sans personne.

Les deux bras se tendent devant lui, les poignets se relèvent, les coudes se plient puis se
retendent, et les bras redescendent (environ 13 s). Seuls les bras bougent, par rt/arm_sdk comme
les poses de l'agent (robot/arm_sdk.py) : la taille reste tenue à sa position mesurée, l'équilibre
reste au contrôleur Unitree.

Utilisé par suiveur_robot.py (--etirement-apres), ou seul pour l'essayer :

  python3 etirement.py --a-blanc                 # n'envoie RIEN : affiche la séquence
  python3 etirement.py --confirme-suspendu       # robot suspendu, mode actif, main.py arrêté
  python3 etirement.py --jumeau                  # sur le jumeau numérique (domaine 1, lo)

Les bras vont jusqu'à environ 0,6 m devant le robot : ne jamais s'étirer avec quelqu'un devant.
"""
import argparse
import math
import subprocess
import sys
import threading
import time

# Ordre des 17 valeurs, le même que robot/arm_sdk.py de l'agent :
# 0-6 bras gauche, 7-13 bras droit (épaule tangage, roulis, lacet, coude, poignet roulis, tangage, lacet),
# 14-16 taille (lacet, roulis, tangage). Moteurs correspondants :
MOTEURS = [15, 16, 17, 18, 19, 20, 21,
           22, 23, 24, 25, 26, 27, 28,
           12, 13, 14]
ACTIVATION = 29                 # motor_cmd[29].q = poids de rt/arm_sdk
BRAS = range(0, 14)             # jamais la taille (14-16)
KP, KD = 60.0, 1.5              # valeurs de l'agent (exemple officiel g1_arm7_sdk_dds_example)
DT = 0.02                       # 50 Hz
DUREE_RENDU = 1.0               # s : le poids repasse de 1 à 0 à la fin

EPAULE, ROULIS, COUDE, POIGNET = 0, 1, 3, 5   # indices dans un bras (+7 pour le bras droit)

# Butées du G1 (modèle g1_29dof d'Unitree), en degrés, pour ces trois articulations
BUTEES = {EPAULE: (-177, 153), COUDE: (-60, 120), POIGNET: (-92.5, 92.5)}
BUTEES_ROULIS = {0: (-91, 129), 7: (-129, 91)}   # le roulis n'est pas symétrique
VITESSE_MAX = math.radians(120)    # rad/s : aucune articulation ne va plus vite pendant l'étirement


def _pose(base, epaule=None, coude=None, poignet=None, ecart=None):
    """Pose des deux bras (symétrique), en degrés ; None = position de départ.
    ecart : bras écartés vers l'extérieur (roulis + à gauche, - à droite)."""
    q = list(base)
    for cote in (0, 7):
        for i, v in ((EPAULE, epaule), (COUDE, coude), (POIGNET, poignet)):
            if v is not None:
                q[cote + i] = math.radians(v)
        if ecart is not None:
            q[cote + ROULIS] = math.radians(ecart if cote == 0 else -ecart)
    return q


def sequence(base):
    """Étapes [(durée en s, pose visée, nom)] à partir de la position mesurée des bras."""
    # bras tendus devant, à l'horizontale, écartés de 20° : coudes pliés, les mains ne se touchent pas
    devant = dict(epaule=-80, coude=90, ecart=20)
    return [
        (2.5, _pose(base, poignet=0, **devant), 'bras tendus devant'),
        (1.0, _pose(base, poignet=-35, **devant), 'poignets relevés'),
        (1.5, _pose(base, poignet=-35, **devant), 'tient'),
        (2.0, _pose(base, epaule=-80, coude=-30, poignet=0, ecart=20), 'coudes pliés'),
        (1.0, _pose(base, epaule=-80, coude=-30, poignet=0, ecart=20), 'tient'),
        (2.0, _pose(base, poignet=0, **devant), 'coudes tendus'),
        (0.5, _pose(base, poignet=0, **devant), 'tient'),
        (2.5, list(base), 'retour'),
    ]


def echantillons(base, dt=DT):
    """Poses successives toutes les dt secondes (passages en douceur), puis la position de départ."""
    q0 = list(base)
    for duree, cible, nom in sequence(base):
        n = max(1, round(duree / dt))
        for k in range(1, n + 1):
            u = (1 - math.cos(math.pi * k / n)) / 2         # départ et arrivée sans à-coup
            yield [q0[i] + (cible[i] - q0[i]) * u for i in range(17)], nom
        q0 = cible


class Etirement:
    """Joue l'étirement sur rt/arm_sdk. stop.set() : interrompt et ramène les bras en 1,5 s."""

    def __init__(self, publier, lire_bras):
        self.publier = publier          # publier(q17, poids)
        self.lire_bras = lire_bras      # () -> q17 mesurés
        self.stop = threading.Event()
        self.en_cours = False

    def jouer(self, afficher=print):
        self.en_cours = True
        try:
            base = self.lire_bras()
            q = list(base)
            for q, nom in echantillons(base):
                if self.stop.is_set():
                    afficher('étirement interrompu : les bras redescendent')
                    self._rejoindre(q, base, 1.5)
                    q = base
                    break
                if nom != getattr(self, '_nom', None):
                    afficher(f'étirement : {nom}')
                    self._nom = nom
                self.publier(q, 1.0)
                time.sleep(DT)
            # rend la main au contrôleur Unitree, en douceur
            n = round(DUREE_RENDU / DT)
            for k in range(1, n + 1):
                self.publier(base, 1.0 - k / n)
                time.sleep(DT)
        finally:
            self._nom = None
            self.en_cours = False
            self.stop.clear()

    def _rejoindre(self, de, vers, duree):
        n = round(duree / DT)
        for k in range(1, n + 1):
            u = (1 - math.cos(math.pi * k / n)) / 2
            self.publier([de[i] + (vers[i] - de[i]) * u for i in range(17)], 1.0)
            time.sleep(DT)


def brancher_sdk(domaine, interface, a_blanc):
    """(publier, lire_bras, etat) branchés sur le SDK Unitree."""
    sys.path.insert(0, '/home/unitree/unitree_sdk2_python')
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC
    ChannelFactoryInitialize(domaine, interface)
    etat = {}
    sub = ChannelSubscriber('rt/lowstate', LowState_)
    sub.Init(lambda m: etat.__setitem__('m', m), 10)
    pub = None if a_blanc else ChannelPublisher('rt/arm_sdk', LowCmd_)
    if pub:
        pub.Init()
    crc = CRC()

    def lire_bras():
        for _ in range(50):
            if 'm' in etat:
                return [etat['m'].motor_state[j].q for j in MOTEURS]
            time.sleep(0.1)
        raise RuntimeError('pas de nouvelles de rt/lowstate')

    def publier(q, poids):
        if pub is None:
            return
        cmd = unitree_hg_msg_dds__LowCmd_()
        cmd.motor_cmd[ACTIVATION].q = poids
        for i, j in enumerate(MOTEURS):      # tous à KP plein, la taille comprise (figée) : jamais de joint mou
            c = cmd.motor_cmd[j]
            c.q, c.dq, c.tau, c.kp, c.kd = q[i], 0.0, 0.0, KP, KD
        cmd.crc = crc.Crc(cmd)
        pub.Write(cmd)
    return publier, lire_bras, etat


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument('--a-blanc', action='store_true', help="n'envoie rien, affiche la séquence")
    g.add_argument('--confirme-suspendu', action='store_true', help='robot suspendu, télécommande en main')
    g.add_argument('--jumeau', action='store_true', help='jumeau numérique (domaine DDS 1, lo)')
    a = p.parse_args()
    if a.a_blanc:
        base = [0.0] * 17
        for duree, _, nom in sequence(base):
            print(f'{duree:4.1f} s  {nom}')
        print(f'total {sum(d for d, _, _ in sequence(base)):.1f} s (+ {DUREE_RENDU:.0f} s pour rendre la main)')
        return
    if a.confirme_suspendu and subprocess.run(['pgrep', '-f', 'main.py'], capture_output=True, text=True).stdout.strip():
        raise SystemExit("refusé : main.py tourne (l'agent utilise aussi rt/arm_sdk).")
    publier, lire_bras, _ = brancher_sdk(1 if a.jumeau else 0, 'lo' if a.jumeau else 'eth0', False)
    e = Etirement(publier, lire_bras)
    fil = threading.Thread(target=e.jouer, daemon=True)
    fil.start()
    try:
        while fil.is_alive():
            fil.join(0.1)
    except KeyboardInterrupt:          # Ctrl+C : les bras redescendent en douceur, on ne coupe pas d'un coup
        e.stop.set()
        fil.join(5)
    print('terminé')


if __name__ == '__main__':
    main()
