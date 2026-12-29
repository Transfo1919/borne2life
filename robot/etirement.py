"""borne2life : le G1 s'étire l'épaule après un moment sans personne.

Le geste vient d'une vraie vidéo d'étirement (une main sur l'épaule, l'autre bras tendu qui croise
devant la poitrine et qu'on pousse), passée dans PromptHMR puis GMR, puis corrigée pour que les bras
ne se touchent jamais : voir mouvement/README.md. Le mouvement des bras est lu dans
etirement_epaule.json. Seuls les bras bougent, par rt/arm_sdk comme les poses de l'agent
(robot/arm_sdk.py) : la taille reste tenue à sa position mesurée, l'équilibre reste au contrôleur Unitree.

Utilisé par suiveur_robot.py (--etirement-apres), ou seul pour l'essayer :

  python3 etirement.py --a-blanc                 # n'envoie RIEN : affiche la séquence
  python3 etirement.py --confirme-suspendu       # robot suspendu, mode actif, main.py arrêté
  python3 etirement.py --jumeau                  # sur le jumeau numérique (domaine 1, lo)

Les bras restent devant la poitrine (moins de 0,5 m devant le robot) : ne pas s'étirer avec quelqu'un devant.
"""
import argparse
import json
import os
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

FICHIER = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'etirement_epaule.json')
PRISE, RETOUR = 2.5, 2.5           # s pour rejoindre le début du geste, puis revenir au repos
RALENTI = 1.0                      # > 1 : tout le geste plus lent que la vidéo
VITESSE_GESTE = 0.9 * VITESSE_MAX  # les passages plus rapides dans la vidéo sont joués au ralenti


def charger(fichier=FICHIER):
    """(images/s, liste de poses des 14 articulations des bras) : ordre gauche puis droite, comme q[0:14]."""
    with open(fichier, encoding='utf-8') as f:
        mv = json.load(f)
    return mv['fps'], mv['images']


def sequence(base, fichier=FICHIER):
    """Étapes [(durée en s, nom)]."""
    n = sum(1 for _ in _parcours(*charger(fichier)))
    return [(PRISE, 'début du geste'), (n * DT, 'étirement'), (RETOUR, 'retour')]


def _lisse(de, vers, duree, dt, nom):
    n = max(1, round(duree / dt))
    for k in range(1, n + 1):
        u = (1 - math.cos(math.pi * k / n)) / 2         # départ et arrivée sans à-coup
        yield [de[i] + (vers[i] - de[i]) * u for i in range(17)], nom


def _parcours(fps, images, dt=DT):
    """Positions successives dans la vidéo (en images, à virgule), une par pas de dt.
    On avance au rythme de la vidéo (divisé par RALENTI), sauf là où une articulation irait plus vite
    que VITESSE_GESTE : là, on avance moins vite (le bras qui se tend d'un coup, par exemple)."""
    rapide = [max(abs(b - a) for a, b in zip(images[i], images[i + 1])) for i in range(len(images) - 1)]
    x, fin = 0.0, len(images) - 1
    while x < fin:
        pas = fps * dt / RALENTI
        # rad par image : le plus rapide des morceaux que ce pas peut traverser
        v = max(rapide[min(k, fin - 1)] for k in range(int(x), int(x + pas) + 1))
        if v > 0:
            pas = min(pas, VITESSE_GESTE * dt / v)
        x = min(x + pas, fin)
        yield x


def echantillons(base, dt=DT, fichier=FICHIER):
    """Poses successives toutes les dt secondes, puis la position de départ. La taille reste à base."""
    fps, images = charger(fichier)
    poses = [list(im) + list(base[14:]) for im in images]
    yield from _lisse(base, poses[0], PRISE, dt, 'début du geste')
    for x in _parcours(fps, images, dt):
        i = min(int(x), len(poses) - 2)
        u = x - i
        yield [poses[i][a] + (poses[i + 1][a] - poses[i][a]) * u for a in range(17)], 'étirement'
    yield from _lisse(poses[-1], base, RETOUR, dt, 'retour')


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


def brancher_sdk(domaine, interface, a_blanc, initialiser=True):
    """(publier, lire_bras, etat) branchés sur le SDK Unitree.
    initialiser=False : le programme appelant a déjà fait ChannelFactoryInitialize (suiveur_robot.py)."""
    sys.path.insert(0, '/home/unitree/unitree_sdk2_python')
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC
    if initialiser:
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
        for duree, nom in sequence(base):
            print(f'{duree:4.1f} s  {nom}')
        print(f'total {sum(d for d, _ in sequence(base)):.1f} s (+ {DUREE_RENDU:.0f} s pour rendre la main)')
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
