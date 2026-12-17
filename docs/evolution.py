"""Dessine l'image « borne2life » : de la borne d'accueil au G1 qui marche, façon évolution de Darwin.

python docs/evolution.py   ->  docs/borne2life.svg (puis rendu PNG)
"""
import math, os

W, H, SOL = 1600, 900, 735
ARGENT, ARGENT_BORD, ARGENT_OMBRE = '#dfe3e8', '#8e98a4', '#c3c9d1'
SOMBRE, CYAN, VIOLET = '#2a2f37', '#22d3ee', '#a855f7'


def rot(x, y, a):
    r = math.radians(a)
    return x * math.cos(r) - y * math.sin(r), x * math.sin(r) + y * math.cos(r)


def membre(longueur, largeur, couleur=ARGENT, bord=ARGENT_BORD):
    """Segment dessiné vers le bas depuis l'articulation (0,0)."""
    return (f'<rect x="{-largeur/2}" y="0" width="{largeur}" height="{longueur}" rx="{largeur/2}" '
            f'fill="{couleur}" stroke="{bord}" stroke-width="2.5"/>')


def disque(r, x=0, y=0):
    return (f'<circle cx="{x}" cy="{y}" r="{r}" fill="{ARGENT_OMBRE}" stroke="{ARGENT_BORD}" stroke-width="2.5"/>'
            f'<circle cx="{x}" cy="{y}" r="{r*0.45}" fill="{SOMBRE}"/>')


CUISSE, TIBIA, BRAS, AVANT_BRAS = 112, 112, 88, 84


def jambe(a_cuisse, a_genou, a_pied=0):
    pied = (f'<g transform="translate(0,{TIBIA}) rotate({a_pied})">'
            f'<rect x="-16" y="-4" width="58" height="16" rx="7" fill="{SOMBRE}"/></g>')
    tibia = f'<g transform="translate(0,{CUISSE}) rotate({a_genou})">{membre(TIBIA, 26)}{pied}</g>'
    return f'<g transform="rotate({a_cuisse})">{membre(CUISSE, 32)}{tibia}{disque(15, 0, CUISSE)}</g>'


def hauteur_hanche(a_cuisse, a_genou):
    """Distance verticale hanche -> semelle pour une jambe."""
    x1, y1 = rot(0, CUISSE, a_cuisse)
    x2, y2 = rot(0, TIBIA, a_cuisse + a_genou)
    return y1 + y2 + 12


def bras(a_epaule, a_coude):
    main = f'<circle cx="0" cy="{AVANT_BRAS+6}" r="11" fill="{SOMBRE}"/>'
    avant = f'<g transform="translate(0,{BRAS}) rotate({a_coude})">{membre(AVANT_BRAS, 22)}{main}</g>'
    return f'<g transform="rotate({a_epaule})">{membre(BRAS, 26)}{avant}{disque(10, 0, BRAS)}</g>'


def tete(x, y):
    """Tête du G1 vue de profil, regard vers la droite, avec l'anneau cyan et l'œil OLED."""
    return (f'<g transform="translate({x},{y})">'
            f'<rect x="-6" y="62" width="14" height="18" fill="{SOMBRE}"/>'
            f'<rect x="-36" y="0" width="72" height="72" rx="30" fill="{SOMBRE}"/>'
            f'<path d="M 22 8 Q 40 36 22 66" fill="none" stroke="{CYAN}" stroke-width="5" stroke-linecap="round"/>'
            f'<rect x="20" y="26" width="12" height="9" rx="2" fill="#fff"/>'
            f'<rect x="20" y="46" width="11" height="5" rx="2" fill="{VIOLET}"/>'
            f'</g>')


def buste(x, y, bras_loin, bras_pres):
    """Torse (haut en y), bras du fond derrière, bras de devant devant."""
    epaule = (x + 4, y + 28)
    return (f'<g transform="translate({epaule[0]},{epaule[1]})">{bras(*bras_loin)}</g>'
            f'<path d="M {x-44} {y+20} Q {x-48} {y} {x-20} {y} L {x+24} {y} Q {x+50} {y} {x+48} {y+26} '
            f'L {x+40} {y+140} Q {x+38} {y+152} {x+24} {y+152} L {x-30} {y+152} Q {x-44} {y+152} {x-44} {y+138} Z" '
            f'fill="{ARGENT}" stroke="{ARGENT_BORD}" stroke-width="2.5"/>'
            f'<path d="M {x+30} {y+60} l 12 0 l -6 10 z" fill="{SOMBRE}"/>'
            f'{tete(x + 2, y - 76)}'
            f'<g transform="translate({epaule[0]},{epaule[1]})">{bras(*bras_pres)}{disque(20)}</g>')


def robot(x, jambe_loin, jambe_pres, bras_loin, bras_pres):
    """G1 complet. La hanche est placée pour que le pied le plus bas touche le sol."""
    hh = max(hauteur_hanche(*jambe_loin[:2]), hauteur_hanche(*jambe_pres[:2]))
    hy = SOL - hh
    bassin = f'<rect x="{x-34}" y="{hy-26}" width="66" height="38" rx="14" fill="{SOMBRE}"/>'
    return (f'<ellipse cx="{x+8}" cy="{SOL+6}" rx="80" ry="9" fill="#000" opacity=".10"/>'
            f'<g transform="translate({x},{hy})">{jambe(*jambe_loin)}</g>'
            f'{bassin}'
            f'{buste(x, hy - 176, bras_loin, bras_pres)}'
            f'<g transform="translate({x},{hy})">{jambe(*jambe_pres)}{disque(17)}</g>')


def borne(x):
    """Borne d'accueil classique : socle, colonne, écran incliné. Éteinte, figée."""
    return (f'<ellipse cx="{x}" cy="{SOL+6}" rx="80" ry="9" fill="#000" opacity=".10"/>'
            f'<rect x="{x-62}" y="{SOL-16}" width="124" height="18" rx="6" fill="{SOMBRE}"/>'
            f'<rect x="{x-26}" y="{SOL-330}" width="52" height="316" rx="8" fill="{ARGENT}" stroke="{ARGENT_BORD}" stroke-width="2.5"/>'
            f'<rect x="{x-12}" y="{SOL-200}" width="24" height="8" rx="3" fill="{ARGENT_OMBRE}"/>'
            f'<g transform="translate({x},{SOL-338}) rotate(-18)">'
            f'<rect x="-70" y="-110" width="140" height="120" rx="10" fill="{ARGENT}" stroke="{ARGENT_BORD}" stroke-width="2.5"/>'
            f'<rect x="-58" y="-98" width="116" height="96" rx="5" fill="#3b4250"/>'
            f'<text x="0" y="-44" text-anchor="middle" font-size="15" fill="#8e98a4" font-family="Segoe UI, Arial">Bienvenue</text>'
            f'</g>')


def borne_robot(x):
    """Étape intermédiaire : le buste du G1 posé sur la colonne de la borne. Il salue, mais ne bouge pas."""
    haut = SOL - 330
    return (f'<ellipse cx="{x}" cy="{SOL+6}" rx="80" ry="9" fill="#000" opacity=".10"/>'
            f'<rect x="{x-62}" y="{SOL-16}" width="124" height="18" rx="6" fill="{SOMBRE}"/>'
            f'<rect x="{x-26}" y="{haut+140}" width="52" height="{SOL-16-haut-140}" rx="8" fill="{ARGENT}" stroke="{ARGENT_BORD}" stroke-width="2.5"/>'
            f'{buste(x, haut - 10, (-50, -60), (-150, -40))}')


ETAPES = [
    (230, borne, 'Borne d\'accueil', 'figée'),
    (560, borne_robot, 'Phase 1', 'vivant sur place'),
    (890, lambda x: robot(x, (6, 0), (-4, 2), (10, -15), (-30, -80)), 'Phase 2', 'se tourne vers vous'),
    (1250, lambda x: robot(x, (24, 18, -20), (-26, 14), (-26, -30), (-140, -35)), 'Phase 3', 'quelques pas'),
]

parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" font-family="Segoe UI, Arial, sans-serif">',
         '<defs><linearGradient id="fond" x1="0" y1="0" x2="0" y2="1">'
         '<stop offset="0" stop-color="#f7f9fc"/><stop offset="1" stop-color="#e4e9f1"/></linearGradient>'
         f'<linearGradient id="fleche" gradientUnits="userSpaceOnUse" x1="120" y1="0" x2="{W-150}" y2="0"><stop offset="0" stop-color="#94a3b8" stop-opacity=".2"/>'
         f'<stop offset="1" stop-color="{CYAN}"/></linearGradient></defs>',
         f'<rect width="{W}" height="{H}" fill="url(#fond)"/>',
         f'<text x="{W/2}" y="118" text-anchor="middle" font-size="84" font-weight="800" fill="#1f2937" letter-spacing="6">'
         f'BORNE<tspan fill="{CYAN}">2</tspan>LIFE</text>',
         f'<text x="{W/2}" y="168" text-anchor="middle" font-size="28" fill="#6b7280">De la borne d\'accueil au robot vivant</text>',
         f'<line x1="80" y1="{SOL+2}" x2="{W-80}" y2="{SOL+2}" stroke="#cbd2dc" stroke-width="3"/>',
         f'<path d="M 120 {SOL+122} L {W-150} {SOL+122}" stroke="url(#fleche)" stroke-width="5" stroke-linecap="round"/>',
         f'<path d="M {W-150} {SOL+108} L {W-122} {SOL+122} L {W-150} {SOL+136} Z" fill="{CYAN}"/>']
for x, dessin, titre, sous in ETAPES:
    parts.append(dessin(x))
    parts.append(f'<text x="{x}" y="{SOL+52}" text-anchor="middle" font-size="24" font-weight="700" fill="#1f2937">{titre}</text>'
                 f'<text x="{x}" y="{SOL+80}" text-anchor="middle" font-size="20" fill="#6b7280">{sous}</text>')
parts.append('</svg>')

ici = os.path.dirname(os.path.abspath(__file__))
open(os.path.join(ici, 'borne2life.svg'), 'w', encoding='utf-8').write(''.join(parts))
print('ok docs/borne2life.svg')
