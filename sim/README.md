# Simulation : le robot se tourne vers le visiteur

Tout se passe sur le PC, rien ne tourne sur le robot.

**Règle :** le robot voit quelqu'un dans son champ de vision, il se tourne vers lui.

- **Phase 1 : le torse seul**, pieds fixes (`Buste` dans `pivot.py`, vidéos `buste_*.mp4`).
- **Phase 2 : il tourne en marchant** (`Pivot` dans `pivot.py`, vidéos `*.mp4` et `marche_*.mp4`).

| Fichier | Rôle |
|---|---|
| `pivot.py` | Les décisions : `Buste` (phase 1, angle du torse) et `Pivot` (phase 2, vitesse de rotation). Sans accès au robot. |
| `monde.py` | Le robot face à l'entrée et des visiteurs qui suivent un trajet. 6 scénarios. |
| `test_pivot.py` | 13 tests : 7 pour le torse, 6 pour le pivot. |
| `simulation.py` | Une vidéo MuJoCo par scénario avec le modèle G1, plus une vue de dessus. |

```
python sim/test_pivot.py
python sim/simulation.py tous --phase 1    # -> sim/videos/buste_*.mp4 (torse)
python sim/simulation.py tous              # -> sim/videos/*.mp4 (pivot)
```

Le modèle G1 vient du dépôt voisin `g1_controller_app` ; un autre chemin se donne avec la variable `G1_MODELE`.

## Phase 1 : le torse

La caméra est sur la tête, qui tourne avec le torse : l'angle vu est relatif au torse.

| Réglage (`ReglagesBuste`) | Valeur | Rôle |
|---|---|---|
| `zone_morte` / `arret` | 8° / 3° | part au-delà de 8°, s'arrête bien en face |
| `limite` | 45° | butée du torse de chaque côté |
| `vitesse` | 0,5 rad/s | vitesse max du torse |
| `retour_apres` | 3 s | personne en vue : retour face à l'entrée |

Torse en butée (45°) + demi-champ de la caméra (40°) : au-delà de 85° le visiteur est perdu.
C'est ce que règle la phase 2.

## Phase 2 : il tourne en marchant

Sur le vrai G1, le robot est en mode actif et la rotation est la même consigne que le stick de
rotation de la télécommande : `LocoClient.Move(0, 0, vitesse)`. Les pas et l'équilibre sont gérés
par le contrôleur de marche Unitree, comme quand on le tourne à la télécommande.

### Réglages (`Reglages`)

| Réglage | Valeur | Rôle |
|---|---|---|
| `champ_camera` | 80° | ce que voit la caméra de tête |
| `zone_morte` | 8° | visiteur assez centré : le robot ne bouge pas |
| `arret` | 3° | une fois lancé, il tourne jusqu'à être bien en face (pas de va-et-vient à la limite des 8°) |
| `vitesse` | 0,3 rad/s | rotation lente, moins qu'un stick à fond |

S'il y a plusieurs personnes, il se tourne vers la plus proche.

### Scénarios

| Scénario | Ce qu'on vérifie |
|---|---|
| `en_face` | visiteur droit devant : il ne bouge pas |
| `sur_le_cote` | visiteur à 35° : il se tourne et s'arrête face à lui |
| `tourne_autour` | le visiteur fait le tour : il le suit |
| (test) `pas_de_va_et_vient` | un seul départ en rotation, puis il reste figé |
| `passe_et_part` | un visiteur passe puis s'en va : le torse revient face à l'entrée (phase 1) |
| `derriere` | hors du champ : il ne bouge pas |
| `deux_visiteurs` | il se tourne vers le plus proche |

### Avec de vrais pas : `simulation_marche.py`

Comme le vrai robot en mode actif :

1. **Personne en vue** : debout, immobile, pieds fixes.
2. **Quelqu'un entre dans le champ** : la consigne de rotation part (montée progressive, 1 rad/s²,
   comme au stick) et la politique de marche officielle Unitree (`unitree_rl_gym`, licence BSD-3)
   fait les pas en physique MuJoCo.
3. **En face** : la consigne redescend, il finit son pas, se fige pieds à plat (double appui) et
   repose les jambes en pose debout.

Modèle G1 à 12 articulations des jambes (haut du corps rigide, bras tendus vers l'avant dans ce modèle).
Le bandeau de la vidéo indique « pieds : immobiles » ou « pieds : fait des pas ».

```
git clone https://github.com/unitreerobotics/unitree_rl_gym externe/unitree_rl_gym
python sim/simulation_marche.py tous   # -> sim/videos/marche_*.mp4
```

Résultat : debout tout du long dans les 5 scénarios, dérive de 0 à 20 cm, jambes à moins de
0,02 rad/s une fois figé.

## Limites

- Phase 1 : rendu cinématique (on impose l'angle du torse). Sur le robot, il faudra vérifier que tourner la taille à 0,5 rad/s ne perturbe pas l'équilibre.
- `simulation.py` : rendu sans pas (le robot pivote d'un bloc), pour lire facilement la décision.
- `simulation_marche.py`, phase debout : la politique ouverte ne sait que faire des pas, et
  l'équilibre debout du vrai G1 vient du contrôleur Unitree, qui n'est pas public. En simulation,
  pendant la phase debout, le bassin est donc tenu sur place. Seule la phase de rotation est en
  physique libre.
- Sur le robot, les pas sont ceux du contrôleur Unitree, pas de cette politique.
- Les visages simulés sont parfaits (angle et distance exacts). Sur le robot, il y aura du bruit et des pertes de détection.

## Jumeau numérique (jumeau.py)

Un G1 MuJoCo 29 articulations qui parle DDS comme le vrai robot (publie `rt/lowstate`, écoute `rt/arm_sdk`),
sur le domaine 1 et l'interface `lo` : il ne peut pas parler au robot. Sert à tester `robot/essai_taille.py`
(index, sens, rampes, arrêts de sécurité, journal) avant le robot.

Mêmes règles que le robot : il démarre en Damp (il ne se tient pas, il pend au harnais ou tombe avec
`--sans-harnais`), répond au service `sport` (7001 lecture du mode, 7101 changement) et aux boutons de la
page web (télécommande), accepte Damp -> Locked Standing (4) -> Start (500), et n'écoute `rt/arm_sdk`
qu'en 500/501. En mode debout le bassin est tenu : l'équilibre n'est PAS simulé.

```
MUJOCO_GL=egl python jumeau.py            # flux en direct sur http://<pc>:8765/
python ../robot/essai_taille.py --jumeau --angle 20 --vitesse 0.2
```
Options : `--penche 6 --a 20` (bassin incliné pour déclencher l'arrêt), `--coupure garde|relache`.

## Barrière invisible dans l'accueil (accueil.py, barriere.py)

Le robot ne doit jamais s'approcher du couloir des bureaux ni de l'escalier. Une caméra au plafond
lit un marqueur AprilTag (12 cm) collé sur le dessus de la tête : les passants n'en portent pas,
ils ne sont jamais pris pour le robot. Si le robot entre dans la marge de 50 cm, s'il n'est plus
vu, ou si la caméra se tait plus de 0,5 s, il est figé (vitesse 0, il reste debout, jamais Damp).
Il repart au-delà de 60 cm.

Pièce construite d'après le plan dessiné à la main (docs/schemas/plan_accueil.png), dimensions
estimées : environ 4 × 4,5 m, plafond 2,5 m. Caméra à 2,48 m, objectif grand angle (100° en vertical).

    MUJOCO_GL=egl python jumeau.py --accueil               # flux sur http://<pc>:8765/
    python suiveur_jumeau.py --barriere                    # suivi des visages + barrière
    python essai_barriere_jumeau.py --vers escalier        # le robot marche vers une limite
    python -m pytest test_barriere.py                      # 26 tests avec test_pivot.py

Avec --accueil, le volet des visiteurs change : ils entrent par la porte ou montent l'escalier
(vient au guichet, passe vers les bureaux, descend l'escalier, monte et sort, deux visiteurs, vient
tout contre le robot), sans traverser les murs ni le bureau. Les personnages (humain.py) ont bras,
jambes et visage, regardent là où ils vont, balancent bras et jambes en marchant et se tournent vers le
robot une fois arrêtés ; la personne de l'accueil est assise. Essais de la barrière : glissement lent du robot
vers l'escalier, couper ou remettre la caméra du plafond.

Résultats dans le jumeau (robot qui marche exprès à 0,3 m/s vers la limite) :

| vers     | figé à (lu par la caméra) | arrêt réel à | écart caméra moyen |
|----------|---------------------------|--------------|--------------------|
| escalier | 0,46 m                    | 0,32 m       | 6 cm               |
| couloir  | 0,43 m                    | 0,28 m       | 8 cm               |

Le robot glisse encore 15 à 20 cm après le gel (retard de l'image à 5 images/s et freinage).
Pendant l'accueil il ne marche pas, il pivote : la marge de 50 cm laisse donc de la place.

Ce que les essais ont appris :
- Une caméra placée trop près du bureau perdait le marqueur juste après la marge du couloir :
  elle doit voir au moins 50 cm au-delà de chaque limite.
- Un marqueur absent de la dernière image fige tout de suite : on ne se fie jamais à une ancienne
  position, c'est justement près des limites que le marqueur risque de sortir de l'image.

Reste à faire sur place : mesurer la pièce, poser la caméra, calibrer avec le marqueur posé à
hauteur de tête sur 4 marques au sol, et cadrer l'image pour qu'elle ne voie pas le bureau.

### Retour au poste (poste.py)

À force de pivoter, la marche du G1 dérive, surtout vers l'arrière. Avec la position lue au plafond,
le suiveur (`--barriere`) ramène le robot : au-delà de 35 cm de son poste (`accueil.POSTE`) il y
revient en marchant à 0,25 m/s sans changer d'orientation, et s'arrête à moins de 12 cm. Figé près
d'une limite, il garde le droit de faire ce pas de retour, qui l'en éloigne. Le « face à l'entrée »
utilise aussi le cap lu au plafond, qui ne dérive pas (avant : lacet mesuré depuis le lancement).

Essai dans le jumeau : écarté à 1,42 m de son poste, il revient à 5 cm en 20 s, face à l'entrée (-4°).
Limite : s'il sort du champ de la caméra, il est figé et ne peut plus revenir. La caméra doit donc
voir au moins 1 m autour du poste (dans le jumeau, seulement 0,53 m côté porte).

### Vue libre

Sur la page : glisser sur l'image pour tourner, molette pour zoomer, Maj + glisser (ou clic droit)
pour se déplacer. Boutons « Vue automatique » et « Ce que voit le robot ».
