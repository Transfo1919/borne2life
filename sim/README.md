# Simulation : le robot se tourne vers le visiteur

Tout se passe sur le PC, rien ne tourne sur le robot.

**Règle :** le robot voit quelqu'un dans son champ de vision, il se tourne vers lui.

Sur le vrai G1, le robot est en mode actif et la rotation est la même consigne que le stick de
rotation de la télécommande : `LocoClient.Move(0, 0, vitesse)`. Les pas et l'équilibre sont gérés
par le contrôleur de marche Unitree, comme quand on le tourne à la télécommande.

| Fichier | Rôle |
|---|---|
| `pivot.py` | La décision : visage vu, pas centré -> vitesse de rotation. Sans accès au robot. |
| `monde.py` | Le robot face à l'entrée et des visiteurs qui suivent un trajet. 5 scénarios. |
| `test_pivot.py` | 6 tests. |
| `simulation.py` | Une vidéo MuJoCo par scénario avec le modèle G1, plus une vue de dessus. |

```
python sim/test_pivot.py
python sim/simulation.py tous        # -> sim/videos/*.mp4
```

Le modèle G1 vient du dépôt voisin `g1_controller_app` ; un autre chemin se donne avec la variable `G1_MODELE`.

## Réglages (`pivot.py`)

| Réglage | Valeur | Rôle |
|---|---|---|
| `champ_camera` | 80° | ce que voit la caméra de tête |
| `zone_morte` | 8° | visiteur assez centré : le robot ne bouge pas |
| `arret` | 3° | une fois lancé, il tourne jusqu'à être bien en face (pas de va-et-vient à la limite des 8°) |
| `vitesse` | 0,3 rad/s | rotation lente, moins qu'un stick à fond |

S'il y a plusieurs personnes, il se tourne vers la plus proche.

## Scénarios

| Scénario | Ce qu'on vérifie |
|---|---|
| `en_face` | visiteur droit devant : il ne bouge pas |
| `sur_le_cote` | visiteur à 35° : il se tourne et s'arrête face à lui |
| `tourne_autour` | le visiteur fait le tour : il le suit |
| (test) `pas_de_va_et_vient` | un seul départ en rotation, puis il reste figé |
| `derriere` | hors du champ : il ne bouge pas |
| `deux_visiteurs` | il se tourne vers le plus proche |

## Avec de vrais pas : `simulation_marche.py`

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

- `simulation.py` : rendu sans pas (le robot pivote d'un bloc), pour lire facilement la décision.
- `simulation_marche.py`, phase debout : la politique ouverte ne sait que faire des pas, et
  l'équilibre debout du vrai G1 vient du contrôleur Unitree, qui n'est pas public. En simulation,
  pendant la phase debout, le bassin est donc tenu sur place. Seule la phase de rotation est en
  physique libre.
- Sur le robot, les pas sont ceux du contrôleur Unitree, pas de cette politique.
- Les visages simulés sont parfaits (angle et distance exacts). Sur le robot, il y aura du bruit et des pertes de détection.
