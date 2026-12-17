# Simulation : se tourner vers le visiteur (phases 1 et 2)

Tout se passe sur le PC, rien ne tourne sur le robot.

| Fichier | Rôle |
|---|---|
| `pivot.py` | La décision, sans matériel : regard, angle de la taille, vitesse de pivot. Le même code servira sur le robot. |
| `monde.py` | Un monde simple : le robot face à l'entrée et des visiteurs qui suivent un trajet. 8 scénarios. |
| `test_pivot.py` | 10 tests sur ces scénarios. |
| `simulation.py` | Une vidéo MuJoCo par scénario avec le modèle G1, plus une vue de dessus. |

```
python sim/test_pivot.py
python sim/simulation.py tous        # -> sim/videos/*.mp4
```

Le modèle G1 vient du dépôt voisin `g1_controller_app` ; un autre chemin se donne avec la variable `G1_MODELE`.

## Comportement

1. Les yeux suivent le visiteur vu par la caméra de tête (champ de 80°).
2. La taille tourne vers lui, 25° au maximum, pieds fixes.
3. S'il reste sur le côté (plus de 25°) pendant 1,5 s, le robot pivote sur ses pieds à 0,3 rad/s,
   jamais au-delà de 45° de sa position de départ.
4. Après 20 s sans personne, il revient face à l'entrée.

Jamais de pivot si quelqu'un est à moins de 0,8 m, si la télécommande est utilisée, ou si `pivot_actif` est faux (phase 1 seule).

## Scénarios

| Scénario | Ce qu'on vérifie |
|---|---|
| `en_face` | visiteur droit devant : aucun pivot |
| `sur_le_cote` | visiteur à 38° : la taille tourne, puis le robot pivote vers lui |
| `passe_vite` | quelqu'un traverse : aucun pivot |
| `trop_pres` | visiteur à 0,6 m : aucun pivot |
| `derriere` | hors du champ de la caméra : rien ne bouge |
| `part_puis_retour` | le visiteur part : retour face à l'entrée 20 s plus tard |
| `telecommande` | télécommande active : pivot bloqué |
| `deux_visiteurs` | il regarde le plus proche |

## Limites connues

- **Rendu cinématique** : le bassin est tourné directement, sans physique ni pas. On valide la décision, pas l'équilibre.
  L'étape suivante est un pivot avec la marche simulée (politique de marche du G1 dans MuJoCo) avant tout essai réel.
- **Un visiteur hors du champ de la tête n'existe pas** : si le robot regarde quelqu'un à droite, une personne qui arrive
  à gauche n'est pas vue. Il ne « zappe » donc pas d'une personne à l'autre, mais il peut rater quelqu'un. À revoir avec
  une deuxième caméra ou la caméra du nez.
- Les visiteurs simulés sont parfaits (angle et distance exacts). Sur le robot, il faudra du bruit et des pertes de détection.
