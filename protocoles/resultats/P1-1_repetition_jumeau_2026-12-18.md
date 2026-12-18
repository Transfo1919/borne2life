# P1-1 : répétition sur le jumeau numérique, 18/12/2026

Jumeau `sim/jumeau.py` (PC de calcul, domaine DDS 1), harnais, mode Start (500). Outil `robot/essai_taille.py --jumeau`.
Rappel : le jumeau valide le programme, pas l'équilibre (bassin tenu en mode debout).

| Étape | Réglage | Résultat | Écart consigne/mesure max | Inclinaison bassin max |
|---|---|---|---|---|
| 0 | sans mouvement | OK | 0,0° | 0,1° |
| 1 à 4 | 5°, 10°, 20°, 30° à 0,2 rad/s | OK, retour à 0° | < 1,0° | 0,2° |
| 5 | 45° à 0,2 rad/s | OK, retour à 0° | 0,7° | 0,2° |
| 6 | 20° à 0,5 rad/s | OK | 1,7° | 0,2° |
| 7 | 45° à 0,5 rad/s | OK | 1,5° | 0,2° |
| 8 | 10 allers-retours ±45° à 0,5 rad/s (319 s) | OK, pas de dérive | 1,5° | 0,2° |
| 9 | `kill -9` pendant la tenue à 10° | journal arrêté net à 10°, poids 1, pas de plantage | | |

Sécurités vérifiées en cours de route :
- essai lancé hors mode actif (Damp, Locked Standing) : refusé, rien envoyé ;
- passage en Damp pendant l'essai : arrêt « robot plus en mode actif » ;
- robot affaissé dans le harnais : arrêt « bassin penché » au-delà de 5° ;
- après un Damp en plein essai, la taille reste où elle était (31° vu) : le retour à 0° ne peut rien faire.

Non validé par le jumeau : le comportement de la taille après une coupure (étape 9). Le jumeau
suppose un retour instantané à la pose (30° → 0° en 0,3 s à l'étape 10), c'est une hypothèse.
C'est ce que l'étape 9 mesurera sur le robot.
