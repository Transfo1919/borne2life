# P1-1 : la taille commandée à la main

**Configuration :** debout et suspendu, **mode actif (FSM 500)**. **Durée :** environ 1 h.
**Prérequis :** répétition complète sur le jumeau numérique sans anomalie (voir plus bas).

## Objectif

Savoir si on peut tourner la taille du robot debout sans déséquilibrer le robot, et jusqu'où.
C'est l'essai le plus important de la phase 1 : l'agent s'interdit aujourd'hui de toucher à la taille,
parce qu'une taille relâchée a déjà fait perdre l'équilibre au robot (voir [phase1_torse.md](../docs/phase1_torse.md)).

## Outil

[`robot/essai_taille.py`](../robot/essai_taille.py) (pas l'agent, `main.py` reste arrêté ; le script refuse de
bouger s'il tourne, sans `--confirme-suspendu`, ou si le robot n'est pas en mode actif ; il s'arrête si le
robot sort du mode actif pendant l'essai). Correspondance avec les étapes ci-dessous :

| Étape | Commande |
|---|---|
| 0 | `python3 essai_taille.py --sans-mouvement --confirme-suspendu` |
| 1 à 5 | `python3 essai_taille.py --angle 5 --vitesse 0.2 --confirme-suspendu` (puis 10, 20, 30, 45) |
| 6, 7 | `--angle 20 --vitesse 0.5`, puis `--angle 45 --vitesse 0.5` |
| 8 | `--angle 45 --vitesse 0.5 --allers-retours 10` |
| 9 | lancer `--angle 10 --tenir 30`, puis depuis un autre terminal `pkill -9 -f essai_taille.py` pendant la tenue |

Avant chaque lancement : `--plan` affiche le déroulé sans rien envoyer. Tests sans robot : `python robot/test_essai_taille.py`.

Ce que fait le script :

- commande **seulement** l'articulation 12 (`WaistYaw`) par `rt/arm_sdk`, toutes les autres articulations
  tenues à leur position mesurée au départ, `kp` plein ;
- monte le poids `weight` de 0 à 1 en 1 s au début, le redescend de 1 à 0 en 1 s à la fin, **toujours à 0°** ;
- va à un angle donné à une vitesse donnée, tient, revient ;
- enregistre à 50 Hz dans un CSV : angle de taille demandé et mesuré, roulis / tangage / lacet de la centrale
  inertielle, température du moteur de taille ;
- s'arrête proprement sur Ctrl+C (retour à 0° puis rampe de `weight`).

Le script est relu par une deuxième personne avant le premier essai.

## Répétition sur le jumeau (avant le robot)

Toutes les étapes ci-dessous sont d'abord jouées sur le jumeau numérique ([sim/jumeau.py](../sim/jumeau.py),
PC de calcul, flux vidéo en direct), avec `--jumeau` au lieu de `--confirme-suspendu`. Le jumeau suit les mêmes
modes que le robot (Damp, Locked Standing, Start) mais **ne simule pas l'équilibre** : il valide le programme
(articulation, sens, rampes, arrêts, journal, coupure), pas la tenue du robot.

## Mise en mode actif

Robot suspendu, télécommande en main : Damp → Locked Standing (FSM 4) → Start (FSM 500).
Le script vérifie lui-même le mode avant de partir.

**À savoir :** si quelqu'un repasse en Damp pendant un essai, le robot s'affaisse dans le harnais et la taille
**reste là où elle était** (le retour à 0° du script ne peut rien faire en Damp). Remettre la taille à la main
ou repasser en mode actif avant de relancer. Vu sur le jumeau : taille restée à 31°.

## Étapes

Pour chaque palier : aller, tenir 5 s, revenir à 0°, attendre 5 s. Gauche puis droite.
Ne passer au palier suivant que si le précédent est OK des deux côtés.

| N° | Étape | Attendu |
|---|---|---|
| 0 | Robot debout, suspendu, en mode actif (FSM 500), `main.py` arrêté. Lancer le script sans mouvement (rampe `weight` 0 → 1 → 0 à 0°). | aucun mouvement visible, aucun bruit |
| 1 | 5° à 0,2 rad/s | pieds immobiles, harnais détendu |
| 2 | 10° à 0,2 rad/s | idem |
| 3 | 20° à 0,2 rad/s | idem |
| 4 | 30° à 0,2 rad/s | idem |
| 5 | 45° à 0,2 rad/s | idem (butée prévue de la phase 1) |
| 6 | 20° à 0,5 rad/s | idem |
| 7 | 45° à 0,5 rad/s | idem (vitesse prévue de la phase 1) |
| 8 | 10 allers-retours -45° / +45° à 0,5 rad/s | pas de dérive, température stable |
| 9 | **Coupure** : à 10°, tuer le script (pas Ctrl+C, arrêt brutal du processus) | noter ce que fait la taille : reste, revient doucement, claque ? |
| 10 | Si l'étape 9 est douce : refaire à 30° | idem |

Ne pas faire l'étape 10 si l'étape 9 a produit un à-coup.

## Mesures à relever

- Angle maximal où les pieds restent immobiles et le harnais détendu.
- Inclinaison maximale du bassin (roulis, tangage) à chaque palier.
- Écart entre l'angle demandé et l'angle mesuré.
- Température du moteur de taille avant / après l'étape 8.
- Comportement à la coupure (étape 9).

## Critères de réussite

- Paliers 1 à 7 OK, pieds immobiles, harnais jamais tendu.
- Inclinaison du bassin sous 3° à 45° / 0,5 rad/s (seuil à confirmer après les premières mesures).
- Aucune alerte température.
- Coupure (étape 9) sans à-coup dangereux ; sinon, le module de l'agent devra prévoir une sécurité
  (par exemple un processus de surveillance qui ramène la taille à 0°).

## Si ça ne passe pas

- Ça décroche à un palier : la butée de la phase 1 devient le palier précédent, refaire les paliers en dessous.
- Ça décroche dès 5° : la taille n'est pas utilisable dans ce mode. Refaire P1-1 dans un autre mode
  (Regular, FSM 501, taille 3 axes), seulement après accord de l'équipe.
