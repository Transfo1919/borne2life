# Phase 1 : le torse se tourne vers le visiteur

Fiche technique. Les essais sont décrits dans [protocoles/](../protocoles/README.md).

## Ce que fait le robot

Le robot est debout, les pieds ne bougent jamais. Il tourne seulement la taille (articulation `waist_yaw`).

| Situation | Réaction |
|---|---|
| Personne dans le champ de la caméra | rien |
| Un visage à plus de 8° du centre de l'image | le torse tourne vers lui |
| Le visage est à moins de 3° du centre | le torse s'arrête |
| Le torse atteint 45° | il reste en butée (état « en butée ») |
| Plus personne pendant 3 s | le torse revient lentement face à l'entrée |
| Plusieurs visages | il se tourne vers le plus proche (le plus grand visage) |

Les deux seuils (8° pour partir, 3° pour s'arrêter) évitent le va-et-vient quand un visiteur se tient
juste à la limite.

**Limite connue :** torse à 45° + demi-champ de la caméra 40° = 85°. Un visiteur au-delà est perdu,
le torse revient face à l'entrée. C'est ce que règle la phase 2.

## Réglages (simulation : `ReglagesBuste` dans `sim/pivot.py`)

| Réglage | Valeur | Pourquoi |
|---|---|---|
| `zone_morte` | 8° | ne pas bouger pour un visiteur déjà presque en face |
| `arret` | 3° | finir bien en face, pas de va-et-vient |
| `limite` | 45° | butée prudente ; l'articulation va bien plus loin, l'équilibre est le vrai critère |
| `vitesse` | 0,5 rad/s | lent et lisible ; à confirmer par l'essai P1-1 |
| `retour_apres` | 3 s | ne pas revenir dès qu'un visage disparaît une fraction de seconde |

## Chemin de commande sur le robot

La taille se commande par le canal DDS `rt/arm_sdk`, déjà utilisé par l'agent dans `robot/arm_sdk.py` :

- articulation 12 = `WaistYaw` (13 = roulis, 14 = tangage, non utilisées ici) ;
- `motor_cmd[29].q` = poids de mélange avec le contrôleur Unitree (`weight`, 0 à 1) ;
- gains de l'exemple officiel Unitree : `kp = 60`, `kd = 1,5`, 50 Hz.

### Ce que l'historique du dépôt du robot nous apprend

- Depuis juillet 2026, l'agent **ne touche jamais à la taille** : `_ARMS_ONLY` exclut les articulations 12 à 14,
  commentaire « réservée au contrôleur d'équilibre ».
- Une version précédente mettait `kp = 0` sur les articulations non utilisées : la taille devenait molle et le
  robot **perdait l'équilibre**. Depuis, toutes les articulations sont tenues à `kp` plein tant que `arm_sdk` est actif.
- Le mode « Regular » (FSM 501, taille 3 axes) est marqué ⚠️ dans le tableau de bord.

Conséquence : tourner la taille, c'est prendre une articulation que le contrôleur d'équilibre utilise
peut-être. C'est le point n° 1 à vérifier (essai P1-1, robot debout et suspendu).

## Intégration prévue dans l'agent (pas encore écrite)

- Un module `robot/buste.py` qui reprend la décision de `Buste` (simulation) et lit les visages du suivi existant.
- Un réglage `BUSTE_ACTIF = False` par défaut dans `config.py`. Rien ne bouge tant qu'il n'est pas activé.
- Un seul programme écrit dans `rt/arm_sdk` à la fois. Pendant un geste des bras ou le jeu, le torse se fige
  à sa position (ou revient à 0 avant le geste ; à trancher pendant P1-3).
- Toujours revenir à 0° **avant** de rendre la main au contrôleur Unitree (rampe de `weight` 1 vers 0).
- Pas de rotation pendant un appel d'assistance.

## Questions ouvertes (réponses attendues des essais)

1. Dans le mode utilisé à l'accueil, le contrôleur Unitree se sert-il de la taille pour l'équilibre ? (P1-1)
2. Jusqu'à quel angle et quelle vitesse le robot reste-t-il stable sans que les pieds bougent ? (P1-1)
3. Que se passe-t-il si notre programme s'arrête net pendant une rotation ? (P1-1, étape coupure)
4. Le suivi des visages est-il assez stable pour ne pas faire trembler le torse ? (P1-2)
5. Comment partager `arm_sdk` entre le torse et les gestes ? (P1-3)
