# P1-3 : torse et gestes des bras ensemble

**Configuration :** debout et suspendu. **Durée :** environ 45 min. **Prérequis :** P1-2 réussi.

## Objectif

Les gestes des bras et la position tenue pendant le jeu passent eux aussi par `rt/arm_sdk` ou par les
actions Unitree. Deux programmes qui commandent le haut du corps en même temps se contredisent : saccades,
voire perte d'équilibre. On vérifie qu'un seul commande à la fois.

## Règle attendue (à implémenter avant l'essai)

Pendant un geste ou le jeu : le torse se fige (ou revient à 0° avant le geste, selon le choix noté sur la fiche),
puis reprend le suivi après le geste.

## Étapes

| N° | Étape | Attendu |
|---|---|---|
| 1 | Torse tourné à 30° vers un visiteur immobile, lancer le geste `saluer` | pas de saccade, la règle ci-dessus est respectée |
| 2 | Même chose avec `grande salutation`, `applaudir`, `cœur` | idem |
| 3 | Lancer un geste pendant que le torse est **en train** de tourner | le torse s'arrête d'abord, puis le geste part |
| 4 | Visiteur qui bouge pendant un geste | le torse ne bouge pas pendant le geste, reprend après |
| 5 | Lancer le jeu (position tenue des bras) | le torse ne bouge plus pendant tout le jeu |
| 6 | Fin du jeu | le torse reprend le suivi sans à-coup |
| 7 | Conversation complète avec gestes pendant la réponse | rien d'anormal sur 5 minutes |

## Critères de réussite

- Aucune saccade ni oscillation sur toutes les étapes.
- Les journaux de l'agent montrent qu'un seul programme écrit dans `rt/arm_sdk` à chaque instant.
