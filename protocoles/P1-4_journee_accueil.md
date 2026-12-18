# P1-4 : une journée d'accueil avec le torse

**Configuration :** accueil réel, dans la configuration habituelle du robot. **Durée :** une journée d'ouverture.
**Prérequis :** P1-1, P1-2 et P1-3 réussis ; accord de la direction.

## Objectif

Vérifier que le torse tient une journée entière avec de vrais visiteurs, sans intervention.

## Déroulé

- Le matin : liste « Avant chaque essai », `BUSTE_ACTIF` activé, agent lancé à la main.
- Une personne de l'équipe sait où est la télécommande et reste joignable toute la journée.
- L'agent journalise chaque rotation : heure, angle de départ, angle d'arrivée, état.
- Le soir : relever les journaux et les remarques de l'équipe d'accueil.

## Mesures à relever

- Nombre de rotations dans la journée.
- Nombre d'interventions humaines (et pourquoi).
- Nombre de rotations vers « personne » (fausses détections).
- Remarques des visiteurs et de l'équipe : le robot fait-il encore « borne » ?

## Critères de réussite

- Zéro intervention liée au torse.
- Aucune perte d'équilibre, aucune alerte température.
- Fausses détections assez rares pour ne pas gêner (seuil à fixer avec l'équipe).

En cas d'incident : `BUSTE_ACTIF = False`, noter, retour à P1-2.
