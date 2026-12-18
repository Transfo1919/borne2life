# P2-1 : rotation en marchant, commandée à la main

**Configuration :** debout et suspendu, accroche avec **émerillon**. **Durée :** environ 1 h.
**Prérequis :** phase 1 terminée (P1-4 réussi).

## Objectif

Mesurer comment le vrai robot pivote avec `LocoClient.Move(0, 0, vitesse)`, la même consigne que le stick
de rotation : stabilité, dérive au sol, arrêt, reprise par la télécommande.

## Outil

Un script d'essai (agent arrêté) qui envoie `Move(0, 0, v)` avec une rampe de 1 rad/s², pendant un temps
donné, puis `Move(0, 0, 0)` ; journalise l'orientation mesurée à 50 Hz ; s'arrête proprement sur Ctrl+C
(consigne à 0).

## Préparation au sol

Tracer au ruban le contour des deux pieds et une flèche dans l'axe du robot. On mesure la dérive par rapport à ces repères.

## Étapes

| N° | Étape | Attendu |
|---|---|---|
| 0 | Robot debout en mode actif, consigne 0 pendant 30 s | immobile, pieds fixes |
| 1 | 15° à gauche à 0,15 rad/s, puis retour | pivote en pas, s'arrête, se fige |
| 2 | 15° à droite, puis retour | idem |
| 3 | 45° à 0,15 rad/s, aller-retour des deux côtés | idem, harnais qui suit sans s'enrouler |
| 4 | 45° à 0,3 rad/s, aller-retour des deux côtés | idem |
| 5 | 90° à 0,3 rad/s, aller-retour des deux côtés | idem |
| 6 | 10 allers-retours de 45° à 0,3 rad/s | mesurer la dérive par rapport au ruban |
| 7 | Pendant une rotation, la Sécurité touche un stick de la télécommande | la télécommande reprend la main tout de suite |
| 8 | Pendant une rotation, tuer le script | noter : le robot s'arrête-t-il ou continue-t-il sur la dernière consigne ? |

L'étape 8 est essentielle : si le robot continue de tourner après la mort du script, l'agent devra envoyer
une consigne à 0 en continu et prévoir une surveillance.

## Mesures à relever

- Dérive des pieds après l'étape 6 (cm) et écart d'orientation finale (degrés).
- Temps entre la fin de la consigne et l'immobilité complète.
- Dépassement d'angle à l'arrêt.
- Comportement aux étapes 7 et 8.

## Critères de réussite

- Aucune perte d'équilibre, harnais jamais tendu.
- Dérive sous 20 cm après 10 allers-retours (seuil à confirmer).
- Reprise immédiate par la télécommande (étape 7).
- Étape 8 comprise et une parade décidée.
