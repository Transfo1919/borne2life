# P2-1 : rotation en marchant, commandée à la main

**Configuration :** debout et suspendu, accroche avec **émerillon**. **Durée :** environ 1 h.
**Mode :** actif (FSM 500). **Prérequis :** répétition complète sur le jumeau numérique sans anomalie.

## Objectif

Mesurer comment le vrai robot pivote avec `LocoClient.Move(0, 0, vitesse)`, la même consigne que le stick
de rotation : stabilité, dérive au sol, arrêt, reprise par la télécommande.

## Outil

[`robot/essai_pivot.py`](../robot/essai_pivot.py), agent arrêté. Il envoie la consigne du stick de rotation
(`SetVelocity(0, 0, v)`, API 7105) toutes les 50 ms avec une validité de 0,5 s, rampe de 1 rad/s², freine sur
l'orientation mesurée pour s'arrêter sur l'angle visé, journalise à 20 Hz, s'arrête proprement sur Ctrl+C
(consigne ramenée à 0). Il ne touche à aucun moteur : c'est le contrôleur Unitree qui fait les pas.
Il refuse sans `--confirme-suspendu`, si `main.py` tourne, ou hors mode actif, et s'arrête si le robot en sort,
si le bassin penche de plus de 10°, ou si le robot ne tourne pas alors qu'il est commandé.

| Étape | Commande |
|---|---|
| 0 | `python3 essai_pivot.py --immobile 30 --confirme-suspendu` |
| 1, 2 | `--angle 15 --vitesse 0.15 --cote gauche` puis `--cote droite` |
| 3 | `--angle 45 --vitesse 0.15` |
| 4 | `--angle 45 --vitesse 0.3` |
| 5 | `--angle 90 --vitesse 0.3` |
| 6 | `--angle 45 --vitesse 0.3 --allers-retours 10` |
| 8 | lancer `--angle 90 --vitesse 0.3 --cote gauche`, puis `pkill -9 -f essai_pivot.py` en pleine rotation |

Répétition sur le jumeau : mêmes commandes avec `--jumeau` à la place de `--confirme-suspendu`.
Sur le jumeau (18/12), 45° à 0,3 rad/s : arrêt à 1 ou 2° de la cible, bassin jusqu'à 6° de roulis pendant les pas,
et environ 3° de rotation en plus après la dernière consigne, le temps de finir le pas.
Le jumeau marche avec la politique publiée par Unitree, pas avec le vrai contrôleur : ces chiffres sont à recaler.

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
