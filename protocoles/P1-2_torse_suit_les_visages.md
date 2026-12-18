# P1-2 : le torse suit les visages

**Configuration :** debout et suspendu. **Durée :** environ 1 h.
**Prérequis :** P1-1 réussi ; caméra de suivi des visages en marche ; module `robot/buste.py` écrit et relu,
avec `BUSTE_ACTIF = False` par défaut.

## Objectif

Vérifier que le vrai robot se comporte comme la simulation (`sim/videos/buste_*.mp4`) avec de vraies
personnes et une vraie détection, bruit compris.

## Réglages pour cet essai

Butée et vitesse issues de P1-1 (au plus 45° et 0,5 rad/s). Les noter sur la fiche.

## Étapes

Un membre de l'équipe joue le visiteur. Repères au sol à 1,5 m, 2 m et 3 m, et à 0°, ±35°, ±60°, ±120°.

| N° | Scénario | Attendu (comme la simulation) |
|---|---|---|
| 0 | `BUSTE_ACTIF = False`, agent lancé à la main | rien ne bouge |
| 1 | Activer `BUSTE_ACTIF`, personne devant le robot | rien ne bouge |
| 2 | Visiteur droit devant à 1,5 m | rien ne bouge (moins de 8°) |
| 3 | Visiteur arrive de 60° et s'arrête à 35°, 2 m | le torse tourne et s'arrête face à lui |
| 4 | Même chose de l'autre côté | idem, vers la droite |
| 5 | Visiteur fait lentement le tour, de 30° à 150° | le torse suit jusqu'à 45°, en butée, puis revient à 0 quand il le perd |
| 6 | Visiteur à 35° puis s'en va hors champ | le torse revient face à l'entrée après 3 s |
| 7 | Visiteur à 120°, derrière | rien ne bouge |
| 8 | Deux visiteurs : -20° à 3 m et 15° à 1,6 m | le torse se tourne vers le plus proche |
| 9 | Visiteur immobile à la limite (environ 8°) pendant 30 s | pas de va-et-vient |
| 10 | Photo d'un visage (affiche, téléphone) à 35° | noter : le robot se tourne-t-il ? |
| 11 | Visiteur très proche (moins d'un bras) à 30° | noter le comportement ; décider s'il faut bloquer la rotation |
| 12 | Désactiver `BUSTE_ACTIF` pendant une rotation | le torse revient à 0° puis rend la main, sans à-coup |

## Mesures à relever

- Pour chaque scénario : OK / KO et écart avec la vidéo de simulation.
- Nombre de départs de rotation non voulus (tremblement de la détection) sur 5 minutes sans visiteur.
- Temps entre l'arrivée du visiteur et le début de la rotation.

## Critères de réussite

- Scénarios 0 à 9 et 12 conformes à la simulation.
- Aucun départ non voulu sur 5 minutes sans visiteur.
- Décision notée pour les scénarios 10 et 11.
