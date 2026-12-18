# P2-2 : le pivot suit les visages

**Configuration :** debout et suspendu, émerillon. **Durée :** environ 1 h.
**Prérequis :** P2-1 réussi ; module de pivot écrit et relu, `PIVOT_ACTIF = False` par défaut.

## Objectif

Vérifier que le robot se comporte comme la simulation (`sim/videos/marche_*.mp4`) avec la vraie détection.

## Étapes

Mêmes repères au sol que P1-2. Un membre de l'équipe joue le visiteur.

| N° | Scénario | Attendu (comme la simulation) |
|---|---|---|
| 0 | `PIVOT_ACTIF = False`, agent lancé à la main | rien ne bouge |
| 1 | Activer, personne devant | debout immobile, pieds fixes |
| 2 | Visiteur droit devant | rien ne bouge |
| 3 | Visiteur arrive de 60° et s'arrête à 35° | pivote en pas, se fige face à lui |
| 4 | Visiteur fait lentement le tour, de 30° à 150° | le suit, se fige quand le visiteur s'arrête |
| 5 | Visiteur derrière | rien ne bouge |
| 6 | Deux visiteurs | vers le plus proche |
| 7 | Visiteur à la limite (environ 8°) pendant 30 s | pas de va-et-vient, pas de piétinement |
| 8 | Visiteur à moins d'un bras | pas de rotation |
| 9 | Plus personne | retour face à l'entrée (si activé) |
| 10 | Rotation en cours, la Sécurité touche la télécommande | la télécommande reprend la main |
| 11 | Désactiver `PIVOT_ACTIF` pendant une rotation | arrêt doux |

Si le torse et le pivot sont combinés (voir [phase2_pivot.md](../docs/phase2_pivot.md)), refaire les
scénarios 3 et 4 en vérifiant l'enchaînement : torse d'abord, puis pivot, torse qui revient à 0.

## Critères de réussite

- Tous les scénarios conformes, aucun arrêt de sécurité.
- Aucun départ non voulu sur 5 minutes sans visiteur.
- Secteur de rotation respecté (pas au-delà de la limite fixée autour de la position de départ).
