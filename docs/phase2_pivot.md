# Phase 2 : le robot tourne en marchant

Fiche technique. Les essais sont décrits dans [protocoles/](../protocoles/README.md).

## Ce que fait le robot

Le robot est en mode actif, debout et immobile. Quand il voit quelqu'un hors du centre de l'image,
il pivote sur place en faisant des pas, exactement comme quand on pousse le stick de rotation de la
télécommande. Une fois en face, il s'arrête et se fige.

| Situation | Réaction |
|---|---|
| Personne dans le champ | debout immobile, pieds fixes |
| Un visage à plus de 8° du centre | consigne de rotation, montée progressive |
| Le visage à moins de 3° du centre | la consigne redescend, il finit son pas et se fige |
| Plusieurs visages | vers le plus proche |

Phase 2 = phase 1 sans la limite des 85° : le robot peut suivre quelqu'un qui fait le tour.

## Réglages (simulation : `Reglages` dans `sim/pivot.py`)

| Réglage | Valeur | Pourquoi |
|---|---|---|
| `zone_morte` / `arret` | 8° / 3° | même logique que le torse |
| `vitesse` | 0,3 rad/s | lent, bien moins qu'un stick à fond |
| rampe | 1 rad/s² | la consigne monte et descend progressivement |

## Chemin de commande sur le robot

`LocoClient.Move(0, 0, vitesse)` (SDK Unitree, documenté) : même consigne que le stick de rotation.
Les pas et l'équilibre sont faits par le contrôleur de marche Unitree, pas par notre code.
Notre code ne décide que **quand** tourner et **à quelle vitesse**.

## Ce que la simulation a montré

- Robot debout tout du long dans les 5 scénarios, dérive de 0 à 20 cm (politique de marche ouverte Unitree, pas le contrôleur réel).
- Sans les deux seuils 8° / 3°, la consigne s'allumait et s'éteignait en boucle à la limite : corrigé.
- Les à-coups de consigne (0 puis 0,3 d'un coup) faisaient glisser le robot : corrigé par la rampe.

Limite : sur le vrai robot les pas viennent du contrôleur Unitree. Dérive et stabilité réelles sont à mesurer (P2-1).

## Garde-fous prévus

- Rotation limitée à un secteur autour de la position de départ (à fixer, par exemple ± 90°).
- Retour face à l'entrée quand personne n'est là.
- Pas de rotation si quelqu'un est à moins d'un bras.
- La télécommande reprend toujours la main : dès qu'on touche un stick, notre consigne s'arrête.
- Réglage `PIVOT_ACTIF = False` par défaut.

## Torse et pivot ensemble (à décider après la phase 1)

Proposition : le torse suit d'abord ; si le visiteur reste au-delà de la butée du torse plus de 2 s,
le robot pivote et le torse revient progressivement à 0. À simuler avant tout essai.

## Questions ouvertes

1. Dérive réelle au sol après 10 rotations aller-retour ? (P2-1)
2. Le harnais suit-il la rotation sans s'enrouler (émerillon) ? (P2-1)
3. Le robot reprend-il la main proprement quand on touche la télécommande ? (P2-1)
4. Comportement avec du public qui bouge autour ? (P2-3)
