# Protocoles d'essais borne2life

![Progression des essais](progression.png)

On avance d'un essai à l'autre seulement quand le précédent est **réussi et noté**.
Un essai raté renvoie à l'essai précédent, jamais à l'essai suivant.

| Essai | Configuration | Ce qu'on vérifie |
|---|---|---|
| [P1-1](P1-1_taille_a_la_main.md) | debout et suspendu | la taille commandée à la main ne déséquilibre pas le robot |
| [P1-2](P1-2_torse_suit_les_visages.md) | debout et suspendu | le torse suit les visages comme en simulation |
| [P1-3](P1-3_torse_et_gestes.md) | debout et suspendu | torse et gestes des bras ne se disputent pas `arm_sdk` |
| [P1-4](P1-4_journee_accueil.md) | accueil réel | une journée d'ouverture sans incident |
| [P2-1](P2-1_pivot_a_la_main.md) | debout et suspendu | la rotation en marchant, commandée à la main |
| [P2-2](P2-2_pivot_suit_les_visages.md) | debout et suspendu | le pivot suit les visages comme en simulation |
| [P2-3](P2-3_pivot_libre_zone_marquee.md) | libre, zone marquée | le pivot sans harnais, avec l'équipe |
| [P2-4](P2-4_semaine_accueil.md) | accueil réel | une semaine de pivots |

Documents techniques : [phase 1](../docs/phase1_torse.md), [phase 2](../docs/phase2_pivot.md).
Fiche à remplir pour chaque essai : [fiche_essai.md](fiche_essai.md), résultats rangés dans `resultats/`.

## Règles communes à tous les essais

### Rôles (au moins 2 personnes)

| Rôle | Fait | Ne fait pas |
|---|---|---|
| **Sécurité** | télécommande en main, regarde le robot, coupe dès qu'un critère d'arrêt apparaît | ne tape rien sur le PC |
| **Opérateur** | lance les commandes, suit les étapes, remplit la fiche | ne quitte pas l'écran des yeux pendant un mouvement |
| Observateur (conseillé) | filme, note les heures, surveille les câbles | |

Le rôle Sécurité peut arrêter un essai à tout moment, sans discussion.

### Avant chaque essai (5 minutes)

- [ ] Batterie au-dessus de 50 %.
- [ ] Personne d'autre que l'équipe dans un rayon de 2 m.
- [ ] Sécurité : la combinaison de mise en amortissement (damp) de la télécommande est connue et répétée à vide.
- [ ] Câbles (haut-parleur Anker, ESP32 du visage, alimentation, réseau) : assez de mou pour la rotation prévue, rien qui accroche.
- [ ] Mode du robot noté sur la fiche (Locked Standing, Start, Regular...).
- [ ] Version du code notée (commit) pour le robot et pour borne2life.
- [ ] `main.py` : état noté (lancé ou arrêté selon l'essai). Il se lance et s'arrête **à la main** uniquement.
- [ ] Caméra qui filme le robot en entier, pieds compris.

### Suspension (« debout et suspendu »)

- Pieds à plat au sol, robot debout sur ses jambes.
- Le harnais a **un peu de mou** (2 à 5 cm) : il ne doit pas porter le robot, seulement le retenir s'il part.
  Un harnais tendu cache les problèmes d'équilibre.
- Pour la phase 2 : point d'accroche avec **émerillon**, sinon la corde s'enroule quand le robot pivote.

### Critères d'arrêt immédiat (tous les essais)

La Sécurité met le robot en amortissement ou l'opérateur coupe la commande si :

- un pied décolle ou glisse alors qu'il ne devrait pas (phase 1) ;
- le harnais se tend ;
- le robot oscille, tremble ou vibre ;
- bruit anormal (claquement, grincement) ;
- un câble se tend ;
- alerte du robot (température, erreur moteur) ;
- quelqu'un entre dans la zone.

Après un arrêt : noter l'heure, l'étape et ce qu'on a vu sur la fiche, ne pas relancer le même jour
sans avoir compris la cause.

### Toujours

- Un seul changement à la fois entre deux essais.
- On commence petit (angle, vitesse) et on monte par paliers.
- Chaque nouveau réglage a un interrupteur dans `config.py`, désactivé par défaut.
