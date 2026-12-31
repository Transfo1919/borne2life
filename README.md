# borne2life

![De la borne d'accueil au robot vivant](docs/borne2life.png)

Feuille de route pour que le robot d'accueil Unitree G1 d'i-intérim ne fasse plus « borne d'accueil » :
qu'il ait l'air vivant, se tourne vers les gens, bouge pendant qu'il parle, puis se déplace un peu, sans jamais mettre un visiteur en danger.

Agent concerné : l'agent vocal du G1 (dépôt du robot : `g1_agent_interim`).
> **Projet en cours, pas terminé.** Le robot se tourne déjà vers les gens sur le vrai G1, mais seulement en essai,
> suspendu au harnais et lancé à la main, à part de l'agent.
>
> **Prochaine étape : l'intégrer à l'agent i-intérim**, pour que le robot se tourne vers les visiteurs pendant
> l'accueil normal, sans lancer de programme à côté.

## Prochaine étape : l'intégration à l'agent i-intérim

Aujourd'hui, le suivi tourne à côté de l'agent (`suiveur_robot.py`, lancé à la main, agent arrêté). Pour l'accueil
au quotidien, il doit devenir une partie de l'agent :

- [ ] Un module de l'agent qui tourne en tâche de fond (pas un outil appelé par l'assistant vocal), avec un réglage pour le couper.
- [ ] Un seul programme qui envoie les consignes de marche : l'agent, et plus aucun script à côté.
- [ ] Ne pas tourner pendant un geste, un appel d'assistance ou le jeu.
- [ ] Les visages lus directement par l'agent (plus besoin du relais lancé à la main).
- [ ] Rejouer l'agent complet sur le jumeau numérique, puis sur le robot suspendu, avant l'accueil réel.

## Le robot réel en vidéo

[![Le G1 se tourne vers les visiteurs (robot réel)](https://img.youtube.com/vi/l0eFOCJpaGE/hqdefault.jpg)](https://youtube.com/shorts/l0eFOCJpaGE)

*Le G1, suspendu au harnais, se tourne vers la personne qu'il voit (essai du 18 décembre 2026). Cliquer sur l'image pour voir la vidéo.*

## Dans l'accueil : barrière invisible et retour au poste (jumeau)

[![Un visiteur passe vers les bureaux, le robot le suit puis revient face à l'entrée](https://img.youtube.com/vi/eNmPpqsmYBk/hqdefault.jpg)](https://youtu.be/eNmPpqsmYBk)

*Jumeau numérique dans l'accueil de l'agence (31 décembre 2026) : un visiteur entre, passe devant le robot
et part vers les bureaux. Le robot le suit du regard jusqu'à -81°, puis revient face à l'entrée. En haut à
droite, l'image de la caméra du plafond : le rond vert est la position du robot lue sur son marqueur.
Cliquer sur l'image pour voir la vidéo.*

Pendant l'accueil, le robot est debout en mode actif. Deux règles le gardent à sa place :

- **Barrière invisible.** Une caméra au plafond lit un marqueur AprilTag collé sur le dessus de sa tête.
  S'il approche à moins de 50 cm du couloir des bureaux ou de l'escalier, s'il n'est plus vu, ou si la
  caméra se tait, il est figé : vitesse 0, il reste debout, jamais Damp. Les visiteurs n'ont pas de marqueur :
  ils ne sont jamais pris pour le robot.
- **Retour au poste.** À force de pivoter, sa marche dérive, surtout vers l'arrière. Au-delà de 35 cm de son
  poste, il y revient en marchant, sans perdre le visiteur qu'il suit, et s'arrête à moins de 12 cm.

![Chaîne : caméra du plafond, barrière, retour au poste, suivi des visages](docs/schemas/barriere_retour_poste.png)

Essais dans le jumeau :

| Essai | Résultat |
|---|---|
| Le robot marche exprès vers l'escalier à 0,3 m/s | figé à 0,46 m de la limite, arrêté à 0,32 m |
| Le robot marche exprès vers le couloir à 0,3 m/s | figé à 0,43 m de la limite, arrêté à 0,28 m |
| Caméra du plafond coupée | figé en 0,5 s, repart quand l'image revient |
| Robot écarté à 1,42 m de son poste | revient à 5 cm en 20 s, face à l'entrée (-4°) |
| Écart entre la position lue par la caméra et la vraie | 6 à 8 cm en moyenne |

La page du jumeau (vue libre à la souris, visiteurs qui entrent par la porte ou montent l'escalier, essais
de la barrière) :

![Page du jumeau dans l'accueil](docs/medias/page_jumeau_accueil.png)

**Pas encore fait :** la pièce est construite sur des dimensions estimées d'après le [plan dessiné à la main](docs/schemas/plan_accueil.png).
Rien n'est acheté ni posé, rien n'a tourné sur le vrai robot. Sur place, il faudra mesurer la pièce, poser la
caméra (elle doit voir au moins 50 cm au-delà de chaque limite et 1 m autour du poste), la calibrer avec le
marqueur posé à hauteur de tête sur 4 marques au sol, et la cadrer pour qu'elle ne voie pas le bureau.
Détails : [sim/README.md](sim/README.md).

## En simulation

| Jumeau numérique : un homme passe devant | Marche simulée : visiteur sur le côté |
|---|---|
| ![Jumeau : un homme passe devant le robot](docs/medias/jumeau_passe_devant.gif) | ![Marche simulée](docs/medias/marche_sur_le_cote.gif) |
| Le jumeau du G1 voit l'homme (silhouette orange) avec sa caméra simulée, `pivot.py` décide, et le robot se tourne en faisant des pas par l'API de marche, comme le vrai. [Vidéo complète](docs/medias/jumeau_passe_devant.mp4) | La décision de `pivot.py` pilote une marche MuJoCo avec la politique publiée par Unitree. [Toutes les vidéos](sim/videos/) |

| Étirement de l'épaule, après 5 minutes sans personne |
|---|
| ![Le G1 s'étire l'épaule](docs/medias/etirement.gif) |
| Geste tiré d'une vraie vidéo d'étirement (PromptHMR puis GMR), corrigé pour que les bras ne se touchent jamais (4 cm au plus près). Bras seulement, par `rt/arm_sdk`. Toute la chaîne : [mouvement/](mouvement/README.md). [Vidéo](sim/videos/etirement.mp4) |

| Option gardée en réserve : seul le torse tourne |
|---|
| ![Le torse tourne, les pieds restent fixes](docs/medias/buste_sur_le_cote.gif) |
| Piste de départ, mise de côté le 18 décembre : elle commande directement les moteurs de la taille, plus risqué pour l'équilibre (voir [phase 1](docs/phase1_torse.md)). |

## Où on en est (18 décembre 2026)

| Élément | État |
|---|---|
| **Se tourner vers les gens** (corps entier, par pas) | **marche sur le robot réel**, suspendu, en mode actif : il se tourne vers le visage le plus proche et s'arrête en face |
| Jumeau numérique (MuJoCo, PC de calcul) | parle au réseau comme le robot, mêmes modes (Damp, Locked Standing, Start), marche, visiteurs simulés, flux vidéo en direct |
| Suivi des visages par la caméra du nez | marche (YuNet sur la Thor) ; le hub USB de la prise 2 décroche parfois au redémarrage, à fixer |
| Détection des visages | jusqu'à environ 1,4 m seulement : court pour l'accueil |
| Visage (ESP32, 3 écrans OLED) | marche ; les yeux suivent les gens |
| Haut-parleur intégré | en panne depuis le changement de carte mère (suivi à part avec Unitree) |
| Gestes des bras (`robot/gestures.py` de l'agent) | 13 gestes prêts |
| Mains Inspire | démontées |
| Détection de chute | désactivée |
| Barrière invisible et retour au poste | **jumeau seulement** (31 décembre) : caméra du plafond et marqueur à acheter, pièce à mesurer |

## Comment il se tourne vers les gens

```
caméra du nez ─► g1_visage (Thor, YuNet) ─► pont_visages.py (Thor, UDP) ─► suiveur_robot.py (Orin)
                                                                                │
                                   pivot.py : visage à plus de 8° → tourne ; à moins de 3° → s'arrête
                                                                                │
                         SetVelocity(0, 0, v) toutes les 50 ms, valable 0,5 s (même consigne que le stick)
                                                                                │
                                         contrôleur Unitree : il fait les pas et garde l'équilibre
```

Quand plus personne n'est vu pendant 5 s, il revient face à l'entrée : la direction du robot au lancement
du suiveur sert de référence (le placer face à l'entrée avant de lancer, `--sans-retour` pour l'enlever).

Aucun moteur n'est commandé directement : l'équilibre reste au contrôleur Unitree.
Sécurités du suiveur : consigne à 0 sans nouvelles de la Thor, pas de rotation si quelqu'un
est à moins de 0,8 m (et pas de reprise avant 1 m), arrêt si le bassin penche de plus de 10° ou si le robot sort du mode actif,
refus si `main.py` tourne, Ctrl+C ramène la consigne à 0. La télécommande reprend la main à tout moment.

## Documents

| Document | Contenu |
|---|---|
| [docs/phase2_pivot.md](docs/phase2_pivot.md) | se tourner en marchant (prioritaire) |
| [docs/phase1_torse.md](docs/phase1_torse.md) | tourner seulement le torse (en réserve) |
| [protocoles/](protocoles/README.md) | protocoles d'essais, règles de sécurité, fiche d'essai, résultats |
| [sim/](sim/README.md) | simulations MuJoCo, jumeau numérique, tests |
| [robot/](robot/) | outils qui tournent sur le robot : essais, relais, suiveur, étirement |
| [mouvement/](mouvement/README.md) | d'une vidéo au geste du robot : PromptHMR, GMR (.pkl), correction des contacts |

## Lancer

**Sur le robot** (Orin, dossier `~/borne2life_essais`), robot suspendu, mode actif (Damp → Locked Standing → Start),
`main.py` arrêté, télécommande en main. Utiliser `/usr/bin/python3` (le Python de conda n'a pas le SDK).

```bash
# sur la Thor : relais des visages (lecture seule)
docker run --rm --name borne2life_pont --network host --ipc host --user 1000:1000 \
  -v ~/borne2life_pont:/pont g1_ros_cameras python3 -u /pont/pont_visages.py

# sur l'Orin
/usr/bin/python3 suiveur_robot.py --a-blanc               # n'envoie rien, affiche ce qu'il ferait
/usr/bin/python3 suiveur_robot.py --confirme-suspendu     # le robot se tourne vers les gens
/usr/bin/python3 etirement.py --a-blanc                   # l'étirement seul : affiche la séquence
/usr/bin/python3 essai_pivot.py --angle 15 --vitesse 0.15 --confirme-suspendu   # pivot commandé à la main (P2-1)
```

**Sur le jumeau** (PC de calcul, dossier `~/borne2life_jumeau`) : voir [sim/README.md](sim/README.md).

## Le principe

1. **Vivant avant mobile.** L'effet « borne » vient d'un robot figé, pas d'un robot qui ne marche pas.
2. **Chaque niveau ajoute un risque.** On ne passe au niveau suivant que quand le précédent tient une journée entière sans intervention.
3. **Le G1 pèse environ 35 kg.** Tout déplacement se fait lentement, dans une zone marquée, avec une personne de l'équipe qui a la télécommande en main.
4. **Simulation d'abord.** Chaque outil est rejoué sur le jumeau numérique avant le robot.

## Phase 0 : un socle fiable

- [x] Caméra du nez rebranchée ; le suivi des visages repart.
- [ ] Fixer le hub USB de la prise 2 de la Thor (il décroche au redémarrage).
- [ ] Une journée complète d'accueil sans redémarrage ni intervention.

## Phase 2 (prioritaire) : il se tourne vers les gens en marchant

Ordre retenu le 18 décembre : on fait tourner **tout le robot** par l'API de marche Unitree, avant (et peut-être à la place de) la phase 1.

- [x] Jumeau numérique qui répond à l'API de marche, avec visiteurs simulés.
- [x] Outil de pivot commandé à la main ([P2-1](protocoles/P2-1_pivot_a_la_main.md)), répété sur le jumeau.
- [x] Suivi en direct sur le robot réel, suspendu : validé à blanc puis en vrai.
- [x] Seuil de distance à deux niveaux (s'arrêter sous 0,8 m, repartir au-delà de 1 m) : évite les à-coups. Testé en simulation, pas encore sur le robot.
- [x] Retour face à l'entrée après 5 s sans personne (direction prise au lancement du suiveur). Testé en simulation, pas encore sur le robot.
- [x] Étirement de l'épaule après 5 min sans personne (`--etirement-apres`), interrompu si quelqu'un arrive. Testé en simulation (pose seule), pas encore sur le jumeau ni le robot.
- [ ] Voir plus loin que 1,4 m (réglage de la détection, avec le responsable de `g1_visage`).
- [ ] P2-1 complet sur le robot (dérive au sol, coupure du programme en pleine rotation).
- [ ] Libre, dans une zone marquée ([P2-3](protocoles/P2-3_pivot_libre_zone_marquee.md)), puis une semaine d'accueil ([P2-4](protocoles/P2-4_semaine_accueil.md)).

**Terminé quand :** une semaine de pivots sans perte d'équilibre ni dérive de position.

## Phase 1 (en réserve) : seul le torse tourne

Tourner la taille par `rt/arm_sdk`, pieds fixes. Simulé et répété sur le jumeau ([P1-1](protocoles/P1-1_taille_a_la_main.md)),
mais pas essayé sur le robot : on commande alors directement les moteurs, et une taille relâchée a déjà fait perdre
l'équilibre au robot. Pourrait servir plus tard à affiner le regard (±10 à 15°) une fois le corps tourné.

## Phase 3 : quelques pas encadrés (risque réel)

Seulement pour des démonstrations, jamais en libre service.

- [ ] Détecter les gens et les obstacles devant lui avant de bouger.
- [ ] Avancer d'un ou deux pas pour accueillir, puis revenir à sa place, très lentement.
- [ ] Zone marquée au sol, une personne de l'équipe à la télécommande.
- [ ] Réactiver la détection de chute.

**Terminé quand :** dix démonstrations encadrées sans incident.

## Règles qui ne changent pas

- `main.py` est toujours lancé à la main ; pas de démarrage automatique.
- Tant que l'intégration n'est pas validée, le suivi ne tourne jamais en même temps que l'agent.
- Pas d'appel aux services Unitree non documentés.
- Aucun essai sur le robot sans harnais tant que P2-1 n'est pas validé.
- Toute nouvelle fonction de mouvement a un réglage pour la couper.

## Décisions à prendre avec la direction

- La rotation du corps entier suffit-elle pour l'accueil au quotidien ?
- Qui est la personne responsable de la télécommande pendant les essais et les démonstrations ?
- Où marquer la zone du robot dans l'agence ?
