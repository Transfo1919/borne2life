# borne2life

![De la borne d'accueil au robot vivant](docs/borne2life.png)

Feuille de route pour que le robot d'accueil Unitree G1 d'i-intérim ne fasse plus « borne d'accueil » :
qu'il ait l'air vivant, se tourne vers les gens, bouge pendant qu'il parle, puis se déplace un peu, sans jamais mettre un visiteur en danger.

Agent concerné : l'agent vocal du G1 (dépôt du robot : `g1_agent_interim`).

| Document | Contenu |
|---|---|
| [docs/phase1_torse.md](docs/phase1_torse.md) | phase 1 : le torse se tourne, chemin de commande, ce que l'historique du robot nous apprend |
| [docs/phase2_pivot.md](docs/phase2_pivot.md) | phase 2 : il tourne en marchant |
| [protocoles/](protocoles/README.md) | protocoles d'essais P1-1 à P2-4, règles de sécurité, fiche d'essai |
| [sim/](sim/README.md) | simulations MuJoCo et tests |

## Le principe

1. **Vivant avant mobile.** L'effet « borne » vient d'un robot figé, pas d'un robot qui ne marche pas.
   Un robot qui regarde, se tourne et fait des gestes ne ressemble plus à une borne, même s'il reste à sa place.
2. **Chaque niveau ajoute un risque.** On ne passe au niveau suivant que quand le précédent tient une journée entière sans intervention.
3. **Le G1 pèse environ 35 kg.** Tout déplacement se fait lentement, dans une zone marquée, avec une personne de l'équipe qui a la télécommande en main.

## Où on en est (17 décembre 2026)

| Élément | État |
|---|---|
| Visage (ESP32, 3 écrans OLED) | marche ; l'agent lui envoie le regard |
| Suivi des visages par la caméra du nez | **en panne** : la caméra n'est plus détectée en USB |
| Haut-parleur Anker PowerConf | reconnu, sortie de l'agent ; symptôme à préciser |
| Gestes des bras (`robot/gestures.py`) | 13 gestes prêts (saluer, grande salutation, applaudir, cœur, mains levées...) |
| Mains Inspire | démontées : pas de mouvement des doigts |
| Commande de marche Unitree (`LocoClient`) | utilisée seulement pour les modes (debout, assis, amorti) |
| Détection de chute | désactivée |
| Détection d'obstacle ou de personne trop proche | absente |

## Phase 0 : un socle fiable

Avant d'ajouter du mouvement, l'accueil de base doit tenir.

- [ ] Rebrancher ou remplacer la caméra du nez ; le suivi des visages repart.
- [ ] Régler le problème de l'Anker.
- [ ] Une journée complète d'accueil sans redémarrage ni intervention.

**Terminé quand :** une journée d'ouverture passe sans qu'on touche au robot.

## Phase 1 : il tourne le torse (aucun risque de chute)

Le robot reste à sa place, les pieds ne bougent pas.

- [ ] **Tourner le torse vers le visiteur** : le visage repéré par la caméra sort du centre de l'image (plus de 8°), le torse tourne vers lui jusqu'à l'avoir en face (moins de 3°). Butée à 45° de chaque côté, 0,5 rad/s au plus. Personne pendant 3 s : retour face à l'entrée. **Simulé** (`sim/`, vidéos `buste_*.mp4`, 7 tests).
- [ ] Valider sur le robot la commande de la taille (articulation `waist_yaw`) sans perturber l'équilibre.
  Protocoles [P1-1 à P1-4](protocoles/README.md). Essais **debout et suspendu** (pieds au sol, harnais avec un peu de mou), télécommande en main :
  1. taille seule, commandée à la main ;
  2. branchée sur la détection de visage ;
  3. avec les gestes des bras.
  Avant le premier essai : vérifier le mou des câbles (Anker, ESP32 du visage, alimentation).
- [ ] **Attente vivante** : quand personne n'est là, petits mouvements lents et aléatoires (léger balancement, regard qui balaie la salle, bras qui bougent un peu). Jamais deux fois le même enchaînement de suite.
- [ ] **Salut à l'arrivée** : geste `saluer` quand un nouveau visiteur s'approche, une seule fois par personne.
- [ ] **Gestes pendant qu'il parle** : de petits mouvements de bras pendant les réponses, choisis selon le ton (accueil, explication, au revoir).
- [ ] **Bouton d'arrêt** : un réglage qui coupe tous ces mouvements d'un coup (pour une visite sensible ou une panne).

**Garde-fous :**
- amplitudes et vitesses plafonnées dans `config.py` ;
- aucun geste pendant un appel d'assistance ni pendant le jeu ;
- les gestes ne doivent jamais faire dériver l'équilibre.

**Terminé quand :** des visiteurs (ou l'équipe) ne le décrivent plus comme « une borne », et une journée passe sans incident.

## Phase 2 : il tourne en marchant (risque faible)

Le robot pivote vers le visiteur en faisant des pas sur place, sans avancer. C'est ce qui lève la limite
de la phase 1 : torse en butée à 45° + demi-champ de la caméra 40°, un visiteur au-delà de 85° est perdu.

- [ ] Rotation lente avec la commande de marche Unitree (`Move(0, 0, vitesse)`, comme le stick de rotation de la télécommande) : debout immobile, il se tourne quand il voit quelqu'un, se fige une fois en face. **Simulé** avec de vrais pas (`sim/simulation_marche.py`, vidéos `marche_*.mp4`).
- [ ] Limiter la rotation à quelques dizaines de degrés de chaque côté de sa position de départ.
- [ ] Retour automatique face à l'entrée quand personne n'est là.
- [ ] Pas de rotation si quelqu'un est très proche (à moins d'un bras).
- [ ] Arrêt immédiat de toute rotation si la télécommande reprend la main.

**Terminé quand :** une semaine de pivots sans perte d'équilibre ni dérive de position.

## Phase 3 : quelques pas encadrés (risque réel)

Seulement pour des démonstrations, jamais en libre service.

- [ ] **Détecter les gens et les obstacles** devant lui avant de bouger (caméra de profondeur ou caméra frontale).
- [ ] **Avancer d'un ou deux pas pour accueillir, puis revenir à sa place**, à vitesse très lente.
- [ ] **Zone marquée au sol** : il n'en sort jamais.
- [ ] **Une personne de l'équipe** à côté, télécommande en main, pendant toute la démonstration.
- [ ] Réactiver la détection de chute.
- [ ] Valider le scénario d'abord sur un espace vide, puis avec l'équipe, puis seulement devant du public.

**Terminé quand :** dix démonstrations encadrées sans incident.

## Règles qui ne changent pas

- `main.py` est toujours lancé à la main ; pas de démarrage automatique.
- Pas d'appel aux services Unitree non documentés.
- Aucune marche en libre service à l'accueil tant que la phase 3 n'est pas validée.
- Toute nouvelle fonction de mouvement a un réglage pour la couper.

## Décisions à prendre avec la direction

- Jusqu'où aller : la phase 1 suffit-elle pour l'accueil au quotidien, et la phase 3 seulement pour les événements ?
- Qui est la personne responsable de la télécommande pendant les démonstrations ?
- Où marquer la zone du robot dans l'agence ?
