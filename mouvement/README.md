# D'une vidéo au geste du robot : l'étirement de l'épaule

Le G1 s'étire après 5 minutes sans personne. Le geste n'est pas dessiné à la main : il vient d'une
vraie vidéo d'étirement, transformée en mouvement du G1, puis corrigé pour que les bras ne se
touchent jamais.

```
vidéo (extrait)  ──A1──>  .mp4 à 30 images/s
                 ──A2──>  pose humaine image par image   (PromptHMR)
                 ──A2.5─> même chose au format GVHMR, corps redressé
                 ──A3──>  mouvement du G1, .pkl          (GMR)
                 ──────>  correction des contacts, .json (corriger_contacts.py)
                 ──────>  le robot le joue par rt/arm_sdk (robot/etirement.py)
```

## Le geste

Extrait de 0:40 à 1:03 de la vidéo « Douleurs d'épaules ? 2 exercices bénéfiques pour vous
soulager ! » : https://www.youtube.com/shorts/hko8xDqfI5k (vidéo d'un tiers, elle n'est pas dans ce
dépôt).

1. La main gauche se pose sur l'épaule droite.
2. Le bras droit, tendu, passe à l'horizontale devant la poitrine.
3. L'avant-bras gauche le pousse vers la gauche, plusieurs fois.
4. Les bras redescendent.

## 1. Vidéo vers .pkl (PC de calcul)

Sur le PC de calcul (Ubuntu, carte graphique), où PromptHMR et GMR sont installés :

```bash
./video_vers_pkl.sh etirement_epaule "https://www.youtube.com/shorts/hko8xDqfI5k" 40 63
```

Environ 10 minutes. Le script enchaîne les étapes A1 à A3 de l'outil de la chaîne vidéo vers G1
(`~/g1_pipeline_app`), sans son interface web :

| Étape | Outil (env conda) | Sortie |
|---|---|---|
| A1 préparation | `prepare_video.py` (yt-dlp, ffmpeg) | `~/PromptHMR/data/<nom>/<nom>.mp4`, 30 images/s |
| A2 pose humaine | PromptHMR (`phmr`) | `~/PromptHMR/results/<nom>/results.pkl` |
| A2.5 conversion | `shim_prompthmr_to_gvhmr.py` (`phmr`) | `results/<nom>/<nom>_gvhmr.pt` |
| A3 retarget G1 | GMR (`gvhmr`) | `~/GMR/results/<nom>_g1_motion.pkl` et une vidéo de contrôle dans `~/GMR/videos/` |

Le .pkl obtenu est rangé ici : [etirement_epaule_g1_motion.pkl](etirement_epaule_g1_motion.pkl).
C'est un dictionnaire Python :

| Clé | Contenu |
|---|---|
| `fps` | 30 |
| `root_pos` | (N, 3) position du bassin, en m |
| `root_rot` | (N, 4) orientation du bassin, quaternion x, y, z, w |
| `dof_pos` | (N, 29) angles en rad, dans l'ordre du modèle `g1_29dof` : jambes 0 à 11, taille 12 à 14, bras gauche 15 à 21, bras droit 22 à 28 |

Ici N = 689 images, soit 23 s.

## 2. Correction des contacts

GMR recopie l'humain, et l'humain plaque un bras contre l'autre pour pousser. Joué tel quel sur
le G1, les bras se rentrent dedans de 6 cm pendant presque tout l'étirement. Le script corrige
chaque image :

```bash
python corriger_contacts.py etirement_epaule_g1_motion.pkl ../robot/etirement_epaule.json
```

- **Seuls les bras sont gardés.** La taille reste à sa position mesurée et les jambes ne servent
  pas : l'équilibre reste au contrôleur Unitree.
- **Retouche.** Pour chaque image, le script cherche la plus petite retouche des épaules et des
  coudes qui garde au moins 3 cm entre les deux bras, et entre les avant-bras et le torse. Les
  images sont prises dans l'ordre et chacune part de la retouche de la précédente. Sinon la
  solution saute d'un côté à l'autre et le geste tremble.
- **Lissage et contrôle.** Les retouches sont lissées dans le temps, puis tout le mouvement est
  revérifié. S'il descend sous 2,5 cm, le script recommence avec une marge plus grande.
- **Comment les écarts sont mesurés.** Entre les deux bras, on utilise les enveloppes des pièces
  (`mj_geomDistance`). Cette mesure est prudente et donne la profondeur quand les pièces se
  rentrent dedans. Entre un bras et le torse, on utilise les vrais sommets des pièces, allégés à
  un point tous les 6 mm : l'enveloppe du torse remplit le creux des épaules et signalerait des
  contacts qui n'existent pas.

Le calcul prend environ 40 minutes (une passe par marge essayée, ici de 3 à 7 cm). Il a besoin de mujoco et scipy, et utilise le modèle
`externe/unitree_rl_gym/.../g1_29dof`.

Le .json contient `fps`, la liste des 14 articulations des bras (gauche puis droite) et une pose
par image, en rad.

## 3. Sur le robot

`robot/etirement.py` lit le .json et joue le geste par `rt/arm_sdk` :

1. Il rejoint le début du geste en 2,5 s.
2. Il suit les images, interpolées à 50 Hz, au rythme de la vidéo. Les passages trop rapides (le bras qui se tend d'un coup, 320°/s dans la vidéo) sont joués au ralenti pour ne jamais dépasser 108°/s.
3. Il revient au repos en 2,5 s, puis rend la main au contrôleur en 1 s.

Si quelqu'un arrive, les bras redescendent en 1,5 s. `suiveur_robot.py` le lance tout seul après
`--etirement-apres` secondes sans personne (300 par défaut), une fois revenu face à l'entrée.

Contrôles :

- `python robot/test_etirement.py` vérifie :
  - la taille ne bouge jamais ;
  - les articulations restent dans leurs butées ;
  - aucune ne dépasse 120°/s ;
  - le geste finit au repos et peut être interrompu.
- `python sim/video_etirement.py` filme le geste sur le modèle MuJoCo et donne le plus petit écart
  mesuré.

## Refaire avec une autre vidéo

1. `./video_vers_pkl.sh <nom> <lien> <début> <fin>` sur le PC de calcul.
2. Regarder la vidéo de contrôle de GMR.
3. `python corriger_contacts.py <nom>_g1_motion.pkl ../robot/<nom>.json`.
4. Changer `FICHIER` dans `robot/etirement.py`.
5. Lancer les tests et la vidéo.
6. Essai sur le jumeau, puis robot suspendu, avant tout essai en vrai.

Une vidéo filmée de face, une seule personne, des bras bien visibles donnent le meilleur résultat.
