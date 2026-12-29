#!/bin/bash
# Vidéo -> mouvement G1 (.pkl), sur le PC de calcul (Ubuntu, carte graphique).
# Reprend les étapes A1, A2, A2.5 et A3 de l'outil g1_pipeline_app, sans son interface web.
#
#   ./video_vers_pkl.sh <nom> <lien ou fichier> [début en s] [fin en s]
#   ex. ./video_vers_pkl.sh etirement_epaule "https://www.youtube.com/shorts/hko8xDqfI5k" 40 63
#
# Sortie : ~/GMR/results/<nom>_g1_motion.pkl et la vidéo de contrôle ~/GMR/videos/unitree_g1_<nom>_gvhmr.mp4
set -e
G=$1; SRC=$2; DEBUT=$3; FIN=$4
[ -z "$G" ] || [ -z "$SRC" ] && { echo "usage : $0 <nom> <lien ou fichier> [début] [fin]"; exit 1; }
E=~/miniconda3/envs
A=~/g1_pipeline_app
TRAVAIL=$(mktemp -d)
VIDEO=~/PromptHMR/data/$G/$G.mp4

echo "== A1 préparation (30 images/s, extrait)"
if [ -f "$SRC" ]; then SOURCE=(--input "$SRC"); else SOURCE=(--url "$SRC"); fi
DECOUPE=(); [ -n "$DEBUT" ] && DECOUPE+=(--start "$DEBUT"); [ -n "$FIN" ] && DECOUPE+=(--end "$FIN")
~/miniconda3/bin/python $A/prepare_video.py --output "$VIDEO" --workdir "$TRAVAIL" "${SOURCE[@]}" "${DECOUPE[@]}"

cd ~/PromptHMR
echo "== A2 pose humaine (PromptHMR)"
$E/phmr/bin/python scripts/demo_video.py --input-video "$VIDEO" --static-camera --no-run-viser
echo "== A2.5 conversion au format GVHMR (corps redressé)"
$E/phmr/bin/python $A/shim_prompthmr_to_gvhmr.py --results_pkl results/$G/results.pkl --output_pt results/$G/${G}_gvhmr.pt

cd ~/GMR
echo "== A3 retarget sur le G1 (GMR)"
xvfb-run -a $E/gvhmr/bin/python $A/gmr_vue_face.py --gvhmr_pred_file ~/PromptHMR/results/$G/${G}_gvhmr.pt \
    --robot unitree_g1 --save_path ~/GMR/results/${G}_g1_motion.pkl --record_video
rm -rf "$TRAVAIL"
echo "== fini : ~/GMR/results/${G}_g1_motion.pkl"
