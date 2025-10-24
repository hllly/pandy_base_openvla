#!/usr/bin/env bash
set -e
: "${DATA_ROOT:=/data/robotics}"
: "${RUN_ROOT:=/data/runs}"
: "${PRISM_CKPT:=/data/checkpoints/openvla-7b-prismatic/step-295000-epoch-40-loss=0.2200.pt}"

CMD=(torchrun --standalone --nnodes 1 --nproc-per-node 8 vla-scripts/train.py \
  --pretrained_checkpoint "${PRISM_CKPT}" \
  --vla.type prism-dinosiglip-224px+mx-bridge \
  --data_root_dir "${DATA_ROOT}" \
  --run_root_dir "${RUN_ROOT}" \
  --run_id openvla_full_oxe \
  --image_aug True \
  --wandb_project openvla_full_ft \
  --wandb_entity default)
echo "${CMD[@]}"
"${CMD[@]}"
