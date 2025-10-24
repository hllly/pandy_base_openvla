#!/usr/bin/env bash
set -e
: "${DATA_ROOT:=/data/robotics}"
: "${RUN_ROOT:=/data/runs}"
: "${TMP_ADAPTER:=/tmp/openvla_adapter}"
: "${HF_MODEL:=openvla/openvla-7b}"

CMD=(torchrun --standalone --nnodes 1 --nproc-per-node 1 vla-scripts/finetune.py \
  --vla_path "${HF_MODEL}" \
  --data_root_dir "${DATA_ROOT}" \
  --dataset_name bridge_orig \
  --run_root_dir "${RUN_ROOT}" \
  --adapter_tmp_dir "${TMP_ADAPTER}" \
  --lora_rank 32 \
  --batch_size 8 \
  --grad_accumulation_steps 2 \
  --learning_rate 5e-4 \
  --image_aug True \
  --wandb_project openvla_finetune \
  --wandb_entity default \
  --save_steps 1000)
echo "${CMD[@]}"
"${CMD[@]}"
