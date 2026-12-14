#!/bin/bash
# R5 ACT eval + temporal ensembling (copy of eval_act_final_g9.sh, only TE flags + te_ tag added) (final project, team g9). Run inside the lerobot container, non-interactive (no TTY -> no key re-record).
# Usage: CK=100000 N=1 TAG=cmp_p3 bash eval_act_final_g9.sh   (CK = 020000 040000 060000 080000 100000)
# Episode T s (default 20, eval time limit), reset R s (default 7). Rollout episodes are saved as a dataset (video evidence).
F=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A7A015843-if00
CK=${CK:-100000}; N=${N:-1}; TAG=${TAG:-test}
cd /root/so101_lab || exit 1
P=outputs/train/act_final_g9_100k/checkpoints/$CK/pretrained_model
[ -f $P/model.safetensors ] || { echo "no checkpoint $P"; exit 1; }
LOG=/root/so101_lab/logs/eval_final_g9_te_${TAG}_ck${CK}_$(date +%m%d_%H%M%S).log
echo "CK=$CK N=$N TAG=$TAG T=${T:-20}s R=${R:-7}s log=$LOG"
lerobot-rollout --strategy.type=episodic --fps=25 \
  --policy.path=$P --policy.temporal_ensemble_coeff=0.01 --policy.n_action_steps=1 \
  --robot.type=so101_follower --robot.port=$F --robot.id=follower_g9 \
  --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25} }" \
  --dataset.repo_id=local/rollout_final_g9_te_${TAG}_ck${CK} \
  --dataset.single_task="Pick up the cube and put it in the box" \
  --dataset.num_episodes=$N --dataset.episode_time_s=${T:-20} --dataset.reset_time_s=${R:-7} \
  --dataset.fps=25 --dataset.push_to_hub=false --display_data=false 2>&1 | tee $LOG
