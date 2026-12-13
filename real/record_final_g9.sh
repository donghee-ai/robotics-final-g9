#!/bin/bash
# g9 final dataset: 20 episodes, 20 s each, 10 s reset. Add more later with: RESUME=1 N=5 bash record_final_g9.sh
F=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A7A015843-if00
L=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AAF220055-if00
lerobot-record \
  --robot.type=so101_follower --robot.port=$F --robot.id=follower_g9 \
  --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25} }" \
  --teleop.type=so101_leader --teleop.port=$L --teleop.id=leader_g9 \
  --dataset.repo_id=local/so101_final_g9 --dataset.root=/root/so101_lab/data/so101_final_g9 \
  --dataset.single_task="Pick up the cube and put it in the box" \
  --dataset.num_episodes=${N:-20} --dataset.episode_time_s=20 --dataset.reset_time_s=10 \
  --dataset.fps=25 --dataset.push_to_hub=false --dataset.no_stamp=true \
  --display_data=false ${RESUME:+--resume=true} 2>&1 | tee -a /root/so101_lab/logs/record_final_g9_$(date +%m%d_%H%M).log
