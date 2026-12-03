$ErrorActionPreference = 'Stop'

Write-Host "Ejecutando ppo_random_command17_1"
& "C:/Users/Teresa/Desktop/RuralData/IsaacLab/IsaacLab/isaaclab.bat" -p "C:/Users/Teresa/Documents/GitHub/navsim/isaac_lab/rl_v5_1_0/rsl_rl/train.py" --task Isaac-Command17-Aerotaxi-RANDOM-1 --num_envs 8196 --headless 

