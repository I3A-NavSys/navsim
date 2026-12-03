# from .aerotaxi_env_reg import *
import gymnasium as gym
from . import env_hover, env_z_rotation, env_command

gym.register(
    id="Isaac-Hover-Aerotaxi-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{env_hover.__name__}.env_0.env:UAVEnvCfg",
        "rsl_rl_cfg_entry_point": f"{env_hover.__name__}.env_0.rsl_rl_ppo_cfg:AerotaxiPPORunnerCfg",
    },
)

gym.register(
    id="Isaac-Hover-Aerotaxi-v1",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{env_hover.__name__}.env_1.env:UAVEnvCfg",
        "rsl_rl_cfg_entry_point": f"{env_hover.__name__}.env_1.rsl_rl_ppo_cfg:AerotaxiPPORunnerCfg",
    },
)


gym.register(
    id="Isaac-Z-Rotation-Aerotaxi-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{env_z_rotation.__name__}.env_0.env:UAVEnvCfg",
        "rsl_rl_cfg_entry_point": f"{env_z_rotation.__name__}.env_0.rsl_rl_ppo_cfg:AerotaxiPPORunnerCfg",
    },
)

gym.register(
    id="Isaac-Z-Rotation-Aerotaxi-v1",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{env_z_rotation.__name__}.env_1.env:UAVEnvCfg",
        "rsl_rl_cfg_entry_point": f"{env_z_rotation.__name__}.env_1.rsl_rl_ppo_cfg:AerotaxiPPORunnerCfg",
    },
)

gym.register(
    id="Isaac-Command-Aerotaxi-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{env_command.__name__}.env_0.env:UAVEnvCfg",
        "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_0.rsl_rl_ppo_cfg:AerotaxiPPORunnerCfg",
    },
)

gym.register(
    id="Isaac-Command-Aerotaxi-v1",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{env_command.__name__}.env_1.env:UAVEnvCfg",
        "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_1.rsl_rl_ppo_cfg:AerotaxiPPORunnerCfg",
    },
)

gym.register(
    id="Isaac-Command-Aerotaxi-v2",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{env_command.__name__}.env_2.env:UAVEnvCfg",
        "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_2.rsl_rl_ppo_cfg:AerotaxiPPORunnerCfg",
    },
)

gym.register(
    id="Isaac-Command-Aerotaxi-v3",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{env_command.__name__}.env_3.env:UAVEnvCfg",
        "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_3.rsl_rl_ppo_cfg:AerotaxiPPORunnerCfg",
    },
)

gym.register(
    id="Isaac-Command-Aerotaxi-v4",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{env_command.__name__}.env_4.env:UAVEnvCfg",
        "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_4.rsl_rl_ppo_cfg:AerotaxiPPORunnerCfg",
    },
)

for i in range(100):
    gym.register(
        id=f"Isaac-Hover-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_hover.__name__}.env_2.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_hover.__name__}.env_2.grid_hiperparametros.cfg_files.ppo_random_hover_{i+1}_cfg:HoverPPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_5.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_5.grid_hiperparametros.cfg_files.ppo_random_command_{i+1}_cfg:CommandPPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command2-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_6.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_6.grid_hiperparametros.cfg_files.ppo_random_command2_{i+1}_cfg:Command2PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command3-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_7.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_7.grid_hiperparametros.cfg_files.ppo_random_command3_{i+1}_cfg:Command3PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command4-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_8.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_8.grid_hiperparametros.cfg_files.ppo_random_command4_{i+1}_cfg:Command4PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command5-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_9.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_9.grid_hiperparametros.cfg_files.ppo_random_command5_{i+1}_cfg:Command5PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command6-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_10.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_10.grid_hiperparametros.cfg_files.ppo_random_command6_{i+1}_cfg:Command6PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command7-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_11.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_11.grid_hiperparametros.cfg_files.ppo_random_command7_{i+1}_cfg:Command7PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command8-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_12.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_12.grid_hiperparametros.cfg_files.ppo_random_command8_{i+1}_cfg:Command8PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command9-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_13.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_13.grid_hiperparametros.cfg_files.ppo_random_command9_{i+1}_cfg:Command9PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command10-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_14.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_14.grid_hiperparametros.cfg_files.ppo_random_command10_{i+1}_cfg:Command10PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command11-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_15.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_15.grid_hiperparametros.cfg_files.ppo_random_command11_{i+1}_cfg:Command11PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command12-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_16.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_16.grid_hiperparametros.cfg_files.ppo_random_command12_{i+1}_cfg:Command12PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command13-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_17.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_17.grid_hiperparametros.cfg_files.ppo_random_command13_{i+1}_cfg:Command13PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command14-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_18.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_18.grid_hiperparametros.cfg_files.ppo_random_command14_{i+1}_cfg:Command14PPORunnerCfg",
        },
    )


for i in range(100):
    gym.register(
        id=f"Isaac-Command15-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_19.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_19.grid_hiperparametros.cfg_files.ppo_random_command15_{i+1}_cfg:Command15PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command16-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_20.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_20.grid_hiperparametros.cfg_files.ppo_random_command16_{i+1}_cfg:Command16PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command17-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_21.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_21.grid_hiperparametros.cfg_files.ppo_random_command17_{i+1}_cfg:Command17PPORunnerCfg",
        },
    )

for i in range(100):
    gym.register(
        id=f"Isaac-Command18-Aerotaxi-RANDOM-{i+1}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{env_command.__name__}.env_22.env:UAVEnvCfg",
            "rsl_rl_cfg_entry_point": f"{env_command.__name__}.env_22.grid_hiperparametros.cfg_files.ppo_random_command18_{i+1}_cfg:Command18PPORunnerCfg",
        },
    )