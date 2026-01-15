# Holosoma Training Guide
## BVH to Execution Policy Pipeline for Unitree G1

Holosoma is a comprehensive humanoid robotics framework supporting training and deployment of RL policies.

---

## Overview

| Feature | Details |
|---------|---------|
| **Simulators** | IsaacGym, IsaacSim, MJWarp, MuJoCo |
| **Algorithms** | PPO, FastSAC |
| **Robots** | Unitree G1, Booster T1 |
| **Tasks** | Locomotion, Whole-Body Tracking (WBT) |

---

## Installation

### 1. Setup Environment

```bash
cd /home/robo/CodeSpace/holosoma

# For IsaacGym training
bash scripts/setup_isaacgym.sh

# For motion retargeting
bash scripts/setup_retargeting.sh

# For inference/deployment
bash scripts/setup_inference.sh
```

### 2. Verify Installation

```bash
source scripts/source_isaacgym_setup.sh
python -c "import holosoma; print('Holosoma installed successfully')"
```

---

## Pipeline: BVH → Execution Policy

```
┌─────────────┐    ┌──────────────┐    ┌─────────────┐    ┌──────────┐
│  BVH Files  │ -> │  Retarget    │ -> │  Train RL   │ -> │  Deploy  │
│  (Xsens)    │    │  to G1       │    │  Policy     │    │  ONNX    │
└─────────────┘    └──────────────┘    └─────────────┘    └──────────┘
```

### Step 1: Retarget BVH to Robot Motion

```bash
source scripts/source_retargeting_setup.sh

# Retarget single file
python src/holosoma_retargeting/examples/robot_retarget.py \
    --input_path /path/to/your/motion.bvh \
    --output_path /path/to/output/motion.pkl \
    --robot g1

# Batch retarget folder
python src/holosoma_retargeting/examples/parallel_robot_retarget.py \
    --input_dir /path/to/bvh/folder \
    --output_dir /path/to/output/folder \
    --robot g1
```

### Step 2: Convert to Training Format

```bash
python src/holosoma_retargeting/data_conversion/convert_data_format_mj.py \
    --input_path /path/to/retargeted/data \
    --output_path /path/to/training/data
```

### Step 3: Train Whole-Body Tracking Policy

```bash
source scripts/source_isaacgym_setup.sh

# Train with PPO
python src/holosoma/holosoma/train_agent.py \
    exp:g1-29dof-wbt \
    simulator:isaacgym \
    logger:wandb \
    --training.seed 1 \
    --training.motion_file /path/to/training/data/motion.pkl

# Train with FastSAC (faster convergence)
python src/holosoma/holosoma/train_agent.py \
    exp:g1-29dof-fast-sac \
    simulator:isaacgym \
    logger:wandb \
    --training.seed 1
```

### Step 4: Evaluate in Simulation

```bash
# MuJoCo simulation
python src/holosoma/holosoma/eval_agent.py \
    --checkpoint /path/to/trained/checkpoint.pt \
    --simulator mujoco
```

### Step 5: Deploy to Real Robot

```bash
source scripts/source_inference_setup.sh

# Export to ONNX (if not already done)
python src/holosoma/holosoma/export_onnx.py \
    --checkpoint /path/to/trained/checkpoint.pt \
    --output /path/to/policy.onnx

# Run on real G1
python src/holosoma_inference/holosoma_inference/run_policy.py \
    --policy_path /path/to/policy.onnx \
    --robot g1
```

---

## Quick Demo Scripts

Holosoma provides ready-to-run demo scripts:

```bash
# OMOMO data demo (includes retargeting + training)
bash demo_scripts/demo_omomo_wb_tracking.sh

# LAFAN data demo
bash demo_scripts/demo_lafan_wb_tracking.sh
```

---

## Configuration Files

Key config locations:
- `src/holosoma/holosoma/config_values/` - Training configs
- `src/holosoma_retargeting/config_values/` - Retargeting configs
- `src/holosoma_inference/holosoma_inference/config/` - Deployment configs

### Example: Custom Training Config

```yaml
# config_values/wbt/my_custom_training.yaml
experiment:
  name: "xsens_wbt_training"
  
training:
  max_iterations: 10000
  motion_file: "/path/to/motion.pkl"
  
robot:
  type: "g1-29dof"
```

---

## Supported BVH Formats

| Format | Support |
|--------|---------|
| Xsens MVN | ✅ Recommended |
| LAFAN1 | ✅ Built-in |
| AMASS/SMPL | ✅ Via conversion |
| CMU MoCap | ⚠️ May need preprocessing |

---

## Troubleshooting

### Common Issues

1. **IsaacGym not found**
   ```bash
   # Make sure to source the setup script
   source scripts/source_isaacgym_setup.sh
   ```

2. **CUDA out of memory**
   ```bash
   # Reduce batch size
   python train_agent.py ... --training.num_envs 1024
   ```

3. **Retargeting fails**
   - Check BVH skeleton hierarchy matches expected format
   - Try preprocessing with `scripts/preprocess_bvh.py`

---

## References

- [Holosoma Documentation](src/holosoma/README.md)
- [Inference Guide](src/holosoma_inference/README.md)
- [Retargeting Guide](src/holosoma_retargeting/README.md)
- [Discord Support](https://discord.gg/TPupMvpqHc)








