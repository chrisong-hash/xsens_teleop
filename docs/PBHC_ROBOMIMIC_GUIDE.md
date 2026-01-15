# PBHC + RoboMimic Training & Deployment Guide
## BVH to Execution Policy Pipeline for Unitree G1

**PBHC (KungfuBot)** trains execution policies from motion data.
**RoboMimic_Deploy** deploys pre-trained policies with FSM-based switching.

---

## Overview

| Component | Purpose |
|-----------|---------|
| **PBHC** | Train RL policies that autonomously execute learned motions |
| **RoboMimic_Deploy** | Deploy multiple policies with state-machine switching |

### Key Difference from TWIST2

| Framework | Policy Type | Description |
|-----------|-------------|-------------|
| TWIST2 | Tracking | Robot follows streamed target poses |
| **PBHC** | **Execution** | Robot autonomously performs the entire motion |

---

## Part 1: PBHC - Training Execution Policies

### Installation

```bash
cd /home/robo/CodeSpace/PBHC

# Create environment
conda create -n pbhc python=3.8
conda activate pbhc

# Install IsaacGym
pip install -e /home/robo/CodeSpace/twist2_docker/isaacgym/python

# Install PBHC
pip install -e .
pip install -e humanoidverse/isaac_utils

# Optional: visualization tools
pip install rerun-sdk==0.22.0 trimesh
```

### Pipeline: BVH → Execution Policy

```
┌─────────────┐    ┌─────────────┐    ┌─────────────┐    ┌─────────────┐    ┌──────────┐
│  BVH Files  │ -> │  Convert to │ -> │  Retarget   │ -> │  Train RL   │ -> │  Deploy  │
│  (Xsens)    │    │  SMPL       │    │  to G1      │    │  Policy     │    │  ONNX    │
└─────────────┘    └─────────────┘    └─────────────┘    └─────────────┘    └──────────┘
```

#### Step 1: Convert BVH to SMPL Format

```bash
cd motion_source/

# Follow the documentation in motion_source/ for your BVH type
# Xsens BVH may need preprocessing to SMPL format

# For LAFAN1-style BVH:
python convert_lafan_to_smpl.py \
    --input /path/to/motion.bvh \
    --output /path/to/motion_smpl.pkl
```

#### Step 2: Retarget SMPL to G1 Robot

PBHC offers two retargeting pipelines:

**Option A: Mink Pipeline (Recommended)**
```bash
cd smpl_retarget/

python retarget_mink.py \
    --input /path/to/motion_smpl.pkl \
    --output /path/to/motion_g1.pkl \
    --robot g1
```

**Option B: PHC Pipeline**
```bash
python retarget_phc.py \
    --input /path/to/motion_smpl.pkl \
    --output /path/to/motion_g1.pkl \
    --robot g1
```

#### Step 3: Visualize Motion (Optional but Recommended)

```bash
cd robot_motion_process/

# Visualize with rerun
python vis_rr.py --motion /path/to/motion_g1.pkl

# Or check trajectory
python analyze_trajectory.py --motion /path/to/motion_g1.pkl
```

#### Step 4: Train RL Policy

```bash
cd humanoidverse/

# Train motion tracking policy
python train_agent.py \
    --config-name=base \
    exp=motion_tracking \
    robot=g1/g1_23dof_general \
    env.motion_file=/path/to/motion_g1.pkl \
    algo=ppo_mimic

# For general motion tracking (multiple motions)
python train_agent.py \
    --config-name=base \
    exp=general_tracking \
    robot=g1/g1_23dof_general \
    env.motion_folder=/path/to/motion_folder/
```

**Training Arguments:**
```bash
# Resume from checkpoint
python train_agent.py ... --resume --checkpoint /path/to/checkpoint.pt

# Specify GPU
python train_agent.py ... --device cuda:0

# Headless training
python train_agent.py ... --headless
```

#### Step 5: Evaluate in MuJoCo

```bash
python eval_agent.py \
    --checkpoint /path/to/trained/policy.pt \
    --config /path/to/training/config.yaml
```

#### Step 6: Export to ONNX

```bash
# Convert PyTorch model to ONNX for deployment
python export_onnx.py \
    --checkpoint /path/to/policy.pt \
    --output /path/to/policy.onnx
```

---

## Part 2: RoboMimic_Deploy - Deployment Framework

### Installation

```bash
cd /home/robo/CodeSpace/RoboMimic_Deploy

conda create -n robomimic python=3.8
conda activate robomimic

# Install PyTorch
conda install pytorch==2.3.1 torchvision==0.18.1 torchaudio==2.3.1 pytorch-cuda=12.1 -c pytorch -c nvidia

# Install dependencies
pip install numpy==1.20.0 onnx onnxruntime

# Install Unitree SDK
cd unitree_sdk2_python
pip install -e .
cd ..
```

### Pre-trained Policies Available

| Policy | Description | Real Robot Safe? |
|--------|-------------|------------------|
| `LocoMode` | Stable walking | ✅ Yes |
| `Dance` | Charleston dance | ✅ Verified |
| `KungFu` | Martial arts | ⚠️ Sim only |
| `KungFu2` | Martial arts v2 | ⚠️ Sim only |
| `Kick` | Kick motion | ⚠️ Sim only |
| `SpinKick` | Spin kick | ⚠️ Sim only |
| `SkillCast` | Upper body positioning | ✅ Yes |

### Running in Simulation

```bash
# Connect Xbox controller first!
python deploy_mujoco/deploy_mujoco.py
```

**Controls:**
- `Start` - Enter position control
- `R1 + A` - LocoMode (walking)
- `R1 + X` - Dance mode
- `R1 + Y` - KungFu (sim only)
- `Select` - Emergency stop

### Deploying to Real Robot

```bash
# 1. Power on G1, suspend with harness
# 2. Hold L2+R2 to enter dev mode
# 3. Run deployment
python deploy_real/deploy_real.py
```

### Adding Your Own Policy

After training with PBHC, add to RoboMimic:

```bash
# 1. Create policy folder
mkdir -p policy/my_motion/{config,model}

# 2. Copy your ONNX model
cp /path/to/trained/policy.onnx policy/my_motion/model/

# 3. Create config file
cat > policy/my_motion/config/MyMotion.yaml << 'EOF'
policy_name: "MyMotion"
model_path: "policy/my_motion/model/policy.onnx"
duration: 5.0  # seconds
loop: false
EOF

# 4. Create policy class (copy from existing policy)
cp policy/dance/Dance.py policy/my_motion/MyMotion.py
# Edit MyMotion.py to load your config and model
```

---

## Complete Example: Xsens BVH → Deployable Policy

```bash
# 1. Setup environment
conda activate pbhc
cd /home/robo/CodeSpace/PBHC

# 2. Convert Xsens BVH to SMPL
cd motion_source
python convert_xsens_bvh.py \
    --input "/path/to/demo session-002.bvh" \
    --output /tmp/xsens_smpl.pkl

# 3. Retarget to G1
cd ../smpl_retarget
python retarget_mink.py \
    --input /tmp/xsens_smpl.pkl \
    --output /tmp/xsens_g1.pkl

# 4. Train policy
cd ../humanoidverse
python train_agent.py \
    --config-name=base \
    exp=motion_tracking \
    robot=g1/g1_23dof_general \
    env.motion_file=/tmp/xsens_g1.pkl

# 5. Export and deploy
python export_onnx.py --checkpoint logs/latest/policy.pt --output /tmp/policy.onnx

# 6. Test in RoboMimic simulation
conda activate robomimic
cd /home/robo/CodeSpace/RoboMimic_Deploy
# Copy policy and run
```

---

## Troubleshooting

### PBHC Issues

1. **IsaacGym import error**
   ```bash
   # Ensure correct Python version
   conda activate pbhc
   python --version  # Should be 3.8.x
   ```

2. **Motion file format error**
   - Check motion file is in correct PKL format
   - Verify skeleton matches G1 DOF structure

3. **Training diverges**
   - Reduce learning rate
   - Check motion quality with visualization tools

### RoboMimic Issues

1. **Xbox controller not detected**
   ```bash
   # Install controller support
   sudo apt install xboxdrv
   ```

2. **Robot falls immediately**
   - Start in LocoMode first
   - Ensure robot is properly suspended
   - Check policy compatibility with robot DOF config

---

## References

- [PBHC GitHub](https://github.com/TeleHuman/PBHC)
- [KungfuBot Paper](https://arxiv.org/abs/2506.12851)
- [KungfuBot2 Paper](https://arxiv.org/abs/2509.16638)
- [RoboMimic_Deploy GitHub](https://github.com/ccrpRepo/RoboMimic_Deploy)








