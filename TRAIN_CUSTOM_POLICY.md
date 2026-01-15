# Training a Custom Execution Policy from Xsens BVH

This guide walks you through creating a policy that **autonomously executes** a motion learned from your Xsens BVH files.

---

## Overview

```
┌─────────────┐     ┌─────────────┐     ┌─────────────┐     ┌─────────────┐     ┌──────────┐
│ Xsens BVH   │ --> │ Convert to  │ --> │ Retarget    │ --> │ Train RL    │ --> │ Deploy   │
│ Files       │     │ SMPL/GMR    │     │ to G1       │     │ Policy      │     │ ONNX     │
└─────────────┘     └─────────────┘     └─────────────┘     └─────────────┘     └──────────┘
```

---

## Prerequisites

### 1. Setup PBHC Environment

```bash
cd /home/robo/CodeSpace/PBHC

# Create conda environment
conda create -n pbhc python=3.8 -y
conda activate pbhc

# Install IsaacGym
pip install -e isaacgym/python

# Install PBHC
pip install -e .
pip install -e humanoidverse/isaac_utils

# Install poselib for retargeting
cd smpl_retarget/poselib
pip install -e .
cd ../..
```

### 2. Verify Installation

```bash
conda activate pbhc
python -c "import isaacgym; print('IsaacGym OK')"
```

---

## Step 1: Convert Xsens BVH to Robot Motion

You have two options:

### Option A: Use GMR (Recommended - Already Working)

Since you have working GMR retargeting, convert BVH directly to robot PKL:

```bash
cd /home/robo/CodeSpace/xsens_teleop/GMR/scripts

# Single file
python bvh_to_robot_dataset.py \
    --src_folder "/home/robo/CodeSpace/xsens_teleop/GMR_xsens/xsens_bvh_test" \
    --tgt_folder "/home/robo/CodeSpace/PBHC/my_motions" \
    --robot unitree_g1

# This creates PKL files with:
# - root_pos: (frames, 3)
# - root_rot: (frames, 4) 
# - dof_pos: (frames, 29)
# - fps: frame rate
```

### Option B: Use PBHC's Pipeline (Video → SMPL → Robot)

If you want to use PBHC's native pipeline:

```bash
cd /home/robo/CodeSpace/PBHC

# 1. Convert to SMPL format (if from video)
# Use GVHMR for video → SMPL

# 2. Retarget SMPL to G1
python smpl_retarget/mink_retarget/convert_fit_motion.py /path/to/smpl_motions/
```

---

## Step 2: Verify Motion Quality

Before training, visualize the retargeted motion:

```bash
cd /home/robo/CodeSpace/PBHC

# Install visualization tools
pip install rerun-sdk==0.22.0 trimesh

# Visualize motion
python robot_motion_process/vis_rr.py --motion /home/robo/CodeSpace/PBHC/my_motions/your_motion.pkl
```

---

## Step 3: Train the Policy

### 3A. Single Motion Training (Simple)

For a single motion (e.g., a specific dance or kick):

```bash
cd /home/robo/CodeSpace/PBHC

conda activate pbhc

python humanoidverse/train_agent.py \
    +simulator=isaacgym \
    +exp=motion_tracking \
    +terrain=terrain_locomotion_plane \
    project_name=XsensMotion \
    num_envs=4096 \
    +obs=motion_tracking/main \
    +robot=g1/g1_23dof_lock_wrist \
    +domain_rand=main \
    +rewards=motion_tracking/main \
    experiment_name=my_xsens_motion \
    robot.motion.motion_file="/home/robo/CodeSpace/PBHC/my_motions/your_motion.pkl" \
    seed=1 \
    +device=cuda:0
```

**Training takes ~2-4 hours for 50000 iterations.**

### 3B. General Motion Training (Advanced)

For multiple motions or more generalizable policy:

**Step 1: Train Teacher Policy**
```bash
python humanoidverse/train_agent.py \
    +simulator=isaacgym \
    +exp=general_tracking \
    +terrain=terrain_locomotion_plane \
    project_name=XsensGeneral \
    num_envs=4096 \
    +obs=motion_tracking/obs_ppo_teacher \
    +robot=g1/g1_23dof_general \
    +domain_rand=main \
    +rewards=motion_tracking/general_main \
    experiment_name=teacher \
    robot.motion.motion_file="/home/robo/CodeSpace/PBHC/my_motions/" \
    seed=1 \
    +device=cuda:0
```

**Step 2: Train Student Policy (for deployment)**
```bash
python humanoidverse/train_agent.py \
    +simulator=isaacgym \
    +exp=general_tracking \
    +terrain=terrain_locomotion_plane \
    project_name=XsensGeneral \
    num_envs=4096 \
    +obs=motion_tracking/obs_ppo_student \
    +robot=g1/g1_23dof_general \
    +domain_rand=main \
    +rewards=motion_tracking/general_main \
    experiment_name=student \
    robot.motion.motion_file="/home/robo/CodeSpace/PBHC/my_motions/" \
    algo.config.dagger_only=True \
    algo.config.teacher_model_path="/path/to/teacher/model_50000.pt" \
    seed=1 \
    +device=cuda:0
```

---

## Step 4: Evaluate in IsaacGym

```bash
python humanoidverse/eval_agent.py \
    +device=cuda:0 \
    +env.config.enforce_randomize_motion_start_eval=False \
    +checkpoint=logs/MotionTracking/YOUR_EXPERIMENT/model_50000.pt
```

---

## Step 5: Export to ONNX

The eval script automatically exports to ONNX. Find it in:
```
logs/MotionTracking/YOUR_EXPERIMENT/exported/model_50000.onnx
```

Or manually export:
```bash
python humanoidverse/eval_agent.py \
    +device=cuda:0 \
    +checkpoint=logs/MotionTracking/YOUR_EXPERIMENT/model_50000.pt \
    --export_onnx
```

---

## Step 6: Deploy in MuJoCo (Sim2Sim)

```bash
python humanoidverse/urci.py \
    +opt=record \
    +simulator=mujoco \
    +checkpoint=logs/MotionTracking/YOUR_EXPERIMENT/exported/model_50000.onnx
```

**Controls:**
- Press `Space` to start/pause
- Press `R` to reset
- Press `0-9` to switch policies (if multiple loaded)

---

## Step 7: Add to RoboMimic_Deploy (Optional)

To use your policy with the FSM-based deployment:

```bash
cd /home/robo/CodeSpace/RoboMimic_Deploy

# 1. Create policy folder
mkdir -p policy/my_motion/{config,model}

# 2. Copy ONNX
cp /home/robo/CodeSpace/PBHC/logs/MotionTracking/YOUR_EXPERIMENT/exported/model_50000.onnx \
   policy/my_motion/model/policy.onnx

# 3. Create config
cat > policy/my_motion/config/MyMotion.yaml << 'EOF'
policy_name: "MyMotion"
model_path: "policy/my_motion/model/policy.onnx"
duration: 5.0
loop: false
EOF

# 4. Create policy class (copy and modify from Dance.py)
cp policy/dance/Dance.py policy/my_motion/MyMotion.py
# Edit MyMotion.py to load your config
```

---

## Complete Example Script

```bash
#!/bin/bash
# train_xsens_motion.sh

set -e

MOTION_NAME="demo_session_002"
BVH_FILE="/home/robo/CodeSpace/xsens_teleop/GMR_xsens/xsens_bvh_test/demo session-002_3DStudio.bvh"

echo "=== Step 1: Convert BVH to Robot Motion ==="
cd /home/robo/CodeSpace/xsens_teleop/GMR/scripts
mkdir -p /home/robo/CodeSpace/PBHC/my_motions

# Create temp folder for single BVH
mkdir -p /tmp/xsens_bvh
cp "$BVH_FILE" /tmp/xsens_bvh/

python bvh_to_robot_dataset.py \
    --src_folder /tmp/xsens_bvh \
    --tgt_folder /home/robo/CodeSpace/PBHC/my_motions \
    --robot unitree_g1

echo "=== Step 2: Train Policy ==="
cd /home/robo/CodeSpace/PBHC
conda activate pbhc

python humanoidverse/train_agent.py \
    +simulator=isaacgym \
    +exp=motion_tracking \
    +terrain=terrain_locomotion_plane \
    project_name=XsensMotion \
    num_envs=4096 \
    +obs=motion_tracking/main \
    +robot=g1/g1_23dof_lock_wrist \
    +domain_rand=main \
    +rewards=motion_tracking/main \
    experiment_name="${MOTION_NAME}" \
    robot.motion.motion_file="/home/robo/CodeSpace/PBHC/my_motions/${MOTION_NAME}.pkl" \
    seed=1 \
    +device=cuda:0

echo "=== Done! Check logs/MotionTracking/ for results ==="
```

---

## Troubleshooting

### "Motion file not found"
- Check file path is correct
- Ensure PKL format matches PBHC's expected structure

### "Training diverges / NaN loss"
- Reduce learning rate
- Check motion doesn't have impossible poses
- Visualize motion first to verify quality

### "Policy doesn't follow motion well"
- Train longer (50000+ iterations)
- Use benchmark mode first to check motion difficulty:
  ```bash
  python train_agent.py ... +obs=motion_tracking/benchmark +domain_rand=dr_nil
  ```

### "Can't export ONNX"
- Ensure using student policy for deployment
- Check PyTorch and ONNX versions are compatible

---

## File Locations Summary

| Item | Location |
|------|----------|
| BVH Files | `GMR_xsens/xsens_bvh_test/` |
| Converted Motions | `PBHC/my_motions/` |
| Training Logs | `PBHC/logs/MotionTracking/` |
| Exported ONNX | `PBHC/logs/MotionTracking/*/exported/` |
| RoboMimic Policies | `RoboMimic_Deploy/policy/` |








