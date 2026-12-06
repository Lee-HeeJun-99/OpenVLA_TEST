#!/usr/bin/env bash

export WORK_DIR=/home/ubuntu/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim

export DISK_DIR=/media/ubuntu/99419895-2058-45b4-b746-b36ea7112e4e

export DATA_DIR="$DISK_DIR/research/sim-to-sim_data"

export ISAAC_SIM_ROOT=/home/ubuntu/Downloads/isaac-sim-standalone-5.1.0-linux-x86_64

export ISAAC_A0509_ROOT=/home/ubuntu/A0509_IsaacSim_Ubuntu_20260806

export DSR_ROOT=/home/ubuntu/robot_ws/src/doosan-robot2

export MUJOCO_MODEL_ROOT="$DSR_ROOT/dsr_description2/mujoco_models"

export MUJOCO_A0509_ROOT="$MUJOCO_MODEL_ROOT/a0509"

export MUJOCO_GRIPPER_ROOT="$MUJOCO_MODEL_ROOT/2f85"

export CONDA_EXE=/home/ubuntu/miniconda3/bin/conda

export MUJOCO_ENV=risk_cf

if ! mountpoint -q "$DISK_DIR"; then
    echo "ERROR: Data disk is not mounted." >&2
    return 1
fi
