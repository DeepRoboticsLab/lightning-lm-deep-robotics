#!/usr/bin/env bash
# L26: L22 queue-loop + B4 optimization + deterministic miao + async commit-window
#      + final fixed-window post_chi2 fix.
# Usage: run_L26_libraryf.sh <label> <skip 0..3>
set -eo pipefail
source /opt/ros/humble/setup.bash
REPO_DIR=${L26_REPO_DIR:-/home/hizhaoqun/slam_nav/lightning-lm-deep-robotics}
BUILD_DIR=${L26_BUILD_DIR:-/home/hizhaoqun/slam_nav/lightning-lm-L0diag}
cd "$BUILD_DIR"
source scripts/setup.bash

EXP="$REPO_DIR/outputs/branch_compare/libraryf_20261222"
LABEL=${1:?label}
SKIP=${2:?skip index 0..3}
CFG="$EXP/config/libraryf_L17_skip${SKIP}.yaml"
BAG="$REPO_DIR/data/libraryf/libraryf_0.db3"
OUT_MAP="$EXP/maps/$LABEL"
if [ -e "$OUT_MAP" ]; then echo "REFUSE exists $OUT_MAP"; exit 2; fi

for f in $(env | awk -F= '/^(LIGHTNING_|LF_EXPERIMENT_)/{print $1}'); do unset "$f"; done

# --- L26 online loop / queue ---
export LIGHTNING_L0_QUEUE_SCHEME=1
export LIGHTNING_L0_QUEUE_LEN=3
export LIGHTNING_L0_COOLDOWN_KF=20
export LIGHTNING_L0_REJECT_COOLDOWN_KF=5
export LIGHTNING_L0_SPAN_THRESH=4.5
export LIGHTNING_L0_MIN_ANCHOR_AGE=100
export LIGHTNING_L0_MIN_ANCHOR_GAP=10
export LIGHTNING_L0_SCORE_TH=0.6
export LIGHTNING_L0_GICP_INLIER=0.3
export LIGHTNING_L0_GICP_MEDIAN=0.5
export LIGHTNING_L0_GICP_P90=3.0
export LIGHTNING_L0_CHI2_TH=1.04
export LIGHTNING_L0_GICP_AND=1
export LIGHTNING_L0_QUEUE_BACKTRACK=1
export LIGHTNING_L0_NO_RAW_CHI2_GATE=1
export LIGHTNING_L0_ENQUEUE_COUNT1=1
export LIGHTNING_L0_MAX_RANGE=60
export LIGHTNING_NDT_RESOLUTIONS=30,10,5,2,1
export LIGHTNING_NDT_COARSE_STEP=2.0
export LIGHTNING_NDT_COARSE_ITERS=100
export LIGHTNING_L0_DIAG=1
export LIGHTNING_L0_DIAG_CSV="$EXP/logs/${LABEL}_candidates.csv"

# --- L26 front-end / optimizer / async ---
export LIGHTNING_FRAME_MODE=B4
export LIGHTNING_B4_PROFILE=1
export LIGHTNING_LOOP_ASYNC=1
export LIGHTNING_MIAO_PARALLEL=0

# --- L26 final queue / IRLS / adaptive Z ---
export LIGHTNING_FINAL_OPT=1
export LIGHTNING_FINAL_QUEUE_VERIFY=1
export LIGHTNING_FINAL_QUEUE_HYPS=12
export LIGHTNING_FINAL_QUEUE_WINDOW_KF=100
export LIGHTNING_FINAL_QUEUE_LOCAL_NDT=0
export LIGHTNING_FINAL_QUEUE_SPATIAL_TOP=4
export LIGHTNING_FINAL_QUEUE_SPATIAL_RADIUS=25
export LIGHTNING_FINAL_QUEUE_CORR_T_MAX=12
export LIGHTNING_FINAL_QUEUE_CORR_R_MAX=25
export LIGHTNING_FINAL_QUEUE_POST_CHI2_MAX=150
export LIGHTNING_FINAL_QUEUE_TAIL_ACCEPT=1
export LIGHTNING_FINAL_QUEUE_TAIL_RELAX=1
export LIGHTNING_FINAL_QUEUE_ALL_WEIGHT=1
export LIGHTNING_FINAL_QUEUE_WEIGHT_REF=20
export LIGHTNING_FINAL_QUEUE_WEIGHT_ITERS=2
export LIGHTNING_FINAL_QUEUE_WEIGHT_MIN=0.05
export LIGHTNING_FINAL_QUEUE_MIN_INLIER=0.34
export LIGHTNING_FINAL_QUEUE_MAX_MEDIAN=0.25
export LIGHTNING_FINAL_QUEUE_MAX_P90=0.80
export LIGHTNING_FINAL_QUEUE_MIN_MATCHES=25
export LIGHTNING_FINAL_QUEUE_MIN_OVERLAP_Q=0.40
export LIGHTNING_FINAL_QUEUE_MIN_OVERLAP_T=0.005
export LIGHTNING_FINAL_QUEUE_MIN_FRAMES=2
export LIGHTNING_FINAL_ADAPTIVE_Z_WEIGHT=1
export LIGHTNING_FINAL_ADAPTIVE_Z_SEP=2.0
export LIGHTNING_FINAL_ADAPTIVE_Z_CRITERION=rel

export OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}

echo "L26_SKIP cfg_skip_lidar_num=$((SKIP+1))"
echo "START $(date -Is) HEAD=$(git rev-parse --short HEAD) LABEL=$LABEL L26_ASYNC=1 MIAO_PARALLEL=0 FRAME_MODE=B4"
T0=$(date +%s%3N)
set +e
/usr/bin/time -v ./bin/run_slam_offline --config "$CFG" --input_bag "$BAG" --map_path "$OUT_MAP"   > "$EXP/logs/${LABEL}_stdout.log" 2> "$EXP/logs/${LABEL}_time.log"
RC=$?
set -e
T1=$(date +%s%3N)
echo "RUN_EXIT=$RC WALL_MS=$((T1-T0)) END $(date -Is)"
head -1 "$EXP/logs/${LABEL}_time.log"
grep -E '^Lightning-LM \| Mapping offline \| stopped' "$EXP/logs/${LABEL}_time.log" | tail -1 || true
exit "$RC"
