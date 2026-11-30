#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
set +u
source /opt/ros/humble/setup.bash
set -u
export GAZEBO_MODEL_PATH="${ROOT}/gazebo/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_RESOURCE_PATH="/usr/share/gazebo-11:${GAZEBO_RESOURCE_PATH:-}"
# headless server — avoid software GL overhead
export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11345}"

TRAJ="${1:-rectangle}"
export PYTHONPATH="${ROOT}:${PYTHONPATH:-}"

# Start pose = first path point + tangent yaw
read -r SX SY SYAW <<< "$(cd "$ROOT" && python3 - <<PY
from trajectories import rectangle, circle, snake, tangent_heading
name = "${TRAJ}"
path = {"rectangle": rectangle, "circle": circle, "snake": snake}[name]()
th = tangent_heading(path)
print(float(path[0,0]), float(path[0,1]), float(th[0]))
PY
)"

pkill -x gzserver || true
pkill -x gzclient || true
pkill -f '[g]azebo_run.py' || true
sleep 2

ros2 launch gazebo_ros gzserver.launch.py \
  world:="${ROOT}/gazebo/worlds/omni.world" \
  verbose:=true >/tmp/gzserver.log 2>&1 &
GZ_PID=$!
# wait until spawn service is up (soft/slow hosts)
for _ in $(seq 1 40); do
  if ros2 service list 2>/dev/null | grep -q '/spawn_entity'; then
    break
  fi
  sleep 1
done
sleep 2

ros2 run gazebo_ros spawn_entity.py -entity omni_robot \
  -file "${ROOT}/gazebo/models/omni_robot/model.sdf" \
  -x "${SX}" -y "${SY}" -z 0.05 -Y "${SYAW}" -timeout 120 | tee /tmp/spawn.log
sleep 3

cd "$ROOT"
python3 gazebo_run.py --traj "${TRAJ}"

kill "$GZ_PID" >/dev/null 2>&1 || true
pkill -f gzserver || true
echo "DONE ${TRAJ} spawn=${SX},${SY},yaw=${SYAW}"
