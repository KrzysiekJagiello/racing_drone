#!/usr/bin/env bash
# Start OpenVINS on the RPi 5 in one tmux session: CSI camera (camera_ros) + FC IMU through MAVROS, no flight.
#   ./tmux_vio_hw.sh          start, or re-attach if it is running
#   ./tmux_vio_hw.sh stop     Ctrl-C every pane, then kill the session
# Windows: fcu (MAVROS | IMU rate) | cam (camera | frame rate) | vio (OpenVINS) | rec (free shell)
# FC on the UART: FCU_URL=serial:///dev/ttyAMA0:921600 ./tmux_vio_hw.sh

set -u
WS="${WS:-$HOME/ros2_ws}"
S=viohw
FCU_URL="${FCU_URL:-serial:///dev/ttyACM0:115200}"
IMU_HZ="${IMU_HZ:-200}"                  # update_rate in kalibr_imu_chain.yaml
CAM_W="${CAM_W:-640}"; CAM_H="${CAM_H:-480}"; CAM_FPS="${CAM_FPS:-30}"
CAM_MODE="${CAM_MODE:-1640:1232}"         # IMX219 full field of view, binned 2x2 (640:480 is a 2.5x crop)
CAM_ROT="${CAM_ROT:-180}"                 # camera mounted upside down
CAM_CMD="${CAM_CMD:-ros2 run camera_ros camera_node --ros-args -r __node:=cam0 -p camera:=0 \
-p 'sensor_mode:="$CAM_MODE"' -p width:=$CAM_W -p height:=$CAM_H -p format:=RGB888 -p orientation:=$CAM_ROT \
-p 'FrameDurationLimits:=[$((1000000 / CAM_FPS)),$((1000000 / CAM_FPS))]' -p frame_id:=cam0}"
OV_CFG="${OV_CFG:-rpi_real}"
OV_ARGS="${OV_ARGS:-}"                   # extra OpenVINS launch arguments, e.g. "verbosity:=DEBUG"
SRC="source /opt/ros/humble/setup.bash; source $HOME/camera_ws/install/setup.bash; source $WS/install/setup.bash"

if [ "${1:-}" = "stop" ]; then
  tmux has-session -t "$S" 2>/dev/null || { echo "no '$S' session"; exit 0; }
  for p in $(tmux list-panes -s -t "$S" -F '#{pane_id}'); do tmux send-keys -t "$p" C-c; done
  echo "sent Ctrl-C to all panes, waiting for processes to exit..."
  sleep 4
  tmux kill-session -t "$S"
  exit 0
fi

command -v tmux >/dev/null || { echo "tmux is not installed: sudo apt-get install -y tmux"; exit 1; }

if tmux has-session -t "$S" 2>/dev/null; then
  echo "session '$S' already running, attaching (stop it with: $0 stop)"
  exec tmux attach -t "$S"
fi

# commands run inside the panes: wait for the sensors before starting
W_FCU='until ros2 topic echo /mavros/state --once 2>/dev/null | grep -q "connected: true"; do sleep 1; done'
W_IMU='until ros2 topic list 2>/dev/null | grep -qx /mavros/imu/data_raw; do sleep 1; done'
W_CAM='until ros2 topic list 2>/dev/null | grep -qx /cam0/image_raw; do sleep 1; done'
# RAW_IMU (MAVLink 27) comes only at SRx_RAW_SENS unless asked for more
SET_IMU="until ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval \
'{message_id: 27, message_rate: $IMU_HZ.0}' 2>/dev/null | grep -q 'success=True'; do sleep 1; done; echo 'RAW_IMU at $IMU_HZ Hz requested'"

LOGDIR="${FLIGHT_LOGS:-$WS/flight_logs}/logs_open_vins"; mkdir -p "$LOGDIR"
tmux new-session  -d -s "$S" -n fcu -c "$WS"
tmux set-option   -t "$S" mouse on
tmux set-option   -t "$S" history-limit 50000

# fcu: MAVROS (left), IMU rate (right)
tmux send-keys -t "$S:fcu.0" "$SRC; ros2 launch mavros apm.launch fcu_url:=$FCU_URL namespace:=mavros" C-m
tmux split-window -h -t "$S:fcu" -c "$WS"
tmux send-keys -t "$S:fcu.1" "$SRC; echo 'waiting for the FC...'; $W_FCU; $SET_IMU; $W_IMU; \
ros2 topic hz /mavros/imu/data_raw" C-m

# cam: camera driver (top), frame rate (bottom)
tmux new-window -t "$S:" -n cam -c "$WS"
tmux send-keys -t "$S:cam.0" "$SRC; $CAM_CMD" C-m
tmux split-window -v -t "$S:cam" -c "$WS"
tmux send-keys -t "$S:cam.1" "$SRC; $W_CAM; ros2 topic hz /cam0/image_raw" C-m

# vio: OpenVINS
tmux new-window -t "$S:" -n vio -c "$WS"
tmux send-keys -t "$S:vio" "export LOGDIR=$LOGDIR; $SRC; echo 'waiting for IMU and camera...'; $W_FCU; $W_IMU; $W_CAM; sleep 2; \
ros2 launch ov_msckf subscribe.launch.py \
config_path:=\$(ros2 pkg prefix vio_launcher)/share/vio_launcher/config/openvins/$OV_CFG/estimator_config.yaml \
max_cameras:=1 use_stereo:=false rviz_enable:=false $OV_ARGS 2>&1 | tee \"\$LOGDIR/openvins_hw_\$(date +%Y%m%d_%H%M%S).log\"" C-m

# rec: free shell
tmux new-window -t "$S:" -n rec -c "$WS"
tmux send-keys -t "$S:rec" "$SRC; clear; echo 'hold still until OpenVINS starts, then a short jerk and walk'; \
echo '  ros2 bag record /cam0/image_raw /mavros/imu/data_raw /ov_msckf/odomimu'" C-m

tmux select-window -t "$S:vio"
exec tmux attach -t "$S"
