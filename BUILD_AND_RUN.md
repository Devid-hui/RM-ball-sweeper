# 编译、运行与调试

命令都在项目根目录执行。原理和参数实测见 [README.md](README.md)。

## 编译

```bash
# 图片回放，不需要相机
cmake -S . -B build-collector -DBALL_BUILD_CAPTURE=OFF -DBALL_BUILD_RUNTIME=ON \
  -DPython3_EXECUTABLE="$(command -v python3)"
cmake --build build-collector -j2

# 海康相机与 ROS 调试，仅 Linux aarch64
cmake -S . -B build-hik -DBALL_BUILD_CAPTURE=OFF -DBALL_BUILD_RUNTIME=ON \
  -DBALL_WITH_HIKROBOT=ON -DBALL_BUILD_YOLO_CAMERA=ON \
  -DPython3_EXECUTABLE="$(command -v python3)"
cmake --build build-hik -j2

# 验证
ctest --test-dir build-collector --output-on-failure
PYTHONPATH=build-collector python3 -c "import ball_chassis"
PYTHONPATH=build-collector python3 -m tasks.ball_collect.run --images test/picture/*.jpg --frames 2
```

## 运行

```bash
# 图片回放
tools/run_collector.sh --images test/picture/*.jpg --vision onnx-ground --follow-ball
tools/run_collector.sh --images test/picture/*.jpg --vision onnx-ground

# 相机预演，不下发轮速
tools/run_collector.sh --serial DA6415777 --frames 60
tools/run_collector.sh --serial DA6415777 --vision onnx-ground --follow-ball

# 实车，先架空核对轮序
tools/run_collector.sh --serial DA6415777 --drive --config configs/collector.rock4d.json --follow-ball
# 正式运行
tools/run_collector.sh --serial DA6415777 --drive --config configs/collector.rock4d.json

# 候选固件
tools/run_collector.sh --serial DA6415777 --drive --protocol collect1 --config /path/to/vehicle.json
python3 tools/check_openrf1_uart.py
python3 tools/check_openrf1_uart.py --jog A

# 使用 build-collector 目录
BALL_COLLECTOR_BUILD_DIR="$PWD/build-collector" \
  tools/run_collector.sh --images test/picture/*.jpg --vision onnx-ground --follow-ball
```

## 调试

```bash
# 首次：建能读系统包的虚拟环境，并在其中重新编译 build-hik
python3 -m venv --system-site-packages .venv-ros
. .venv-ros/bin/activate
python -m pip install numpy opencv-contrib-python-headless onnxruntime
python -c "import rclpy, geometry_msgs.msg, sensor_msgs.msg"

# 终端 A：ROS 2 桥接
source /opt/ros/lyrical/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765

# 终端 B：带调试发布启动采球程序，三选一
source /opt/ros/lyrical/setup.bash
. .venv-ros/bin/activate
tools/run_collector.sh --images test/picture/*.jpg --vision onnx-ground --follow-ball --ros-debug
tools/run_collector.sh --serial DA6415777 --config configs/collector_debug.json --follow-ball
tools/run_collector.sh --serial DA6415777 --drive --config configs/collector.rock4d.json --ros-debug

# Foxglove 填 ws://ROCK4D_IP:8765
# 话题前缀 /ball_collect_debug/，节点名 ball_collect_debug

# 话题检查
ros2 node list
ros2 topic list | grep ball_collect_debug
ros2 topic echo /ball_collect_debug/status --once
ros2 topic hz /ball_collect_debug/loop_hz
ros2 topic hz /ball_collect_debug/image/compressed --qos-reliability best_effort

# 在线调参
ros2 param list /ball_collect_debug
ros2 param set /ball_collect_debug yolo_confidence 0.40
ros2 param set /ball_collect_debug image_hz 2.0

# 录包与回放，回放前先停采球程序
mkdir -p bags
ros2 bag record -o bags/debug-01 /ball_collect_debug/status /ball_collect_debug/velocity_preview
ros2 bag play bags/debug-01
```
