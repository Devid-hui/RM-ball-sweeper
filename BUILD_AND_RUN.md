# 编译、运行与调试

本文件只放操作命令。采球流程原理、参数实测方法与验收记录见 [README.md](README.md)。

所有命令都在项目根目录执行。不同用途使用不同的构建目录，不要复用同一个 `build-*`。

## 1. 依赖

### 1.1 系统包

```bash
sudo apt update
sudo apt install -y g++ cmake pybind11-dev python3-dev
```

按用途追加：

| 用途 | 追加安装 | 说明 |
| --- | --- | --- |
| 图片回放、决策演示 | 无 | 只需要 C++17 编译器、CMake 和 Python 开发头文件 |
| 相机采图、AprilTag | `libopencv-dev` | OpenCV 4.6 及更早的 `aruco` 还需 `libopencv-contrib-dev` |
| 海康相机、ROS 调试 | `libfmt-dev libspdlog-dev` | 同时要求 Linux aarch64，MVS SDK 只提供 arm64 库 |

只编译决策演示和运动学绑定时不需要 OpenCV C++ 开发包，Python 侧用 pip 装的 OpenCV 即可。

### 1.2 Python 包

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install numpy opencv-contrib-python-headless
```

按用途追加：

```bash
python -m pip install onnxruntime   # --vision onnx-ground 或调试配置需要
python -m pip install pyserial      # 使用 /dev/ttyUSB0 这类系统串口
python -m pip install pyusb         # 使用 --port ch340
```

板端做 ROS 2 调试时不要新建普通 venv，要用 `--system-site-packages`，见第 4 节。

## 2. 编译

### 2.1 图片回放（不需要相机）

只生成 Python 运动学绑定 `ball_chassis`，采球入口必须依赖它：

```bash
cmake -S . -B build-collector -DBALL_BUILD_CAPTURE=OFF -DBALL_BUILD_RUNTIME=ON \
  -DPython3_EXECUTABLE="$(command -v python3)"
cmake --build build-collector -j2
```

产物是 `build-collector/ball_chassis.cpython-<版本>-<架构>.so`，该目录同时会构建 `ball_collector` 决策演示和 `mecanum_kinematics_test`。

`.so` 与编译时的 Python 版本绑定。换了 Python（虚拟环境或系统升级）必须删掉构建目录重新编译：

```bash
rm -rf build-collector
```

### 2.2 海康相机与 ROS 调试（板端）

```bash
cmake -S . -B build-hik -DBALL_BUILD_CAPTURE=OFF -DBALL_BUILD_RUNTIME=ON \
  -DBALL_WITH_HIKROBOT=ON -DBALL_BUILD_YOLO_CAMERA=ON \
  -DPython3_EXECUTABLE="$(command -v python3)"
cmake --build build-hik -j2
```

产物是 `build-hik/ball_chassis.*.so` 和 `build-hik/ball_camera.*.so`。`ball_camera` 提供 `HikCamera`，由 `tools/run_collector.sh` 启动时使用。

`BALL_WITH_HIKROBOT=ON` 只能在 Linux aarch64 上配置。MVS 的 `.so` 位于 `io/hikrobot/lib/arm64`，启动脚本会自动把它加入 `LD_LIBRARY_PATH`，手动 `python3 -m tasks.ball_collect.run` 时要自己设置：

```bash
export LD_LIBRARY_PATH="$PWD/io/hikrobot/lib/arm64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$PWD/build-hik:$PWD"
```

### 2.3 其它目标

```bash
# 相机采图和视频抽帧工具
cmake -S . -B build-hik -DBALL_WITH_HIKROBOT=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-hik -j2

# 只有决策演示和麦克纳姆解算，不生成 Python 绑定
cmake -S . -B build-collector -DBALL_BUILD_CAPTURE=OFF
cmake --build build-collector -j2

# AprilTag 位姿工具
cmake -S . -B build-tags -DBALL_BUILD_CAPTURE=OFF -DBALL_BUILD_APRILTAG_PNP=ON \
  -DBALL_WITH_HIKROBOT=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-tags --target apriltag_pnp -j2
```

C26 固件的编译和烧录见 [firmware/openrf1/README.md](firmware/openrf1/README.md)。

### 2.4 编译选项

| 选项 | 默认 | 作用 |
| --- | --- | --- |
| `BALL_BUILD_CAPTURE` | ON | 相机采图与视频抽帧工具 `ball_capture` |
| `BALL_BUILD_RUNTIME` | OFF | Python 运动学绑定 `ball_chassis`，采球入口必需 |
| `BALL_WITH_HIKROBOT` | OFF | 海康 MVS 驱动，仅 Linux aarch64 |
| `BALL_BUILD_YOLO_CAMERA` | OFF | Python 相机模块 `ball_camera`，依赖 `BALL_WITH_HIKROBOT` |
| `BALL_BUILD_APRILTAG_PNP` | OFF | AprilTag 位姿工具 `apriltag_pnp` |

`-DPython3_EXECUTABLE` 指向哪个解释器，`.so` 就只能被哪个解释器导入。用虚拟环境时先激活再执行 cmake，或把它写成虚拟环境里的 python 绝对路径。

### 2.5 验证编译

```bash
# C++ 单元测试
ctest --test-dir build-collector --output-on-failure

# Python 绑定可导入
PYTHONPATH=build-collector python3 -c "import ball_chassis; print(ball_chassis.Mecanum(0.03, 0.30, 0.20))"

# 图片回放跑两帧，确认整条链路
PYTHONPATH=build-collector python3 -m tasks.ball_collect.run --images test/picture/*.jpg --frames 2

# 决策演示与麦克纳姆解算，预期四轮依次为 -4、4、4、-4 rad/s
./build-collector/ball_collector --mecanum 0.05 0.30 0.20 0 0.20 0
```

## 3. 运行

`tools/run_collector.sh` 会自动设置 `PYTHONPATH`（构建目录与项目根）和 `LD_LIBRARY_PATH`（海康 SDK），因此优先用它启动。使用其他构建目录或解释器时传入环境变量：

```bash
BALL_COLLECTOR_BUILD_DIR="$PWD/build-collector" BALL_COLLECTOR_PYTHON=python3 tools/run_collector.sh --help
```

### 3.1 图片回放

```bash
# 单球跟随
tools/run_collector.sh --images test/picture/*.jpg --vision onnx-ground --follow-ball
# 完整巡线与推送
tools/run_collector.sh --images test/picture/*.jpg --vision onnx-ground
```

用 `build-collector` 而不是 `build-hik` 时：

```bash
BALL_COLLECTOR_BUILD_DIR="$PWD/build-collector" \
  tools/run_collector.sh --images test/picture/*.jpg --vision onnx-ground --follow-ball
```

### 3.2 相机预演

只计算速度，不下发轮速。`--frames` 处理指定帧数后退出，省略时持续运行，Ctrl+C 停止：

```bash
tools/run_collector.sh --serial DA6415777 --frames 60
tools/run_collector.sh --serial DA6415777 --vision onnx-ground --follow-ball
```

曝光和增益默认取配置值，可临时覆盖：

```bash
tools/run_collector.sh --serial DA6415777 --exposure-ms 20 --gain 8
```

### 3.3 实车

先架空核对四轮轮序，再落地。实车参数用 `configs/collector.rock4d.json`：

```bash
# 单球跟随
tools/run_collector.sh --serial DA6415777 --drive --config configs/collector.rock4d.json --follow-ball
# 完整巡线与推送
tools/run_collector.sh --serial DA6415777 --drive --config configs/collector.rock4d.json
```

候选固件改用 `collect1` 协议，默认串口为 `/dev/ttyS4`：

```bash
tools/run_collector.sh --serial DA6415777 --drive --protocol collect1 --config /path/to/vehicle.json
python3 tools/check_openrf1_uart.py          # 只查询
python3 tools/check_openrf1_uart.py --jog A  # 架空时点动一个通道
```

`--drive` 会校验 `drive_calibrated` 和 `c26_watchdog_verified`，`configs/collector.json` 里这两项是 `false`，直接拿来驱动会报错退出，这是有意设计。

### 3.4 参数速查

| 参数 | 作用 |
| --- | --- |
| `--images` | 用图片回放，不能与 `--drive` 同时使用 |
| `--serial` | 海康相机序列号 |
| `--frames` | 处理帧数后退出 |
| `--vision` | 覆盖配置的识球方案，`hsv-diameter` 或 `onnx-ground` |
| `--calibration` | 相机内参和外参，默认 `configs/hikrobot_DA6415777.yaml` |
| `--config` | 场地或实车 JSON，默认 `configs/collector.json` |
| `--drive` | 启用实车轮速和编码器反馈 |
| `--protocol` | 默认 `c26`，候选固件用 `collect1` |
| `--port` | 串口设备，C26 默认 `ch340`，COLLECT1 默认 `/dev/ttyS4` |
| `--follow-ball` | 只跟随单球，省略时跑完整巡线与推送 |
| `--exposure-ms`、`--gain` | 覆盖配置的手动曝光时间和增益 |
| `--threads` | ONNX 推理线程数 |
| `--ros-debug` | 发布 ROS 2 调试话题，可与 `--drive` 同时使用 |
| `--output` | 把每帧 JSON 写入文件，文件不能已存在；省略时输出到终端 |

## 4. ROS 2 搭桥

### 4.1 首次环境准备

板上安装的是 ROS 2 Lyrical。采球程序的 Python 必须能导入 `rclpy`，并且与编译 `build-hik` 时使用的解释器一致，所以用带系统包访问权限的虚拟环境：

```bash
source /opt/ros/lyrical/setup.bash
sudo apt install "ros-${ROS_DISTRO}-foxglove-bridge"
python3 -m venv --system-site-packages .venv-ros
. .venv-ros/bin/activate
python -m pip install numpy opencv-contrib-python-headless onnxruntime
python -c "import rclpy, geometry_msgs.msg, sensor_msgs.msg"
```

`ros-${ROS_DISTRO}-foxglove-bridge` 依赖 `ROS_DISTRO` 环境变量，必须先 source；已装过可跳过。编译 `build-hik` 时也要在这个虚拟环境里执行，否则 `.so` 的版本对不上：

```bash
. .venv-ros/bin/activate
cmake -S . -B build-hik -DBALL_BUILD_CAPTURE=OFF -DBALL_BUILD_RUNTIME=ON \
  -DBALL_WITH_HIKROBOT=ON -DBALL_BUILD_YOLO_CAMERA=ON \
  -DPython3_EXECUTABLE="$(command -v python)"
cmake --build build-hik -j2
```

### 4.2 启动

终端 A 启动 bridge，8765 端口把 ROS 2 话题转成 WebSocket：

```bash
source /opt/ros/lyrical/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765
```

终端 B 进入项目根目录，按用途三选一：

```bash
source /opt/ros/lyrical/setup.bash
. .venv-ros/bin/activate
cd /path/to/RM-ball-sweeper

# 1. 图片回放，不接相机和串口，改完代码先验证调试话题
tools/run_collector.sh --images test/picture/*.jpg --vision onnx-ground --follow-ball --ros-debug

# 2. 相机预演，去掉 --follow-ball 可预演带墙标的完整流程
tools/run_collector.sh --serial DA6415777 --config configs/collector_debug.json --follow-ball

# 3. 实车同时调试，使用已验收的实车配置
tools/run_collector.sh --serial DA6415777 --drive --config configs/collector.rock4d.json --ros-debug
```

第 1、3 种由 `--ros-debug` 打开发布：程序合并 `configs/collector_debug.json` 里的 `debug_ros2` 默认值并把 `enable` 置为 true，其余参数仍以 `--config` 指定的文件为准。第 2 种由 `configs/collector_debug.json` 自身的 `debug_ros2.enable` 打开。

没有 ROS 环境时 `RosDebug` 会抛 `RuntimeError`，提示需要 source `/opt/ros/<发行版>/setup.bash`。

### 4.3 Foxglove 连接

在 Mac 的 Foxglove 选择 Foxglove WebSocket，填 `ws://ROCK4D_IP:8765`。参见 [Foxglove ROS 2 连接说明](https://docs.foxglove.dev/docs/getting-started/frameworks/ros2)。

话题统一前缀 `/ball_collect_debug/`，节点名为 `ball_collect_debug`：

| 话题 | 面板与内容 |
| --- | --- |
| `image/compressed` | Image，检测框、任务阶段、运动方向和速度、C26 指令、YOLO 帧率 |
| `detector_ms`、`yolo_fps`、`loop_hz` | Plot 的 `.data` |
| `velocity_preview` | Plot 的 `.twist.linear.x`、`.twist.linear.y`、`.twist.angular.z` |
| `status` | Raw Messages 的 `.data`，完整状态 JSON |

`image/compressed` 用 Best Effort、depth 1 的 QoS。图像面板空白时先把该话题的可靠性改成 Best Effort。只有存在订阅者时程序才编码 JPEG，未打开 Foxglove 时不额外占用 CPU。

## 5. 调试运行

### 5.1 话题检查

另开终端 source 同一份 ROS 环境。图片回放模式同样适用，不需要相机和车：

```bash
source /opt/ros/lyrical/setup.bash

# 节点和话题是否起来
ros2 node list                                  # 应出现 /ball_collect_debug
ros2 topic list | grep ball_collect_debug

# 一帧完整状态，看 phase、reason、velocity、wheels、balls_m、tag_pose
ros2 topic echo /ball_collect_debug/status --once

# 实际频率：图像低于 image_hz、loop_hz 低于预期说明主循环被阻塞
ros2 topic hz /ball_collect_debug/loop_hz
ros2 topic hz /ball_collect_debug/detector_ms
ros2 topic hz /ball_collect_debug/image/compressed --qos-reliability best_effort
```

### 5.2 在线调参

不用重启，修改在后续帧生效，重启后从 JSON 重新读取。越界的值会被拒绝并打印原因：`image_hz` 允许 0.5–15，`jpeg_quality` 允许 25–95，`yolo_confidence` 和 `yolo_nms_iou` 允许 0.01–1.0：

```bash
ros2 param list /ball_collect_debug
ros2 param set /ball_collect_debug yolo_confidence 0.40
ros2 param set /ball_collect_debug yolo_nms_iou 0.60
ros2 param set /ball_collect_debug image_hz 2.0
ros2 param set /ball_collect_debug jpeg_quality 50
```

跟随速度、墙标尺寸和相机标定不在参数面板里，改 JSON 后重启进程。

### 5.3 录包与回放

```bash
mkdir -p bags
ros2 bag record -o bags/debug-01 \
  /ball_collect_debug/status /ball_collect_debug/velocity_preview \
  /ball_collect_debug/detector_ms /ball_collect_debug/yolo_fps \
  /ball_collect_debug/loop_hz

ros2 bag info bags/debug-01
ros2 bag play bags/debug-01
```

回放前先停掉采球程序，否则同名话题上会同时出现两个发布者。需要回看画面时把 `/ball_collect_debug/image/compressed` 加进录制列表，并先把 `image_hz` 降到 2 以内。

### 5.4 状态字段

`status` 每帧一行 JSON，排查顺序通常是 `phase` → `reason` → `velocity` → `wheels`：

| 字段 | 含义 |
| --- | --- |
| `phase`、`reason` | 任务阶段和本帧决策原因，异常先看这两项 |
| `balls_m` | 球心在车体系的前向、左向坐标（米） |
| `tag_pose` | 墙标位姿，无墙标时为 `null` |
| `velocity`、`wheels` | 车体速度与限幅后的四轮角速度 |
| `factory_car_preview` | 预演时换算出的 C26 指令 |
| `c26_command_sent` | 实车已收到控制板应答的指令 |
| `encoder_abcd`、`encoder_sample` | 原始编码器计数与控制板采样号 |
| `heading_rad` | 墙标或编码器估计的航向 |
| `releases` | 已完成的投放流程数 |
| `frame_age_ms` | 驱动收到图像到发送轮速的时间，图片回放为 `null` |
| `loss_elapsed_s` | 丢球后渐进减速已进行的时间 |

图片回放和预演输出到终端；加 `--output run.jsonl` 后只写文件，终端保留启动日志。

### 5.5 常见问题

| 现象 | 检查 |
| --- | --- |
| `ModuleNotFoundError: ball_chassis` | 未编译 `BALL_BUILD_RUNTIME=ON`，或 `PYTHONPATH` 未包含构建目录 |
| `ModuleNotFoundError: ball_camera` | 未用 `BALL_WITH_HIKROBOT=ON -DBALL_BUILD_YOLO_CAMERA=ON` 编译，或拿 x86 构建目录在 aarch64 板端用 |
| 导入 `.so` 报 undefined symbol / 版本不匹配 | `.so` 与当前 Python 版本不符，删构建目录用同一解释器重编 |
| `RuntimeError: ROS 2 调试需要 source ...` | 未 source ROS 环境，或 venv 没带 `--system-site-packages` |
| Foxglove 无图像 | 话题 QoS 不是 Best Effort，或没有订阅者（不编码） |
| `frame_age_ms` 持续偏大 | 检测耗时接近或超过固件约 500 ms 的停车时限，减少 `--threads` 或降低出图频率；单独测速用 `python tasks/ball_detect/detect_cpu.py --profile floor-roi` |
| 实车模式直接退出并提示 `drive_calibrated` | 实车配置未标定验收，先架空核对轮序和计数 |
| `cmdOk` 缺失或 `$ENC` 超时 | 检查 CH340 / UART 接线、供电和固件版本，先用 `tools/check_openrf1_uart.py` 验证链路 |
