# 庐山派与 2027Robot 直线靠近试跑

## 一条命令连接相机和底盘

用两根 USB 数据线，把 2027Robot 的 STM32 和带摄像头的 **2 号庐山派**同时接到运行 ROS 2 Humble 的电脑。关闭 CanMV IDE 的设备连接。把整个 `canmv_approach` 目录放入 2027Robot 的 `src/`，安装依赖 `sudo apt install python3-serial`，在已配置 Humble 的工作空间运行 `colcon build` 和 `source install/setup.bash`。

```bash
ros2 run canmv_approach run_camera --color red \
  --camera-forward 0.10 --camera-left 0.00 --front-offset 0.35
```

三个安装尺寸单位是米，示例值要换成实测值。程序启动 2027Robot 的底盘 launch，按 CanMV 的 USB ID 选串口，把包内识别脚本临时发给板子，并加载包内 2 号板标定 JSON。它读取连续三条稳定的识别结果，锁定一个停车点。默认只预览，空地测试并确认目标方向正确后加 `--execute`，执行一次短距离靠近。底盘已启动时加 `--robot-running`。连接多块 CanMV 时，用 `--camera-port` 指定 2 号板的串口。换蓝箱用 `--color blue`。

相机数据只用于生成这一次目标，行驶中由里程计收尾。若车或方块移动，重新运行取目标。
  
## 手动调试相机端

用 CanMV IDE 在 2 号板运行外层文件夹里的 `red_cube_canmv.py`。保持相机固定、水平、朝前，选择红箱或蓝箱。停车时复制一整行最新的 `CAMERA_POSE`，并保持车和箱子不动，直到上位机读到初始里程计。

## ROS 2 Humble 上位机

把本目录 `canmv_approach` 放入 2027Robot 工作空间的 `src/`，执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select canmv_approach
source install/setup.bash
```

按平时方式启动底盘，并确认收到 `/mecanum_drive_controller/odometry`。从 `base_link` 量相机光心的前向、左向偏移和车头前缘的前向距离，以下数字和相机输出都是示例，试跑前换成实测值。

```bash
ros2 run canmv_approach approach \
  "CAMERA_POSE Red X=30.0 Y=-15.0 Z=1025.0 mm yaw=8.0 pitch=-3.0 tilt=8.5 deg" \
  --camera-forward 0.10 --camera-left 0.00 --front-offset 0.35
```

默认只预览。RViz 固定坐标系选 `odom`，添加 PointStamped 显示并选择 `/canmv/approach_goal`。确认方向和距离后，退出预览，在车仍处于识别时位置的前提下，用同样参数加 `--execute` 执行。如果车移动过，先重新取一条相机坐标。

方向用麦轮前进和横移实现，车头不主动转动。相机有水平偏角时可传 `--camera-yaw`（向左为正，单位度）。相机有明显俯仰或侧倾时，先调平。默认速度上限 0.10 m/s，行程上限 1 m。停车点按箱子的水平半对角线预留空间，因此正对箱面时会多留约 7 cm。到点、里程计断更或车头偏转过大时结束。试跑时保持前方空旷，现场保留急停，并避免其他节点同时向底盘发布速度。
