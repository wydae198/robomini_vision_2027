# Robomini 2027 · 能量机关算法考核

独立 Python 工程。仿真分支仅用于本机隔离的 Gazebo 场景，USB 相机分支仅预览和测量。未连接电控固件，不改变比赛手动方案。

## 题 1 至 3　图像、相机与位姿

测试环境为 Ubuntu 24.04、Python 3.12、NumPy 1.26.4 和 OpenCV 4.6.0。可用系统包 python3-opencv、python3-numpy。以下命令在工程代码目录运行。

```bash
/usr/bin/python3 -m unittest -v
/usr/bin/python3 camera.py sample/blue.png --config sample/sim.json --headless --save runs/result.png
/usr/bin/python3 camera.py 0
```

第三条命令需要实际相机和桌面。可将 0 改为设备号或视频路径。按 Esc 或 q 退出，红方加 --side red。绿色 PENDING 表示四灯待激活，黄色 ACTIVE 表示两灯已激活。完全遮挡或丢失一对灯条时可能混淆。

默认不对未知相机输出米制位置。--config 指定相机参数，格式见 sample/sim.json。size 为宽高，K 为像素内参，dist 为 OpenCV 畸变向量，span_m 为相对灯条中心距，offset_right_forward_up_m 为从转轴到相机的右、前、上偏移。要求两轴平行，分辨率必须匹配。示例只适用仿真相机。HUD 给出相机系位置、重投影误差及当前局部几何转角，正值朝左或向上。旋转向量按图像极角排序，面内方向有 90° 对称性。

## 题 4　Gazebo 仿真

平台参考 https://github.com/tianze-dev/robomini_sim/tree/7cb65610682e4e8ed74bf958864138d2b225c704 。按平台说明准备 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、ros_gz_bridge，构建平台插件和 ros2_ws。以下两终端的 SIM 均替换为平台根目录，在两端执行相同初始化。

```bash
export SIM=/path/to/robomini_sim
source /opt/ros/jazzy/setup.bash
source "$SIM/ros2_ws/install/setup.bash"
export ROBOMINI_SIM_ROOT="$SIM" ROS_DOMAIN_ID=127 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

终端一启动独立蓝方仿真。确保该域内只有仿真节点。终端二在工程目录运行本项目。

```bash
# 终端一
ros2 launch robomini_sim sim.launch.py partition:=rm27private render_backend:=cpu 2>&1 | tee launch.log
# 终端二，默认只读，预览完按 Esc 退出
/usr/bin/python3 sim_node.py --preview --out runs/preview
# 终端二，仿真自动模式
/usr/bin/python3 sim_node.py --sim --preview --out runs/round1
```

无桌面时去掉 --preview。--record 按标称 60 Hz 保存 MJPG，--limit 120 限制采集帧数。录像速度不代表墙钟速度。每轮更换输出目录，避免覆盖旧记录。平台在大机关完成后会循环，观察到第四条阶段完成日志后按 Ctrl+C 停止两端。节点不读取裁判状态，不调用跳关服务。命令仅发往仿真接口。

每帧记录时间、待激活与已激活数量、反馈和目标角（rad）、模式、累计仿真发球数、估计角速度（rad/s）。模式 2 时保存对应画面。时间为图像仿真时刻，状态反馈取最近一次，非硬件同步。

## 核验与来源

```bash
/usr/bin/python3 verify_run.py ../技术文档/验证记录/裁判与发射日志.txt
```

新运行可将路径换为终端一的 launch.log。按五个不同靶、分值增量及自动阶段完成行核对，允许重试。阶段最后一条命中的 mode 可能已经切换到下一阶段。首轮日志摘自 launcher_node 和 rune_referee，未把平台得分折算成考核等级。

仿真模型、接口和 sample/blue.png 来源于上述公开平台及本机运行，许可见 sample/SIM_LICENSE.txt。本工程独立实现视觉处理与控制。四阶段测试对应 Git 3d4849a，后续加入预览计数、录制和离线复核，不改变控制逻辑。
