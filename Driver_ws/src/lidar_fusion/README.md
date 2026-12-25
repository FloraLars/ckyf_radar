# 主相机与雷达融合定位

这是由 hik_camera 主相机进程调用的 C++ 库。订阅、推理和融合在原有单线程循环内运行。无需额外启动融合节点。

## 数据流

- Lidar_ws 完成定位、动态点云筛选和聚类。订阅 /livox/lidar_cluster，要求 sensor_msgs/msg/PointCloud2，rm_frame，小端 FLOAT32 xyz，单位米。每个点代表一辆车的候选聚类中心。请勿输入原始点云。
- 主相机用 projection 将车框底边中点投影到场地网格。输入一个框对应一条 Observation，包含原框下标、BoT-SORT ID、装甲板类别、综合置信度和投影点。
- 保留场内有效点。主路推理后再次处理点云回调，在按时间排序的共享指针队列中选择最接近图像取出时间的点云。main.yaml 的 lidar_sync 默认最多 10 帧、最长 500 ms、帧差上限 80 ms。时钟回退清空队列。选中的空帧、无效点云或无合适时间匹配时输出空数组。两端须使用同一 ROS 时钟。
- 在水平面用 1.5 米门限构建候选。先最大化匹配数量，再最小化总代价。彩色代价为 2 × (1 − 置信度) + 6 × 距离 / 1.5。灰色只用剩余点，权重为 1.5 和 3。同一类别每帧最多匹配一次，灰色保留 G 标签，暂不能区分双方同号灰车。没有使用历史轨迹和卡尔曼。
- /radar/main/positions 发布 vision_msgs/msg/Detection3DArray。header 使用图像时间，id 为跟踪 ID，results[0].hypothesis 为装甲板标签和置信度，results[0].pose.pose.position 为匹配的雷达中心。没有估算朝向或尺寸。无匹配时发空数组。默认 rm_frame，blue:=true 时三路输出坐标按 (28-x,15-y,z) 镜像，主路标为 uwb_blue。

## 测试

在仓库根目录执行

```zsh
./build.sh driver --packages-select lidar_fusion
./build.sh camera
ctest --test-dir build/Driver_ws/lidar_fusion --output-on-failure
source install/Camera_ws/setup.zsh
ros2 run hik_camera check_projection main 2736 1824
```

实机需要先完成相机场地标定和雷达场地配准。在不同终端分别启动雷达与相机。

```zsh
source ~/livox_ros_driver2/install/setup.zsh
source install/Lidar_ws/setup.zsh
ros2 launch rm2026_lidar_launch run.launch.py
```

```zsh
source install/Camera_ws/setup.zsh
ros2 launch hik_camera cameras.launch.py debug:=on_debug detect:=true armor:=true
```

另开终端查看输入和输出。

```zsh
source install/Camera_ws/setup.zsh
ros2 topic echo /livox/lidar_cluster --once --no-arr
ros2 topic echo /radar/main/positions --once
```
