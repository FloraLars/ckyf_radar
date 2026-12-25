# 三路相机场地外参标定

标定库由 hik_camera 的 Qt 预览窗口调用。启动前核对 main.yaml、aux0.yaml、aux1.yaml 的内参和畸变参数是否对应实际取流分辨率。config/keypoints.txt 沿用旧项目的六个场地点，每行按 X Y Z 排列，单位为米。场地发生变化时先更新点表。

```zsh
cd ~/ckyf_radar
./build.sh camera
source install/Camera_ws/setup.zsh
ros2 launch hik_camera cameras.launch.py debug:=on_debug detect:=false
```

1. 首次标定按 main、aux0、aux1 的顺序进行。点选预览窗口后按 C 冻结当前帧。其他相机进程可继续运行。
2. 按下拉框显示的场地坐标，在图中左键点对应位置。滚轮缩放，右键撤销。看不见的点可跳过。选择至少四个分散的点，尽量选齐六个并覆盖不同高度。
3. 求解后比较绿色选点与黄色重投影点，检查像素误差和相机位置是否合理。点序错误或点过于集中都可能造成误定位。确认保存后程序备份并更新 hik_camera/config/ 中该相机的 YAML 文件。
4. 首次保存主相机时关闭联动。副相机保存时根据文件里的主相机位姿计算 relative_to_main。只有三台相机相对位置保持固定且已完成同一场地标定时，才适合在重标主相机时联动更新副相机。

采用 OpenCV 约定，场地点转换为相机坐标的公式为 X_cam = R * X_field + t。相机在场地中的位置为 -Rᵀ * t。此处不求相机与激光雷达之间的外参。
