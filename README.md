# FAST-Calib TS Fisheye Extension

本项目基于 [hku-mars/FAST-Calib](https://github.com/hku-mars/FAST-Calib)，面向四目约 200 度视场角鱼眼相机与 Livox Mid360 的外参标定需求，在原版 FAST-Calib 中加入 Triple-Sphere（TS）鱼眼相机模型。

当前程序一次标定一个相机与 LiDAR 的外参。四路相机可分别运行，也可以在相机间外参足够准确时，标定 cam0 后通过刚体变换推导其他相机外参。

原始论文： [FAST-Calib: LiDAR-Camera Extrinsic Calibration in One Second](https://www.arxiv.org/pdf/2507.17210)

## 1. 主要改进

相对原版针孔相机流程，本项目做了以下改造：

1. 加入 Triple-Sphere 鱼眼相机的正投影和反投影。
2. 使用原始 1280x1080 鱼眼图，不进行针孔矫正，不损失鱼眼视场。
3. ArUco 标定板位姿改为 TS 反投影、`solvePnP` 初值和 Ceres 像素重投影精化。
4. 固定 TS 内参，只优化标定板的 6 自由度位姿。
5. 枚举四个 LiDAR 圆心的 24 种排列，降低对称标定板导致的对应关系翻转。
6. 多场景标定对 3 个场景、12 对圆心执行联合刚体求解。
7. 使用 TS 模型直接将 LiDAR 点投影到原始鱼眼图，生成彩色点云。
8. 支持 cam0-cam3 四套 TS 内参和各自的 LiDAR 距离滤波范围。
9. 输出 FAST-LIVO2 可直接读取的 `Rcl` 和 `Pcl`。

LiDAR 端的平面、边缘和圆孔提取主体保持原版 FAST-Calib 逻辑。

## 2. 标定流程

```text
原始鱼眼图
  -> ArUco 角点检测
  -> TS 像素反投影
  -> solvePnP 初值
  -> Ceres TS 像素误差精化
  -> 相机坐标系四个圆孔中心

LiDAR rosbag
  -> 距离滤波
  -> 标定板平面、边缘和圆孔提取
  -> LiDAR 坐标系四个圆孔中心

两组圆心
  -> 24 种对应关系搜索
  -> SVD 刚体变换
  -> T_cam_lidar
  -> TS 彩色点云和 FAST-LIVO2 外参
```

最终外参定义为：

```text
p_cam = Rcl * p_lidar + Pcl
```

即输出的是 `T_cam_lidar`，`Pcl` 的单位为米。

## 3. 环境与依赖

推荐环境：

- Ubuntu 20.04
- ROS Noetic
- OpenCV 4
- PCL 1.10
- Ceres Solver
- Eigen3
- Livox ROS Driver

常用系统依赖：

```bash
sudo apt update
sudo apt install libceres-dev libopencv-dev libpcl-dev
sudo apt install ros-noetic-cv-bridge ros-noetic-image-transport
sudo apt install ros-noetic-pcl-ros ros-noetic-pcl-conversions
```

Livox 点云使用 `livox_ros_driver/CustomMsg` 时，还需要在同一 catkin 工作空间中安装并编译 Livox ROS Driver。

## 4. 编译

```bash
mkdir -p ~/fast-calib_ws/src
cd ~/fast-calib_ws/src
git clone https://git.huanshizhineng.com:8090/omnisense/orbvi_public/fast-calib.git FAST-Calib
cd ..
source /opt/ros/noetic/setup.bash
catkin_make --pkg fast_calib
source devel/setup.bash
```

如果整个工作空间第一次编译，也可以直接运行：

```bash
catkin_make
```

## 5. 四路相机约定

| 相机 | 原始鱼眼话题 | 方向 |
|---|---|---|
| cam0 | `/rk_cam/3/mjpeg` | 前 |
| cam1 | `/rk_cam/2/mjpeg` | 右 |
| cam2 | `/rk_cam/4/mjpeg` | 后 |
| cam3 | `/rk_cam/5/mjpeg` | 左 |

LiDAR 默认话题为：

```text
/livox/lidar
```

运行参数位于 `config/qr_params.yaml`。文件中包含四套 TS 内参和各相机对应的点云距离滤波范围。

`camera_name: auto` 会从 `bag_path` 或 `image_path` 的文件名中识别 `cam0`、`cam1`、`cam2` 或 `cam3`。因此建议使用以下命名格式：

```text
cam0_scene1.bag
cam0_scene1.jpg
```

也可以将 `camera_name` 显式设置为 `cam0`。

注意：根目录的 `camera_config.yaml` 保存四相机 TS 内参和相机间 `Twc`，但 FAST-Calib 标定节点不会直接读取该文件。实际运行参数来自 `config/qr_params.yaml`。

## 6. 采集标定数据

标定程序读取：

- 一个包含 LiDAR 点云的 rosbag；
- 同一静止场景下的一张原始鱼眼 JPG。

必须使用与 TS 内参匹配的原始 1280x1080 图像，不得裁剪、缩放、旋转或先做针孔矫正。

项目提供了采集脚本：

```bash
cd ~/fast-calib_ws/src/FAST-Calib
python3 record_calib_data_fisheye.py \
  --camera cam0 \
  --name cam0_scene1 \
  --duration 5 \
  --out calib_data
```

脚本会：

1. 将 `/livox/lidar` 连续录制到 `cam0_scene1.bag`；
2. 从 cam0 图像话题抓取最新一帧，保存为 `cam0_scene1.jpg`；
3. 自动识别 `sensor_msgs/Image` 或 `sensor_msgs/CompressedImage`。

为了进行多场景联合标定，应改变标定板位置和朝向，采集至少 3 个静止场景：

```text
calib_data/
  cam0_scene1.bag
  cam0_scene1.jpg
  cam0_scene2.bag
  cam0_scene2.jpg
  cam0_scene3.bag
  cam0_scene3.jpg
```

建议三个场景覆盖不同距离和朝向，避免所有标定板姿态接近平行。

## 7. 运行 cam0 单场景标定

首先修改 `config/qr_params.yaml`：

```yaml
lidar_topic: "/livox/lidar"
bag_path: "$(find fast_calib)/calib_data/cam0_scene1.bag"
image_path: "$(find fast_calib)/calib_data/cam0_scene1.jpg"
output_path: "$(find fast_calib)/output"
camera_name: "auto"
```

运行：

```bash
source ~/fast-calib_ws/devel/setup.bash
roslaunch fast_calib calib.launch rviz:=true
```

结果保存到：

```text
output/cam0_scene1/
  circle_center_record.txt
  single_calib_result.txt
  colored_cloud.pcd
  qr_detect.png
```

分别将输入路径改为 `cam0_scene2` 和 `cam0_scene3`，重复运行两次。

## 8. cam0 三场景联合标定

单场景程序会向 `circle_center_record.txt` 追加结果。为了确保每个场景只取最后一次有效检测，可以按以下方式汇总：

```bash
cd ~/fast-calib_ws/src/FAST-Calib
mkdir -p output/cam0_multi

for scene in 1 2 3; do
  tail -n 3 "output/cam0_scene${scene}/circle_center_record.txt"
done > output/cam0_multi/circle_center_record.txt
```

将 `config/qr_params.yaml` 中的输出目录改为：

```yaml
output_path: "$(find fast_calib)/output/cam0_multi"
```

运行联合标定：

```bash
roslaunch fast_calib multi_calib.launch
```

最终结果位于：

```text
output/cam0_multi/multi_calib_result.txt
```

格式示例：

```yaml
Rcl: [r00, r01, r02,
      r10, r11, r12,
      r20, r21, r22]
Pcl: [tx, ty, tz]
```

## 9. 结果检查

建议同时检查以下内容：

1. 终端中的圆心配准 RMSE；
2. `qr_detect.png` 中标记点是否贴合圆孔中心；
3. `colored_cloud.pcd` 中物体边缘颜色是否对齐；
4. 多场景结果是否比单场景结果稳定；
5. `Rcl` 是否为合法旋转矩阵，`det(Rcl)` 应接近 1。

在当前 Mid360 和标定板数据上，三维圆心 RMSE 达到厘米以内通常可以作为初步可用标准；最终仍应通过彩色点云和下游 LIVO 运行效果验证。

## 10. 接入 FAST-LIVO2

`single_calib_result.txt` 会输出 TS 相机参数和 LiDAR 到相机外参：

```yaml
cam_model: TripleSphere
cam_width: 1280
cam_height: 1080
scale: 1.0
cam_fx: ...
cam_fy: ...
cam_cx: ...
cam_cy: ...
cam_xi: ...
cam_lamda: ...
cam_alpha: ...
cam_b: 0.0
cam_c: 0.0
Rcl: [...]
Pcl: [...]
```

FAST-LIVO2 需要同时支持：

- `TripleSphere` 相机加载；
- TS `world2cam` 和 `cam2world`；
- TS 投影雅可比；
- 原始鱼眼图像输入。

不要将 `Rcl/Pcl` 直接当作相机到 LiDAR 的变换使用，它们表示 LiDAR 到相机。

## 11. cam0 示例数据与复现

为了让其他开发者完整复现，建议发布 cam0 的 3 个 bag，并同时发布对应的 3 张 JPG。只有 bag 没有图像，无法复现鱼眼标定板位姿估计。

示例数据总量约 55 MiB，适合通过以下方式之一发布：

1. Git LFS；
2. GitLab Release 附件；
3. 内部对象存储或文件服务器，并在本节提供下载链接。

不建议把 rosbag 作为普通 Git blob 提交，因为二进制数据会永久增加仓库历史体积，后续替换数据也无法从历史中释放空间。

仓库当前通过 `.gitignore` 排除了 `calib_data/*`。使用 Git LFS 时，需要先调整忽略规则并配置：

```bash
git lfs install
git lfs track "calib_data/*.bag"
git add .gitattributes
git add -f calib_data/cam0_scene*.bag calib_data/cam0_scene*.jpg
```

当前 cam0 示例数据校验和：

```text
bc0ee2cb44070f9050abb50c88b0a4a239dfda6976f071234ac4add6be1afd7c  cam0_scene1.bag
7ed1e5cf0d2a7e2820070d001977f8b6a98b30a93101b17aca3bd325dd4a6846  cam0_scene2.bag
b1b01fa5fd264213653abad7ca50eb10b81c7d966de81a87f69daf1e076bed54  cam0_scene3.bag
06711c0cf48685883b90f8d5238d67ed600228c6a407b7980f3f86d0fec1783c  cam0_scene1.jpg
5ceeb2a243929352de226ea1e77a782f183deb53c5f79272adcfcd15d6428322  cam0_scene2.jpg
d03c7d719cd7ba2038b51f3619016d3cde7207ce179fc35f7ce77b589cb9939f  cam0_scene3.jpg
```

## 12. 已知限制

1. FAST-Calib 一次只处理一路相机，不会同时联合优化四目相机和 LiDAR。
2. TS 内参在运行中保持固定，本程序主要标定 LiDAR-Camera 外参。
3. 多场景程序目前不会自动扫描三个单场景输出目录，需要按第 8 节手动汇总圆心记录。
4. `record_calib_data_fisheye.py` 支持 ROS Image 和 CompressedImage，暂不直接订阅自定义共享内存消息。
5. `camera_config.yaml` 中的 `Twc` 不参与 FAST-Calib 外参求解。

## 13. 主要文件

| 文件 | 作用 |
|---|---|
| `include/TS.h`, `src/TS.cpp` | Triple-Sphere 正投影、反投影和相机模型 |
| `src/qr_detect.hpp` | ArUco 检测、TS PnP 初值和 Ceres 位姿精化 |
| `src/lidar_detect.hpp` | LiDAR 标定板、边缘和圆孔提取 |
| `include/common_lib.h` | 参数加载、圆心对应、TS 上色和结果保存 |
| `src/main.cpp` | 单场景标定主流程 |
| `src/multi_scene.cpp` | 三场景、12 对圆心联合求解 |
| `config/qr_params.yaml` | 实际运行使用的四相机参数与滤波范围 |
| `camera_config.yaml` | 四相机 TS 内参和相机间外参参考 |
| `record_calib_data_fisheye.py` | LiDAR bag 和鱼眼 JPG 采集脚本 |

## 14. 致谢

本项目基于 hku-mars FAST-Calib，并沿用其 LiDAR 标定板检测与外参求解框架。感谢原项目作者及以下相关项目：

- [FAST-Calib](https://github.com/hku-mars/FAST-Calib)
- [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2)
- [velo2cam_calibration](https://github.com/beltransen/velo2cam_calibration)

原项目许可证见 `LICENSE`。
