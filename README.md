# indooruav_simulate

`indooruav_simulate` 是 IndoorUavInspection2 的地铁巡检仿真功能包。它在 Gazebo Classic 中启动搭载模拟 Livox MID360 的 Solo 无人机，通过 PX4 SITL 和 MAVROS 接入飞控，并用 WSLg 操控页串联建图、定位、录制和飞行。定位、航点跟踪和巡检状态机由工作空间里的对应 ROS 包提供。

## 功能与组成

| 功能 | 作用 |
|---|---|
| 仿真环境 | [msg_MID360.launch](launch/msg_MID360.launch) 启动 Gazebo 和 PX4 SITL。操控页加载 [地铁场景](worlds/metro_inspection_simple.world)，使用 `models/solo` 和 `models/mid360` 模型。 |
| 飞控与传感器桥接 | [px4.launch](launch/px4.launch) 启动 MAVROS，操控页将速度指令坐标系设为 `LOCAL_NED`。[lidar_transfer.py](scripts/lidar_transfer.py) 把 `/Odometry` 转给 MAVROS 的视觉位姿接口，并将 MAVROS IMU 数据转发到 `/livox/imu`。 |
| 三维建图与定位 | 操控页调用 `indooruav_localize` 建图、保存 PCD，或加载已有 PCD 做重定位。定位成功后，航点录制和跟踪使用 `map` 坐标系下的 `/Odometry_global`。 |
| 航点录制与二维地图 | [sim_waypoint_recorder.launch](launch/sim_waypoint_recorder.launch) 支持新建航线。可手动记录停留点或标记两个巡检分界点，自动录制穿越点。可用所选 PCD 和航线生成二维地图、停留点像素坐标和坐标变换。 |
| 手动飞行与独立跟踪 | [手飞启动配置](launch/metro_sim_controller.launch) 接入仿真控制器，支持起降、点按调速和归零悬停。[独立跟踪启动配置](launch/metro_sim2_waypoint_tracking.launch) 调用 `indooruav_waypoint` 执行所选航线，支持执行、暂停、继续和显式降落。 |
| Core 巡检 | [metro_sim2_core.launch](launch/metro_sim2_core.launch) 接入 Core 状态机和航点跟踪。[仿真桥接](scripts/metro_sim2_core_bridge.py) 处理起飞、末停留点降落、媒体动作回执及任务完成。当前拍照录像使用模拟回执。爬升、巡航和下降的避障模式从共用配置读取，可在操控页分别调整。前两段的避障绕行选项目前按关避障运行。 |

[操控页脚本](scripts/sim_launcher_gui.py) 提供四个操作页和实时日志。[运行模块](scripts/sim_launcher_runtime.py) 管理 ROS Master、仿真时钟和子进程，检查定位和飞控反馈，并让手飞、独立跟踪和 Core 三个控制入口互斥。

## 快速开始

在 Ubuntu1 的 WSLg 终端中运行。现有环境使用 ROS Noetic、Gazebo Classic、PX4 SITL 和 MID360 驱动工作空间。

```bash
cd /home/dio/Project/IndoorUavInspection2/catkin_ws
source /opt/ros/noetic/setup.bash
source /home/dio/Project/MID360/catkin_ws/devel/setup.bash --extend
catkin_make -j3 -l3
source devel/setup.bash --extend
rosrun indooruav_simulate sim_launcher_gui.py
```

首次构建或修改代码后运行 `catkin_make`。已有构建时，加载环境后可直接运行启动器。默认 ROS Master 地址为 `http://127.0.0.1:11311`。在「环境与地图」可单独启动或停止本窗口管理的 Master，也可以复用已有的 Master。

地铁世界的天花板和四面墙在 Gazebo 界面中已锁定，测试障碍物仍可通过移动工具调整。更新锁定功能后，在 Catkin 工作空间重建仿真包并重启 Gazebo。

## 操控页使用流程

1. 在「环境与地图」先启动 ROS Master，或确认已有 Master 显示「外部运行」，再依次启动 Gazebo / PX4 SITL、MAVROS 和雷达 / IMU 桥接。需要新地图时启动建图，保存 PCD 到 `indooruav_localize/map3d`。使用现有地图时选择 `metro_sim2.pcd` 并启动定位。上位机会把所选文件名写入共用的 `indooruav_localize/config/localize.yaml` 的 `localizer.auto_reloc.pcd_name`。等待重定位成功和新鲜的全局里程计。实机使用同一份 YAML 时，下次启动也会读取写入的地图。切换建图和定位时先停止当前节点。
2. 在「录制与二维地图」选择已有航线，或创建新的录制。用停留点标记航线起点和终点。需要分阶段避障时，依次点击「标记爬升结束」「标记车顶巡航结束」。自动录制默认每 3 仿真秒记一个穿越点，保存会结束自动录制。录制器把定位 YAML 中的地图名写为航线的 `map3d_name`。航线 YAML 存在 `indooruav_waypoint/waypoints`，默认为与 `metro_sim2.pcd` 配套的 `fangz1.yaml`。
3. 手飞时，在「手动飞行」启动控制器，显式起飞后点击「启用点按」。方向按钮累加速度，需要悬停时点击「归零悬停」。使用独立跟踪时，在「任务飞行」启动独立跟踪，起飞后点击「执行 / 继续」，结束后显式降落。
4. 执行完整巡检时，在「任务飞行」启动 Core，等状态到 `Await` 后点击「开始任务」。Core 依次执行起飞、巡航和降落，在末停留点附近着地。默认水平、升降和航向角速度上限分别为 `0.35 m/s`、`0.20 m/s`、`10 °/s`。航向角速度可设为 1–30 °/s，启动或重启 Core 或独立跟踪时生效。
5. 确认 PX4 已着地且解除武装后，停止飞行入口和录制器，再依次停止建图或定位、桥接、MAVROS、Gazebo。确认没有其他 ROS 节点连接后，可单独停止本窗口启动的 ROS Master。进程日志和地图坐标变换写入项目的 `outputs/sim_launcher/<会话目录>`。二维地图 PNG 保存到 `indooruav_localize/map2d`，航点像素坐标 `<航线>_pixel.yaml` 保存到 `indooruav_waypoint/waypoints_pixel`。

「任务飞行」实时显示 Core 状态、航段和当前方向的避障结果。水平、升降和航向角速度会记住最后一次有效输入，下次打开上位机时恢复。「开启可视化」按需打开独立 RViz，显示机体点云、红色实时障碍点、橙色记忆点、青色航线走廊和紫色膨胀体。四个避障话题的发布开关由共用配置读取。「因障碍暂停」记录的是触发时的障碍，当前障碍状态需要重新观测。「返航」在 Core 已暂停时可用，沿航线返回首停留点并降落。返航暂停后，「继续」禁用，使用「继续返航」恢复当前目标。返航经过原下降、原车顶巡检和原爬升航段时，依次使用爬升、车顶巡航和下降的避障设置。

「结束巡检」停止 Core 和航点跟踪，并保留本窗口的仿真控制器。飞控已进入自动降落时会继续降落。需要立即停止本窗口启动的整套仿真时，在「环境与地图」选择「直接结束仿真」。ROS Master 可继续用于下一轮仿真。

「任务飞行」从 `indooruav_avoidance/config/spatial_observation.yaml` 读取航段模式、前向和侧向余量、障碍观察距离及记忆确认帧数。启动 Core 使用界面的当前值，并保留仿真专用的雷达来源、外参、超时和停车预算。点击「保存到避障配置」会写回共用 YAML，供后续仿真和实机读取。

使用「只悬停」时，航线须包含两个分界点。仿真点云会等到原始采样时刻的定位 TF 可用再进入避障检测。仿真避障对定位 TF 和航线里程计的微小四元数偏差做归一化，保留原始采样时间戳。仿真单帧处理预算为 0.65 秒。过期点云会丢弃，断流仍会触发 Core 保护暂停。下拉设置在下一次启动 Core 时生效。

启用「只悬停」前，从 `catkin_ws` 使用优化构建重编译避障目标。Gazebo 高负载下，未优化构建可能在首帧观测处理完成前触发保护暂停。

```bash
catkin_make -DINDOORUAV_BUILD_SPATIAL=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo -j3 -l3 spatial_observation_node
```

## 离线回归

按快速开始加载 ROS 和 catkin 环境后，在 `catkin_ws` 运行以下命令。测试覆盖控制入口互斥、ROS 反馈、地图保存保护、录制保护和航线参数。

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -B -m unittest discover -s src/indooruav_simulate/test -p test_sim_launcher_offline.py -v
```

## 地铁 Core 命令行联调

在每个终端加载「快速开始」中的 ROS 环境，并按本机 PX4 安装配置 Gazebo 环境。在同一个 ROS master 下依次启动，分别保留这些终端。若独立航点测试仍在运行，先确认 PX4 已在地面并上锁，再关闭其 `metro_sim2_waypoint_tracking.launch`。两种入口共用跟踪器和控制器的节点名称。默认航线 `fangz1.yaml` 在 `map` 坐标下的首停留点为 `(0.106, 0.060, 2.274) m`。命令行的默认起点和起飞高度取这个点。

命令行启动定位前，在 `indooruav_localize/config/localize.yaml` 将 `localizer.auto_reloc.pcd_name` 设为 `metro_sim2.pcd`。

```bash
roslaunch indooruav_simulate msg_MID360.launch world:="$(rospack find indooruav_simulate)/worlds/metro_inspection_simple.world"
roslaunch indooruav_simulate px4.launch velocity_frame:=LOCAL_NED
rosrun indooruav_simulate lidar_transfer.py
roslaunch indooruav_localize localize.launch
roslaunch indooruav_simulate metro_sim2_core.launch
```

等到适配节点输出 `Bridge ready`。确认 `/slam_reloc_check` 返回 `status: True`，`/Odometry_global` 在 `map` 坐标系下持续更新，MAVROS 已连接、`armed: False`、`landed_state: 1`。状态话题应显示 `Await`。

```bash
rosservice call /slam_reloc_check 'code: true'
rostopic echo -n 1 /Odometry_global
rostopic echo -n 1 /solo_0/mavros/state
rostopic echo -n 1 /solo_0/mavros/extended_state
rostopic echo -n 1 /indooruav_core/state_machine/state
```

确认后在一个终端调用一次 Core 的任务开始服务。

```bash
rosservice call /indooruav_core/state_machine_event/takeoff_command '{}'
```

验收时，`/indooruav_core/state_machine/state` 应依次发布 `CheckBeforeTakeOff`、`TakeOff`、`Cruise`、`Land`、`Await`。默认 YAML 有 19 个记录点，Tracker 按当前全关模式的规则过滤后执行 14 个航点，其中 12 个为停留点。`/Odometry_waypointsid` 应按顺序发布 `1` 至 `12`，仿真桥接记录各停留点的模拟拍照请求和媒体回执。Core 在地图坐标约 `(0.198, -0.738, 2.111) m` 的末停留点请求降落，日志应先出现 `Touchdown confirmed`，随后出现 `Delivered Core event land_complete`。着地以本轮 `Land` 之后 MAVROS 发布的 `landed_state: 1` 与 `armed: False` 为准。

预检失败时 Core 回到 `Await`，排除日志中的原因后可重新启动任务。起飞失败时 Core 留在 `TakeOff`，确认 PX4 已着地上锁后再重启专用入口。自动降落请求超时后 Core 留在 `Land`，继续监视着地和上锁，飞控状态可在 QGC 查看。

## 历史资料

独立 Stage 1、PX4 矩形回归、Stage 2、Stage 3、Hover 和 Clock 实验的源码与历史说明位于 `../99other/docs/避障相关归档文件/`。

<details>
<summary>早期 FAST-LIO 接入笔记</summary>

以下内容记录早期工作空间的安装、模型和 PX4 配置。上方快速开始使用当前地铁仿真环境。

## 功能简介

本功能包实现了以下能力：

- 在 Gazebo 中仿真搭载 Livox Mid-360 激光雷达的 Solo 无人机
- 通过 FAST-LIO 算法实现基于激光雷达的里程计与建图
- 将 FAST-LIO 输出的里程计桥接至 MAVROS，使 PX4 飞控使用激光定位（代替 GPS）
- 支持通过手机地面站（QGC）进行无线监控

---

## 系统依赖

| 依赖项 | 版本要求 |
|---|---|
| Ubuntu | 20.04 |
| ROS | Noetic |
| PX4 Firmware | v1.13+ |
| Gazebo | 11 |
| GCC / G++ | 9.0+ |
| XTDrone | — |

**APT 依赖：**

```bash
sudo apt-get install libgoogle-glog-dev libeigen3-dev libpcl-dev libyaml-cpp-dev
```

---

## 工作空间结构

```
catkin_ws/
└── src/
    ├── indooruav_simulate/              # 本功能包
    │   ├── launch/
    │   │   ├── msg_MID360.launch        # 仿真环境启动
    │   │   └── px4.launch               # MAVROS 启动
    │   ├── models/
    │   │   ├── solo/                    # 无人机模型
    │   │   └── mid360/                  # 激光雷达模型
    │   ├── worlds/
    │   │   └── test_world.world         # 仿真世界
    │   └── scripts/
    │       └── lidar_transfer.py        # 里程计话题桥接节点
    ├── FAST_LIO/                        # FAST-LIO 算法包
    ├── livox_laser_simulation/          # Mid-360 Gazebo 仿真插件
    ├── livox_ros_driver2/               # Livox ROS 驱动
    └── Livox-SDK2/                      # Livox SDK（需 CATKIN_IGNORE）
```

---

## 功能一：基于 Mid-360 的 FAST-LIO 激光定位仿真

在 Gazebo 中搭建搭载 Livox Mid-360 激光雷达的 Solo 无人机仿真环境，通过 FAST-LIO 实现激光里程计，并将定位结果回传至 PX4 飞控，替代 GPS 实现室内自主定位。可通过 QGroundControl（QGC）手机地面站对无人机进行遥控监控。

---

### 步骤一：创建工作空间

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws
catkin_make
```

---

### 步骤二：导入启动文件

将以下两个启动文件复制到 `catkin_ws/src/indooruav_simulate/launch/` 目录：

- `indoor1.launch`（来自 `PX4_Firmware/launch/`）
- `single_vehicle_spawn_xtd.launch`（来自 `PX4_Firmware/launch/`）

**修改 `indoor1.launch`（重命名为 `test_world.launch`）：**

1. **修改世界模型路径：**

    ```xml
    <!-- 修改前 -->
    <arg name="world" default="$(find mavlink_sitl_gazebo)/worlds/indoor1.world"/>
    <!-- 修改后 -->
    <arg name="world" default="$(find indooruav_simulate)/worlds/test_world.world"/>
    ```

2. **修改无人机模型**（将 `iris` 和 `iris_stereo_camera` 替换为 `solo`）

3. **修改包含文件路径：**

    ```xml
    <!-- 修改前 -->
    <include file="$(find px4)/launch/single_vehicle_spawn_xtd.launch">
    <!-- 修改后 -->
    <include file="$(find indooruav_simulate)/launch/single_vehicle_spawn_xtd.launch">
    ```

4. **配置手机地面站通信**（电脑与手机需在同一局域网）：

    ```xml
    <!-- 修改前 -->
    <arg name="gcs_url" value=""/>
    <!-- 修改后（将 IP 替换为实际手机 IP） -->
    <arg name="gcs_url" value="udp://@192.168.1.105:14550"/>
    ```

    > 手机地面站设置：UDP 协议，端口 14550，服务器填写电脑 IP 地址。

**修改 `single_vehicle_spawn_xtd.launch`：**

将 SDF 模型路径修改为工作空间内的绝对路径：

```xml
<!-- 修改前 -->
$(find px4)/Tools/sitl_gazebo/models/$(arg sdf)/$(arg sdf).sdf
<!-- 修改后（根据实际路径修改） -->
/home/<your_username>/catkin_ws/src/indooruav_simulate/models/$(arg sdf)/$(arg sdf).sdf
```

---

### 步骤三：导入模型文件

从 PX4 Firmware 中拷贝所需文件：

| 来源 | 目标 |
|---|---|
| `PX4_Firmware/Tools/sitl_gazebo/models/solo/` | `indooruav_simulate/models/solo/` |
| `PX4_Firmware/Tools/sitl_gazebo/worlds/indoor1.world` | `indooruav_simulate/worlds/test_world.world` |

> 将 `indoor1.world` 重命名为 `test_world.world`。

---

### 步骤四：配置 setup.bash

将 PX4 路径追加到工作空间的 `setup.bash`，使 `roslaunch` 能找到 PX4 相关包：

```bash
echo 'export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:/home/<your_username>/PX4_Firmware:/home/<your_username>/PX4_Firmware/Tools/sitl_gazebo' \
    >> ~/catkin_ws/devel/setup.bash
```

> ⚠️ 每次执行 `catkin_make` 后，`devel/setup.bash` 会被覆盖，需重新执行上述命令。

---

### 步骤五：安装 Mid-360 驱动与仿真插件

#### 1. Livox-SDK2

```bash
cd ~/catkin_ws/src
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2 && mkdir build && cd build
cmake .. && make -j
sudo make install
# 避免被 catkin_make 编译
touch ~/catkin_ws/src/Livox-SDK2/CATKIN_IGNORE
```

> SDK 只需编译安装一次，重建工作空间后无需重新安装。

#### 2. livox_ros_driver2

```bash
cd ~/catkin_ws/src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git
cd livox_ros_driver2
source /opt/ros/noetic/setup.sh
./build.sh ROS1
# 避免被 catkin_make 重复编译
touch ~/catkin_ws/src/livox_ros_driver2/CATKIN_IGNORE
```

> ⚠️ 必须使用 `./build.sh ROS1` 编译，不可使用 `catkin_make`。

#### 3. livox_laser_simulation（Mid-360 Gazebo 插件）

地铁模型使用 [随模型提供的插件](models/mid360/liblivox_laser_simulation.so)。射线跳过同一架 Solo 无人机的机身、旋翼和挂载物碰撞体，继续查找场景目标。重新构建该插件时，先在匹配的 Livox 仿真插件源码副本中应用 [同机回波补丁](models/mid360/ignore_self_returns.patch)，再构建并替换此处的插件。重启 Gazebo 后生效。

```bash
cd ~/catkin_ws/src
git clone https://github.com/fratopa/Mid360_simulation_plugin.git
mv Mid360_simulation_plugin/livox_laser_simulation .
rm -rf Mid360_simulation_plugin

cd ~/catkin_ws
source /opt/ros/noetic/setup.sh
catkin_make --pkg livox_laser_simulation -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```
- **修改**：在CMakeLists.txt顶部加入
```bash
# 默认使用 ROS1，无需手动传入 -DROS_EDITION
if(NOT DEFINED ROS_EDITION)
  set(ROS_EDITION "ROS1")
endif()
```
- 以后直接在工作空间路径catkin_make，无需单独./build.sh ROS1
> 仅需将 `livox_laser_simulation` 文件夹放入 `src`，其余文件可删除。

---

### 步骤六：装载 Mid-360 雷达模型

#### 1. 下载并导入模型资源

参考教程：https://blog.csdn.net/m0_71983702/article/details/140365713

在 `indooruav_simulate/models/` 下创建 `mid360/` 文件夹，并放入以下文件：

```
mid360/
├── mid360.sdf         # 重命名自 Mid360.sdf
├── model.config
└── meshes/            # 来自 livox_mid40/meshes/
```

#### 2. 修改模型文件

**`model.config`**：将所有 `Mid360` 替换为 `mid360`。

**`mid360.sdf`（原 `Mid360.sdf`）**：
- 将所有 `Mid360` 替换为 `mid360`
- 修改 CSV 文件路径为相对路径：
    ```xml
    <csv_file_name>mid360-real-centr.csv</csv_file_name>
    ```
- 修改 mesh 路径为绝对路径（根据实际路径修改）：
    ```xml
    <uri>/home/<your_username>/catkin_ws/src/indooruav_simulate/models/mid360/meshes/livox_mid40.dae</uri>
    <uri>/home/<your_username>/catkin_ws/src/indooruav_simulate/models/mid360/meshes/mid360.dae</uri>
    ```

#### 3. 挂载雷达到无人机

在 `indooruav_simulate/models/solo/solo.sdf` 的 `<model>` 标签内添加：

```xml
<!-- 包含雷达模型，前倾 25°（0.4363 rad） -->
<include>
  <uri>/home/<your_username>/catkin_ws/src/indooruav_simulate/models/mid360</uri>
  <pose>0 0 0.05 0 0.4363 0</pose>
</include>
<joint name="lidar_joint" type="fixed">
  <child>mid360::livox_base</child>
  <parent>base_link</parent>
  <axis>
    <xyz>0 0 1</xyz>
    <limit>
      <upper>0</upper>
      <lower>0</lower>
    </limit>
  </axis>
</joint>
```

#### 4. 调整 IMU 位置

根据 FAST-LIO 外参配置，修改 `solo.sdf` 中的 IMU 位姿：

```xml
<!-- 修改前 -->
<link name='imu_link'>
    <pose>0 0 0 0 0 0</pose>
<!-- 修改后 -->
<link name='imu_link'>
    <pose>-0.016 -0.01829 0.09112 0 0 0</pose>
```

---

### 步骤七：安装并配置 FAST-LIO

参考：https://blog.csdn.net/m0_71983702/article/details/139634206

#### 1. 系统依赖

```bash
sudo apt-get update
sudo apt-get install libgoogle-glog-dev libeigen3-dev libpcl-dev libyaml-cpp-dev
```

#### 2. 升级编译器至 GCC/G++ 9

```bash
sudo add-apt-repository ppa:ubuntu-toolchain-r/test
sudo apt-get update
sudo apt install gcc-9 g++-9
cd /usr/bin
sudo rm gcc g++
sudo ln -s gcc-9 gcc
sudo ln -s g++-9 g++
```

#### 3. 安装 Intel TBB 库

```bash
cd ~
wget https://github.com/uxlfoundation/oneTBB/releases/tag/2019_U8
tar zxvf oneTBB-2019_U8.tar.gz && rm oneTBB-2019_U8.tar.gz
cd oneTBB-2019_U8
cp build/linux.gcc.inc build/linux.gcc-9.inc
# 编辑 linux.gcc-9.inc，将 CPLUS 和 CONLY 修改为 g++-9 和 gcc-9
make compiler=gcc-9 stdver=c++17 tbb_build_prefix=my_tbb_build
```

```bash
sudo mkdir /usr/local/tbb-2019_U8
sudo cp -r include /usr/local/tbb-2019_U8/include
sudo cp -r build/my_tbb_build_release /usr/local/tbb-2019_U8/lib
sudo ln -s /usr/local/tbb-2019_U8/include/tbb /usr/local/include/tbb
sudo ln -s /usr/local/tbb-2019_U8/lib/libtbb.so.2 /usr/local/lib/libtbb.so
sudo ln -s /usr/local/tbb-2019_U8/lib/libtbbmalloc.so.2 /usr/local/lib/libtbbmalloc.so
sudo ln -s /usr/local/tbb-2019_U8/lib/libtbbmalloc_proxy.so.2 /usr/local/lib/libtbbmalloc_proxy.so
echo 'export LD_LIBRARY_PATH=/usr/local/tbb-2019_U8/lib:$LD_LIBRARY_PATH' >> ~/.bashrc
source ~/.bashrc
```

#### 4. 下载并修改 FAST-LIO

```bash
cd ~/catkin_ws/src
git clone https://github.com/hku-mars/FAST_LIO.git
cd FAST_LIO/include && rm -rf ikd-Tree
git clone https://github.com/hku-mars/ikd-Tree.git
```

> `ikd-Tree` 目录下只保留 `ikd_Tree.cpp`、`ikd_Tree.h`、`README.md` 三个文件。

**修改 `package.xml` 和 `CMakeLists.txt`**：将所有 `livox_ros_driver` 依赖替换为 `livox_ros_driver2`。

**修改 `FAST_LIO/launch/mapping_mid360.launch`**：

```xml
<param name="use_sim_time" value="true"/>
```

**修改 `FAST_LIO/config/mid360.yaml`**：

```yaml
extrinsic_T: [ 0.016, 0.01829, -0.04112 ]
extrinsic_R: [ 0.9063,  0, 0.4226,
               0,       1,    0,
               -0.4226,  0,  0.9063 ]
```

---

### 步骤八：配置激光定位

#### 1. 修改 livox_points_plugin

重写 `livox_laser_simulation/src/livox_points_plugin.cpp` 和对应头文件，实现同时发布 `PointCloud`、`PointCloud2`、`CustomMsg` 三种话题，且 `CustomMsg` 格式与 `livox_ros_driver2` 兼容。

参考：https://github.com/17113712297/livox_laser_simulation

#### 2. 配置 PX4 使用激光定位

修改 PX4 EKF2 参数，切换定位源为视觉/雷达里程计：

```bash
gedit ~/PX4_Firmware/build/px4_sitl_default/etc/init.d-posix/rcS
```

```bash
# 注释掉 GPS 定位
#param set EKF2_AID_MASK 1
# 启用视觉/雷达里程计定位
param set EKF2_AID_MASK 24

# 注释掉气压计高度
#param set EKF2_HGT_MODE 0
# 启用视觉高度
param set EKF2_HGT_MODE 3
```

每次修改参数后，重启仿真前需清除历史参数：

```bash
rm ~/.ros/eeprom/parameters*
rm -rf ~/.ros/sitl*
```

#### 3. 里程计桥接节点

在 `indooruav_simulate/scripts/lidar_transfer.py` 中实现节点，将 FAST-LIO 发布的 `/Odometry`（`nav_msgs/Odometry`）转发为 MAVROS 所需的 `/mavros/vision_pose/pose`（`geometry_msgs/PoseStamped`）。

赋予执行权限：

```bash
chmod +x scripts/lidar_transfer.py
```

---

### 旧版 QGC 联调记录

旧版一键入口 `fastlio_bringup.launch` 属于早期工作空间。当前地铁仿真请使用上方的快速开始。

启动后，打开手机上的 **QGroundControl（QGC）**，确认以下内容：

- 无人机连接成功，状态栏显示已连接
- 飞行模式可正常切换（如 Stabilized、Position 等）
- 可通过遥控器或 QGC 对无人机进行遥控操作

> 手机与电脑需在同一局域网下，QGC 设置：UDP 协议，端口 14550，服务器填写电脑 IP 地址。

---

## 话题说明

| 话题 | 类型 | 说明 |
|---|---|---|
| `/livox/lidar` | `sensor_msgs/PointCloud2` | 激光雷达点云 |
| `/livox/lidar` (CustomMsg) | `livox_ros_driver2/CustomMsg` | FAST-LIO 订阅的点云话题 |
| `/solo_0/mavros/imu/data` | `sensor_msgs/Imu` | IMU 数据 |
| `/Odometry` | `nav_msgs/Odometry` | FAST-LIO 输出的里程计 |
| `/mavros/vision_pose/pose` | `geometry_msgs/PoseStamped` | 送入 PX4 的视觉位姿 |

---

## 注意事项

- **路径**：所有包含绝对路径的文件（`solo.sdf`、`mid360.sdf`、`single_vehicle_spawn_xtd.launch` 等）在迁移到新环境时需要手动修改路径。
- **setup.bash**：每次 `catkin_make` 后需重新向 `devel/setup.bash` 追加 PX4 路径。
- **livox_ros_driver2**：只能用 `./build.sh ROS1` 编译，不可纳入 `catkin_make`。
- **Livox-SDK2**：只需安装一次，无需重复编译。
- **EKF2 参数**：修改 `rcS` 后，每次重启仿真前务必删除 `~/.ros/eeprom/parameters*` 和 `~/.ros/sitl*`。
- **局域网通信**：使用手机地面站时，手机与运行仿真的电脑需在同一局域网下。

</details>
