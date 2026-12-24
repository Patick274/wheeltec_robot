# 轮式升降机 | 室外实验前检查与数据采集

适用 PHM 源码工作区。当前只有离线验证。现场接入设备、操作升降和走行均需另行确认条件与授权。以下命令从 PHM 根目录运行。只有第一节是纯离线检查。

## 1. Jetson 隔离检查

在已备好 ROS Noetic、项目依赖、g++、Python 3、OpenCV、NumPy 和 PyYAML 的 Jetson 上使用。

```bash
bash src/all_control_command/scripts/jetson_offline_check.sh --build
```

脚本先运行控制、导航、相机测试，再把六个包链接到新建的 `~/phm-check-XXXXXXXX` 里构建和安装，核对可执行文件。不启动 ROS master、设备节点或自启服务。省略 `--build` 仅跑测试。记录源码版本、未提交修改、终端输出和跳过项，尤其核对 Linux 进程退出和互斥测试。构建结果不会自动部署。

## 2. 核对控制链

先在执行机构无法动作的条件下核对话题、断流和仲裁。底盘、升降、遥控、双雷达、规划与仲裁配置要使用同一版。检查自启服务，保留一套底盘和升降实例，手柄有信号时独占本机人工控制，键盘待命。导航入口现已统一为叠加层。建图也使用 outdoor_overlay.launch，旧 mapping.launch 仍包含底盘。

**遥控器与键盘的交接**

- 普通图形会话的 `start_all.launch` 同时加载手柄节点和候补键盘。受监督收回的 `keyboard:=false` 默认关闭手柄、候补键盘及平板入口。无界面自启 `start_all_joy.launch` 仍不弹窗口，已有该整栈时如需候补键盘，只在同一 master 的图形终端加 `roslaunch all_control_command keyboard_standby.launch`。自检只检查 CAN、底盘串口、构建和 ROS 进程冲突。接收器可热插拔，无手柄不自动授予服务器控制权。
- 观察 `/joy` 与 `/manual/keyboard_permit`。手柄回中、按键全松也占用控制权，异常帧同样阻止键盘接管。许可时间戳为零时锁定键盘，非零且新鲜才允许。手柄节点定时器停止续发超过 0.15 s 后，键盘也锁定。键盘锁定时 ESC、k 都不能当手柄停止键使用，q 只退出键盘。
- 手柄数据断流超过 0.5 s 且回中补发结束后，才发放键盘许可。被锁时的按键不排队，松开至少 0.5 s 后重新按键。手柄回来立即撤销许可，键盘原有动作发一次停止并清空。交接等待 0.2 s 后手柄须回中再操作。上述均为软件计时，不代表机械停稳。
- 两端需同步更新。旧版键盘和直接向共享话题发送的第三方程序不遵守这套许可。只启动键盘而缺少新版 joy_control 时不会取得许可。单独键盘与合并键盘不要同时启动。该规则只处理手柄和键盘之间的归属。

| 来源 | 路径 | 重点检查 |
|---|---|---|
| 手柄或键盘 | `/cmd_vel_teleop` → twist_mux | 高优先级，显式零速也接管。键盘空闲后不再连续发底盘零速 |
| 平板摇杆 | `/tablet/pulse` → outdoor_guard → `/cmd_vel_nav_checked` | 手柄持续断流且候补许可有效后可显式接管，松手停车 |
| 导航 | `/cmd_vel_planned` → outdoor_guard → `/cmd_vel_nav_checked` → twist_mux | 授权后才接受新目标 |
| HX 上位机 | `/cmd_vel_nav` → outdoor_guard → `/cmd_vel_nav_checked` → twist_mux | 与导航互斥，旧客户端若提示松手后自动恢复，以实际守卫状态为准 |
| 输出 | twist_mux → `/cmd_vel` → 底盘 | 用 `rostopic info /cmd_vel` 核对唯一发布者。其他直接发布者会绕过仲裁 |

- 手柄推杆或扣扳机即连续动作，松手即停；/joy 断流 0.5 s 自动急停并需回中（12-15 已实测关机/拔接收器后 /joy 可靠停更，断链可检测）。无线接收器若出现重发旧值的新硬件行为，不能只看 /joy 频率。RB 使能底盘和升降。第一次 LB 停止并失能升降，底盘当帧停车但保留武装。释放后再次 LB 请求回下限位，回位期间锁定底盘。RB 先中断回位、确认停稳失能，再重新确认并使能。RB 不自动重锚。
- 只读排查时对照 `/joy`、`/manual/joy_result` 和 `/lift/status`。LB 后仍有有效帧，说明 ROS 输入仍在。若出现 `lift_disable rejected`，以驱动器反馈和拒绝原因为准。若出现 `joy_stream timeout`，查接收器、joy_node 和主机日志。
- 受监督收回须满足 `enabled=false`、`drive_enabled=false`、`busy=false`、`frame_confirmed=true`，无故障且底盘停稳。再次 LB 还要求首次失能成功、操纵件回中、停止补发结束。固定差速，A/B/Y不映射。RB和第二次LB自动执行坐标确认，无须按Y。节点重启后计数异常时，暂停收回并独立核实物理位置。不要用重锚绕过检查。
- 试验报告中的 `joy_results` 列出手柄事件，`lift_sessions` 记录各会话的起止计数。跨会话差值可能包含真实运动，不能单独证明原点漂移。
- `/outdoor_guard/state` 启动为 `manual / startup`。导航和 HX 默认均未授权。两项 SetBool 服务为 `/outdoor_guard/arm_navigation` 和 `/outdoor_guard/arm_remote`。任一传 false 都撤销授权。仅在现场允许测试后才可申请对应模式。
- 申请要求人工通道静默超过 0.5 s、有效融合扫描、0.5 s 内的底盘里程计与健康升降反馈、无未结束目标。导航还需 0.6 s 内的目标状态，并在授权后创建新目标。服务拒绝时返回实际守卫状态和原因。10 s 内无首条获准命令即失效。导航和 HX 的试验软件上限为 0.15 m/s 和 0.25 rad/s，按比例缩放，未实测停车距离。
- 手柄推杆、扳机、RB/LB（即使手柄未武装）、手动底盘命令、非零升降方向、重新设定初始位姿、扫描无效、扫描或指令间隔超过 0.30 s、里程计或升降状态断流超过 0.5 s、升降故障及CAN会话变化均会撤销授权并请求零速。导航退出还会请求取消目标，需复查 /move_base/status。信号恢复后不自动续行。人工通道不经过扫描检查。双雷达须各有有效新帧，时间差最多 0.10 s。单侧缺包的整圈不发布，开阔地单侧全无回波也可能中断融合。
- 已有一套基础节点后，可用 `outdoor_overlay.launch` 单独叠加双雷达及建图或定位。默认 `mode:=mapping`。切换前先停止旧叠加层。导航也可直接用 `all_control_command navigation.launch`，两入口执行同一导航启动文件。地图路径必填，启动叠加层不会自动授予运动权限。

### 导航首轮实机测试

1. 先在 Jetson 隔离构建并复测 CAN 复联。确认升降处于低位且停稳，底盘与硬件急停正常。读取 `/lift/status` 确认 `feedback_valid=true`、`connected=true`、`can_reconnect_pending=false` 和 `stop_latched=false`。软件状态不能证明机械停止。
2. 如现场没有地图，先启动 `roslaunch all_control_command outdoor_overlay.launch mode:=mapping`，手动低速建图并保存到现场专用目录。结束建图叠加层后再启动定位。先核实双雷达实测安装方向、已知障碍物在 RViz 中的角度与距离，以及车体轮廓 0.74 × 0.58 m 是否涵盖实际突出部件。
3. 在基础栈已运行且旧建图/导航叠加层已退出时，加载现场地图。

   ```bash
   roslaunch all_control_command navigation.launch map_file:=/实际路径/field.yaml local_planner:=teb
   ```

4. 在 RViz 以 `map` 为 Fixed Frame，使用 2D Pose Estimate 拟合当前位置和朝向。检查地图、融合扫描、机器人轮廓与障碍物重合情况。检查 `/scan1`、`/scan2`、`/scan`、`/odom`、`/lift/status` 持续更新，`/cmd_vel` 只有 `twist_mux` 发布。`rosrun tf tf_echo map base_footprint` 与 `rosrun tf tf_echo base_footprint laser` 均应正常。确认站位和地图一致才继续。AMCL 使用差速模型，全局代价地图为 `map`，局部为 `odom_combined`。融合扫描无逐点运动补偿。
5. 启动现场记录 `python3 src/turn_on_wheeltec_robot/scripts/field_check.py record --seconds 60 --kernel`。人工通道空闲后申请导航授权，观察守卫是否返回成功及当前原因。

   ```bash
   rosservice call /outdoor_guard/arm_navigation "data: true"
   rostopic echo /outdoor_guard/state
   ```

6. 授权后 10 秒内，用 RViz 2D Nav Goal 提交一个附近、已知无遮挡的短距离目标。TEB 与 DWA 的首轮速度上限均为 0.15 m/s、0.25 rad/s。每轮只发一个新目标，完成或取消后再次授权。可用 `rosservice call /outdoor_guard/arm_navigation "data: false"` 撤销授权。原 `send_mark.py` 会重复巡航/重试，首轮入口不自动启动它。
7. 单点直行、转向、到点停车均通过后，再分开测试障碍绕行、手柄接管、导航取消，以及雷达、里程计和 CAN 异常。通信断流试验须由现场人员在低速和可控条件下开展。恢复数据后应保持 `manual`，旧目标不能自动恢复。对照记录确认零速、取消与真实停车情况。

自带控制台可用 `roslaunch turn_on_wheeltec_robot rviz_nav_console.launch local_planner:=teb`，DWA 时同步改为 `dwa`。它显示路径和记录航点，2D Nav Goal 会发送实际目标，航点 YAML 本身不执行巡航。

## 3. 分项记录与回看

在已获授权的现场会话中另开终端，仅订阅已有 ROS 话题。每个 bag 记录一次事件，前后留足观察时间。建议每种情况独立重复三次。

```bash
python3 src/turn_on_wheeltec_robot/scripts/field_check.py record --seconds 60
```

默认写入 `~/phm_trials/年月日_时分秒/trial.bag`，时长参数 1–600 秒。可用 `--dir` 指定父目录。默认记录手柄、双路及融合扫描、速度链、里程计、升降状态与许可、守卫、导航状态与取消、TF 和相机信息。带宽与磁盘充足时可加 `--rect` 录去畸变图。检查文件已正常关闭，保留原包。

1. 记录设备版本、操作来源、场地、负载和试次。先分开记录手柄松开、持续推杆、无线休眠、拔出接收器、任一雷达断流和手动接管，核对恢复后是否出现旧指令。
2. 现场人员另行核验整机急停、断连、上下限位、制动保持和真实停车距离。地面标尺与固定机位视频要能对应事件和停止位置。单独记录升降方向、限位变化、物理停止和保持情况，底盘里程计不能判定升降停稳。
3. 先看话题质量。能从同步记录确认事件时刻后再传 `--event`，单位为相对包中首条被审计话题记录的秒数。下例 12.4 仅演示格式。没有可靠时间就省略该参数。

```bash
BAG="$HOME/phm_trials/实际目录/trial.bag"
python3 src/turn_on_wheeltec_robot/scripts/field_check.py audit "$BAG"
python3 src/turn_on_wheeltec_robot/scripts/field_check.py audit "$BAG" --event 12.4
```

| 报告项 | 如何解释 |
|---|---|
| missing、start_gap_s、max_gap_s、end_gap_s | 未录到的话题、首尾空档与最大相邻间隔。首尾以监测话题覆盖区间为准，全部同时停更后的空白无法推算。按本次启用的节点核对 |
| nonadvancing_stamp、stamp_outside_200ms | 消息时间戳未递增、超前或滞后超过 0.2 s 的计数。先核对时钟和传输 |
| first_zero_delay_s、nonzero_after_zero_delay_s | 从事件到首次 /cmd_vel 零速、再出现非零命令的时间，二者均以事件为起点。指令静默不能当作已记录到零速 |
| stop.delay_s、stop.travel_m | 从事件到首次持续低速区间起点的时间，以及从事件前最后一个样本累计的平面里程。线速 ≤0.01 m/s 且角速 ≤0.02 rad/s 持续至少 0.5 s |
| null | 未观察到对应事件或证据不足。里程计时间戳异常、事件前未在运动、样本间隔超过 0.2 s 或观察期不足时不推断停稳 |

报告使用接收时刻。它不能证明串口执行、急停触点动作、实际制动距离或后续始终静止。保留视频、测量记录、原包和报告一起复核。

## 4. 鱼眼相机采集与标定

只在相机允许接入且没有其他程序占用设备时使用采集入口。需要图形桌面。使用平整的 10 列 × 7 行方格板，即 9 列 × 6 行内角点。固定相机和镜头设置，移动标定板，避免反光和运动模糊。

```bash
RUN="$HOME/camera_calib_images/run01"
roslaunch usb_cam calibration_capture.launch directory:="$RUN"
# 退出采集后离线计算，参数顺序为内角点行数、列数
rosrun usb_cam calibrate_fisheye.py 6 9 --images "$RUN"
```

- 空格保存 3264×2448 原始 PNG，q 退出。建议采 20–30 张，中心、四边和四角都覆盖，变换远近及倾角，整个棋盘留在画内。至少需要 15 张有效不同视图。日常预览的 960 宽对比图不能替代原图。
- 每五张有效图留一张验证。核对 `candidate.yaml` 的 `train_rms_px`、`validation_files`、`validation_px`，复查误差最大的视角、边缘直线和同一位置的文字细节。候选结果不覆盖现用参数。复算请换目录或给 `--out` 新路径。复核后用 wheeltec_cam.launch 的 `calib_file` 显式指定候选文件。
- `/usb_cam/camera_info` 仅对应 `/usb_cam/image_rect`。默认输出 1024×768，配置水平视场 110°。真实可用视场和清晰度需实拍验证。

### 安装外参

在相机刚性安装件坐标系中实测至少六个不同、非共线、分布尽量宽的参照点，尽量分布在不同深度。记录同一张原始鱼眼图上的对应像素。下列 `pairs.yaml` 需填入实测数据，空表不能求解。

```yaml
parent: camera_mount   # 改为实际刚性父坐标系
size: [3264, 2448]
xyz_m: []              # 每行 [x, y, z]，米
uv_px: []              # 同序每行 [u, v]，原图像素
```

```bash
rosrun usb_cam calibrate_fisheye.py --pairs "$RUN/pairs.yaml" --intrinsics "$RUN/candidate.yaml"
```

输出 `pairs.pose.yaml`。独立检查 `T_parent_optical` 的方向、实测距离、保留参照点投影和 `reprojection_px`，确认后才将 `mount_tf` 字符串传给 wheeltec_cam.launch。默认不发布安装 TF。若相机随升降杆运动，还需单独提供从底盘到活动安装件的动态变换。不能把相机固定在 map 上。

## 2026-12-19 回位、重新使能与退出排查

### 2026-12-22 实机反馈修复

第一次 LB 失能后，实际速度尚未稳定时升降反馈为 `settling`。手柄保留底盘武装，底盘执行仍受实际速度、故障及许可约束。RB/LB 的服务调用由独立线程串行处理，输入监控继续运行。手柄发起回位使用 `/lift/home_from_joy` 和 `/lift/joy_home_lease`，许可中断 0.5 秒后由升降后端停止。键位和独立 `quick_home.launch` 入口保持一致。

默认回位从 50 rpm 起动，每 100 ms 最多增加 25 rpm，目标仍为 100 rpm。原 126 rpm 保护阈值继续立即停机。停稳失能后保留回位互锁，连续至少三次有效反馈且稳定 0.2 秒才记物理参考，最多等待 2 秒。开关短时抖动或速度短时异常会重新计时，严重超速、上限位、坐标异常或驱动故障仍立即停止。对于小幅同向超速和终检超时，若后续同会话参考仍可信且驱动停稳失能，可以按 RB 恢复，也可以重新运行 `quick_home.launch` 进行新一次回位。真实故障仍需排查，不自动写驱动器故障复位。

内核采集改用 `journalctl -f --since now -o json --no-pager _TRANSPORT=kernel`。核对现场 `kernel.stderr` 和 `kernel.jsonl` 是否正常。12 月 22 日的七份历史采集因不支持 `--kernel` 全部为空，因此缺少该批次的 USB 内核事件。

RB 在手柄回中时调用一次 `/lift/prepare_manual`。节点先核验控制权与停稳反馈，再用真实下限位或本次会话已有的可信参考核对坐标。若停稳的手动轴仍由本节点使能，会复核并复用当前使能。重复按键不会反复断开驱动。真实故障、外部使能、上限位、异常坐标或失联会明确拒绝。节点重启后若已经压住下限位且读数匹配，可自动建立参考。悬空且缺少独立参考时禁止自动重锚。

第一次 LB 停止并失能升降。松开再按 LB，程序最多等 3 秒让手动零指令补发结束、底盘停稳。等待中推杆、扣扳机、RB 或断流会取消请求。RB 可中断手柄或独立客户端发起的全程收回。操纵件未回中时只停车，回中后再按 RB。查看 `/manual/joy_result` 的步骤和 `/lift/status` 的反馈。手柄同机订阅 `/lift/manual_state`，会话变更或超过 0.75 秒没有反馈会撤销旧授权。更新后需配套重建手柄程序。

正式 `lift.launch` 增加 Linux 父进程记录退出状态。默认日志目录为 `~/.ros/log/phm_lift/`，设置了 `ROS_LOG_DIR` 时使用该目录下的 `phm_lift/`。使用服务账户的目录。将 `exit.jsonl` 中的 session、PID、Python 异常和 waitpid 原始状态与 roslaunch 日志对照。致命异常另看 `fault.log`。若整个进程组同时被强杀或主机掉电，记录可能不完整。

采集后执行 `python3 src/turn_on_wheeltec_robot/scripts/field_check.py audit 试验目录/trial.bag --exit-log ~/.ros/log/phm_lift/exit.jsonl`。同目录的 `kernel.jsonl` 会自动读取。核对 `timeline` 中的按键、服务耗时、断流、USB/CAN、轴状态与进程事件。仅在 ROS 包时间与主机实时时钟一致时比较先后。缺失记录或无匹配不能排除硬件问题。

## 收回失败与LB断流排查补充

quick_home.launch现为无参数一键入口，自动停车、等待新反馈停稳并失能后请求正式升降服务收回。只读检查使用独立quick_home_check.launch。服务接受后允许最多5秒等待启动帧，随后持续监督，避免旧空闲帧触发误停。

收回入口仍检查底盘停稳。运行期另有可选home_odom_spike_grace_s，默认0，沿用严格规则。非零值最多0.15秒，候选0.1秒须核对实测波形。累计里程计运动超过5mm或角度超过0.01rad仍停止，累计预算仅在持续静止后恢复。该估计不能证明物理停稳，不能修复坐标跳变或CAN失联。

排查LB与USB重连时，可在机器人已运行的环境中只读采集。执行 python3 src/turn_on_wheeltec_robot/scripts/field_check.py record --seconds 60 --kernel 。

同一目录输出trial.bag、kernel.jsonl和kernel.stderr。内核日志权限不足时见stderr，录包继续。LB产生service_begin keyboard_stop、service_begin lift_disable和返回的service_s耗时。将其与/joy停更和内核USB disconnect/reconnect时间对齐，才能判断先后。服务阻塞可以影响控制回调，USB断开需要主机侧证据。不要仅凭震动或dev_ff为空认定原因。

## 5. 平板局域网控制台

### 部署和配对

机器人、平板接入同一可信局域网，关闭该网络的客户端隔离。8088 使用 HTTP，密钥和数据未经传输加密，勿转发到公网。网页无需安装 ROS、RViz 或联网获取资源。不要在多个终端重复启动底盘、CAN 主站或雷达。

1. 将本次全部源码同步到 Jetson 的同一个 catkin 工作区。需要 ROS Noetic 的 tf2_ros、move_base_msgs、actionlib_msgs、sensor_msgs、导航与建图依赖，以及 Python 3 的 PIL、rospkg、yaml。
2. 在工作区根目录先执行 `bash src/all_control_command/scripts/jetson_offline_check.sh --build`。隔离检查通过后，在现场具备停机维护条件时，用 `catkin_make -j2` 构建实际工作区，重新加载 `source devel/setup.bash`。新服务 TabletLift 需要生成代码。不要只复制前端或单个脚本。
3. 部署后由现有用户服务 `wheeltec-joy-robot.service` 调用 `start_joy_robot.sh`，显式传入 `web:=true`。网页异常退出后，roslaunch 在 5 秒后重试，进程重启不恢复控制权。start_all_joy.launch 和常规 start_all.launch 默认包含网页。指定 `web:=false` 可关闭网页。start_all.launch 的 `keyboard:=false` 受监督收回模式默认也关闭网页。
4. 用运行 ROS 的账号执行 `hostname -I` 和 `cat ~/.ros/phm_tablet.key`。若设置 ROS_HOME，密钥与地图均在该目录。平板打开 `http://机器人局域网IP:8088/`，点「连接设备」填入密钥，再点「接管控制」。刷新页面需重新配对。密钥不放在网址中。更换密钥应在维护停机期间操作。
5. 初次验收先隔离执行机构，验证实际控制权、断连、急停、限位、停止反馈，再在净空区域由现场人员监护低速检查方向。界面的停止仅请求停止该页面的动作，不能替代物理急停，也不关闭其他操作者的控制源。

### 操作顺序

- 只走行时先开启雷达。在左下角按住摇杆中心向上或向下拖动以走行，纯左右拖动原地旋转，斜推转弯。回中输出零速，松手结束走行。切换任务前先停稳并关闭单独启动的雷达。手柄左杆前后轴与角速度轴分别按幅度映射，左推为正角速度，右推为负，倒车时角速度符号不变。右杆仍为 0–2 倍倍率。
- 建图时从待机点「开始建图」，同时启动双雷达和 gmapping。浏览器显示与 RViz 共用的 /map、TF、/scan 和 /move_base/GlobalPlanner/plan，未传输 RViz 桌面。支持平移、缩放与全览。等待地图出现再低速走行，停稳后点「结束并保存」。地图存为 `~/.ros/phm_maps/名称/map.yaml` 与 map.pgm。重名拒绝覆盖。若终端已有 /map，网页可保存副本，外部进程由原终端结束。
- 导航时选择已保存的地图与 TEB 或 DWA。先点「设初始位姿」，在已知空白区域从车体所在点向车头方向拖动并确认。核对激光与墙体重合后再选「设目标点」，拖出目标朝向并确认发送。每个目标单独授权，取消后不自动恢复。地图空白像素不能证明车身净空。取消导航只停止任务，结束导航才退出本页启动的导航节点。
- 升降时先停稳底盘。点「使能」选择手动或定位，系统核验下限位或本会话已确认参考。手动按住升降，定位填入伸出量 mm 或顶部总高 m 及速度 mm/s，确认后执行。顶部总高按配置的初始顶部高度换算，使用前核实标定值。软件端点余量、运动超时和速度上限仍生效。切换模式需停稳并确认可靠支撑后单独失能，网页不自动失能、不重锚、不清故障。
- 调参时停稳。底盘速度与候补键盘共用 base_speeds.yaml，平板仍受 0.15 m/s、0.25 rad/s 的室外上限约束，手柄独立。升降需先失能，巡航与接近速度单位为 rpm，上下减速点填距对应端点的剩余毫米数，服务端校验并写回 lift.yaml。
- 同时只有一个网页可接管。手柄有信号时，即使摇杆回中、未按 RB，平板也只读，键盘待命。手柄断流超过 0.5 秒、回中补发结束且手柄仲裁节点持续发出有效许可后，才能点击「接管控制」。许可本身超过 0.15 秒未刷新时平板锁定。手柄重连、有效的本机人工指令或仲裁中断均撤销平板权限。平板行驶和导航与 HX 互斥。网页隐藏、失焦或断流后，应检查实际速度与升降忙状态，必要时使用现场急停。底盘守卫检查 0.30 s 心跳，升降节点独立检查 0.35 s 心跳，超时请求停车并保持使能。软件检查周期不等于机械停车时间。
