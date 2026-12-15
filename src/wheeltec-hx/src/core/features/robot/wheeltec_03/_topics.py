"""wheeltec_03 话题/指令映射表（真实表）。

管道能力词 → ROS 话题名/消息类型/QoS 档（"default"/"sensor_data"/
"transient_local"）。消息类型用 rosidl 规范名 "pkg/msg/Type"
（roslibpy 腿内部转 "pkg/Type"，见族 `_worker.to_rosbridge_type`）。

**本表的信息来源与核实状态**（接入纪律：每条都要说清哪来的、核没核）：
- 话题名/消息类型推导自机器人侧 catkin 工作空间源码（PHM/src，
  2026-11-10 首次离线阅读，**2026-12-14 二次离线复读**）——
  `turn_on_wheeltec_robot/src/wheeltec_robot.cpp`（/PowerVoltage、/odom、
  /imu）、`kinco_lift_control/scripts/lift_node.py`（/lift/*）、
  `turn_on_wheeltec_robot/launch/robot_model_visualization.launch`
  （robot_description、robot_state_publisher → /tf、/tf_static、
  /joint_states）、`usb_cam/launch/wheeltec_cam.launch` +
  `usb_cam/scripts/fisheye_cam.py`（/usb_cam/image_rect、/usb_cam/image_raw）、
  `turn_on_wheeltec_robot/launch/include/base_serial.launch` +
  `wheeltec_joy_control/config/twist_mux.yaml`（twist_mux 仲裁链）。
- **2026-12-14 复读相对首读的三处实质变化**：
  1. 相机链路 12-07 换代：usb_cam_node + image_transport
     （/image_raw/compressed）退役，改为 fisheye_cam 一体节点
     （cv2 直采 + 去畸变）发 **raw** sensor_msgs/Image——不再有压缩
     变体（rospy Publisher 无 image_transport 插件），上位机侧须靠
     rosbridge png 压缩订阅（见 image 管道注释）。
  2. /cmd_vel 12-09 起归 twist_mux 独占输出（手柄 /cmd_vel_teleop
     优先级 100、导航 /cmd_vel_nav 优先级 10）——本链路速度指令
     改发 /cmd_vel_nav，直发 /cmd_vel 会与 mux 输出互相打架。
  3. /lift 服务面扩员：home_to_lower_limit（12-10 受监督收回，
     quick_home 核心）与 update_speed_zones（12-03 速度区热更新）
     新增；reset_fault/reference_here/recover_to_lower_limit 为首读
     遗漏的既有服务，本次补齐。
- **待真机核实**：按 docs/onboarding.md 的自省链路（scripts/
  introspection_probe.py + verify_wheeltec_03.py）在真机上跑一遍，
  逐条核对后把本段的"待核实"标注去掉。这正是提示词.txt 方法论的
  阶段 3 在该项目上的落地。

**机型差异判据**（仿 jdyw-hx 机型包契约）：同名话题在不同机型上可以是
完全不同的数据（/joint_states 的关节集由 URDF 决定），各机型包各自
一份表、互不参照——"改一处要改两处"是正常成本，不是待还的债。
"""

TOPICS: dict[str, dict[str, dict]] = {
    # 图像管道（pipe=image）：
    "image": {
        # 主摄去畸变画面（fisheye_cam 一体节点，ns=usb_cam；12-07 换代，
        # 取代旧 usb_cam_node 的 /image_raw/compressed）。
        # **是 raw sensor_msgs/Image，不是压缩图**——rospy Publisher 没有
        # image_transport 插件，话题本身没有 /compressed 变体。带宽纪律：
        # 1024×768 bgr8 ≈ 2.25MB/帧，原生 ~10fps 直推 rosbridge 会爆
        # （JSON+base64 再膨胀 ~33%）——必须 compression="png"（rosbridge
        # 会把 Image 转成 CompressedImage 形态的 dict 下发，format 类似
        # "bgr8; png compressed bgr8"，解析在 _worker.parse_camera）+
        # queue_length=1 + 节流保最新帧。
        "color": {"topic": "/usb_cam/image_rect",
                  "msg": "sensor_msgs/msg/Image",
                  "qos": "sensor_data",
                  "roslibpy": {"queue_length": 1, "throttle_rate": 200,
                               "compression": "png"}},
        # 未去畸变的原始鱼眼（960 宽降采样预览，launch 默认 publish_raw
        # :=true）——排障/画面对比用，常规显示订 color 即可。
        "color_raw": {"topic": "/usb_cam/image_raw",
                      "msg": "sensor_msgs/msg/Image",
                      "qos": "sensor_data",
                      "roslibpy": {"queue_length": 1, "throttle_rate": 500,
                                   "compression": "png"}},
    },
    "telemetry": {
        # 装配描述（URDF，robot_state_publisher 体系的标准参数话题；
        # ROS1 下由 robot_state_publisher latch 发布——必须 transient_local
        # 语义订阅，否则永远收不到；jdyw-hx 实测 0 字符 vs 21297 字符）。
        "robot_description": {"topic": "/robot_description",
                              "msg": "std_msgs/msg/String",
                              "qos": "transient_local",
                              "rearm_dry_limit": 2},
        # 坐标系变换：静态（latch：base_footprint→base_link、laser 挂载等，
        # 见 robot_model_visualization.launch 的 static_transform_publisher）
        # 与动态（robot_pose_ekf 发 odom_combined→base_footprint 定位链）。
        # start_after：URDF 必须先装配完，TF 才开始接收（jdyw-hx 2026-10-10
        # 用户口径，沿用）。
        "tf_static": {"topic": "/tf_static",
                      "msg": "tf2_msgs/msg/TFMessage",
                      "qos": "transient_local",
                      "start_after": "robot_description",
                      "rearm_dry_limit": 10},
        "tf": {"topic": "/tf",
               "msg": "tf2_msgs/msg/TFMessage",
               "qos": "default",
               "start_after": "robot_description"},
        # 电池电压（设备在线心跳的唯一来源；wheeltec_robot_node 发布）。
        # **绝不节流**——6s 无帧判离线，节流丢帧会假离线（jdyw-hx 实测）。
        "power_voltage": {"topic": "/PowerVoltage",
                          "msg": "std_msgs/msg/Float32",
                          "qos": "default"},
        # 里程计（底盘 twist 线/角速度；wheeltec_robot_node 发布 ~高频，
        # 只用于显示 → 节流到 10Hz）。位姿权威是 TF，odom 只取速度。
        "odom": {"topic": "/odom",
                 "msg": "nav_msgs/msg/Odometry",
                 "qos": "sensor_data",
                 "roslibpy": {"queue_length": 1, "throttle_rate": 100}},
        # IMU（gyro_link 系；显示姿态用，低频节流即可）。
        "imu": {"topic": "/imu",
                "msg": "sensor_msgs/msg/Imu",
                "qos": "sensor_data",
                "roslibpy": {"queue_length": 1, "throttle_rate": 200}},
        # 关节状态（本机型 = 左右轮 continuous 关节，joint_state_publisher
        # 发零位；轮子转速不在这里）。**本机型自己一份词表**——同名话题在
        # 别的机型上可能是 6 轴臂（jdyw_01），互不参照。
        "joint_states": {"topic": "/joint_states",
                         "msg": "sensor_msgs/msg/JointState",
                         "qos": "sensor_data",
                         "roslibpy": {"queue_length": 1,
                                      "throttle_rate": 200}},
        # -- 升降柱（kinco FD125，本机型私有链路）------------------------------
        # 状态全貌（latch JSON 串：busy/位置/速度/限位/报警/会话零点等，
        # 字段集见 lift_node.py publish()；解帧在本包 _decode.py）。
        "lift_status": {"topic": "/lift/status",
                        "msg": "std_msgs/msg/String",
                        "qos": "transient_local",
                        "rearm_dry_limit": 2},
        # 相对下限位零点的绝对伸长（mm）与顶端总高（m）——显示用。
        "lift_position_mm": {"topic": "/lift/position_mm",
                             "msg": "std_msgs/msg/Float64",
                             "qos": "default",
                             "roslibpy": {"queue_length": 1,
                                          "throttle_rate": 200}},
        "lift_top_height_m": {"topic": "/lift/top_height_m",
                              "msg": "std_msgs/msg/Float64",
                              "qos": "default",
                              "roslibpy": {"queue_length": 1,
                                           "throttle_rate": 200}},
        # 忙闲（latch；升降动作进行中=True）。面板据此决定按钮可用态，
        # 不必从 /lift/status JSON 里二次解析。
        "lift_busy": {"topic": "/lift/busy",
                      "msg": "std_msgs/msg/Bool",
                      "qos": "transient_local",
                      "rearm_dry_limit": 2},
        # 升降→底盘运动许可（Bool 展示版，lift 节点每个控制周期发布）。
        # False = 联锁生效中，底盘被机器人侧强制零速——上位机据此提示
        # "为什么发速度车不动"，与 velocity 指令的注释互证。
        # 注：技术握手本体 /lift/base_motion_permit（UInt64 令牌）由底盘
        # 节点消费，上位机不需要订；/joy 手柄心跳同理（掉线保护是
        # 机器人侧 joycontrol 的职责）。
        "lift_base_permitted": {"topic": "/lift/base_motion_permitted",
                                "msg": "std_msgs/msg/Bool",
                                "qos": "default",
                                "roslibpy": {"queue_length": 1,
                                             "throttle_rate": 500}},
    },
}

COMMANDS: dict[str, dict[str, dict]] = {
    # **上行指令表**（本机 → 机器人）。与 TOPICS 平行、不能合并（TOPICS 是
    # 订阅闸门的词汇表）。每行 kind 决定走哪种 ROS 通信：
    # topic → publish / service → call。本机型是 ROS1 机器人，无 action
    # 服务端在案（待真机自省核实；若发现再补族层 send_goal）。
    "telemetry": {
        # 底盘速度——发 /cmd_vel_nav（twist_mux 导航输入，优先级 10）。
        # 12-09 起 /cmd_vel 是 twist_mux 的**独占输出**（手柄
        # /cmd_vel_teleop 优先级 100 + 本通道仲裁后进底盘，见
        # wheeltec_joy_control/config/twist_mux.yaml）——直发 /cmd_vel
        # 会与 mux 输出流互相打架，且丢掉手柄抢占保护。手柄占用摇杆时
        # 本通道被压制，松手 0.5s（mux timeout）后自动恢复接管。
        # zero：看门狗超时回落的安全值。
        # **注意升降联锁**（机器人侧实现，本表只是记录）：底盘节点在升降
        # 未给 /lift/base_motion_permit 时强制零速——上位机发速度≠底盘会动，
        # 动不了先看 /lift/base_motion_permitted（这是安全特性，不是故障）。
        "velocity": {"kind": "topic",
                     "topic": "/cmd_vel_nav",
                     "msg": "geometry_msgs/msg/Twist",
                     "qos": "default",
                     "parts": ["chassis"],
                     "zero": {"linear": {"x": 0.0},
                              "angular": {"z": 0.0}}},
        # -- 升降柱服务（srv 定义见机器人侧 kinco_lift_control/srv/）------------
        # 点动：相对步长 mm（正升负降，幅值受机器人侧 max_jog_mm 限制）。
        "lift_jog": {"kind": "service",
                     "service": "/lift/jog",
                     "srv": "kinco_lift_control/srv/JogLift",
                     "parts": ["lift"]},
        # 绝对高度定位：相对会话下限位零点的 mm。
        "lift_move": {"kind": "service",
                      "service": "/lift/move",
                      "srv": "kinco_lift_control/srv/MoveLift",
                      "parts": ["lift"]},
        # 顶端总高度（米）：伸长量 = (target - initial_top_height) * 1000。
        "lift_move_top_height": {"kind": "service",
                                 "service": "/lift/move_top_height",
                                 "srv": "kinco_lift_control/srv/MoveTopHeight",
                                 "parts": ["lift"]},
        # 使能/禁止（std_srvs/SetBool）。启动默认只读——先要 enable 才能动。
        "lift_enable": {"kind": "service",
                        "service": "/lift/enable",
                        "srv": "std_srvs/srv/SetBool",
                        "parts": ["lift"]},
        # 停止（锁存当前位置）。
        "lift_stop": {"kind": "service",
                      "service": "/lift/stop",
                      "srv": "std_srvs/srv/Trigger",
                      "parts": ["lift"]},
        # 上限位受困脱离（受监督；机器人侧 limit_escape.py 是 ROS 客户端，
        # 需要 lift 节点健康运行）。
        "lift_escape_upper_limit": {"kind": "service",
                                    "service": "/lift/escape_upper_limit",
                                    "srv": "std_srvs/srv/Trigger",
                                    "parts": ["lift"]},
        # 受监督收回下限位（12-10 新增，quick_home 核心；收回全程受 lift
        # 节点监督，是日常收回的**推荐路径**。另有机器人侧应急直连 CAN 的
        # emergency_home.py 绕开 lift 监督，那是现场排障手段，不经上位机）。
        "lift_home": {"kind": "service",
                      "service": "/lift/home_to_lower_limit",
                      "srv": "std_srvs/srv/Trigger",
                      "parts": ["lift"]},
        # 故障复位（清 fault 状态字；复位后需重新 enable 才能动）。
        "lift_reset_fault": {"kind": "service",
                             "service": "/lift/reset_fault",
                             "srv": "std_srvs/srv/Trigger",
                             "parts": ["lift"]},
        # 当前位置设为会话零点（reference）。
        "lift_reference_here": {"kind": "service",
                                "service": "/lift/reference_here",
                                "srv": "std_srvs/srv/Trigger",
                                "parts": ["lift"]},
        # 恢复至下限位（限位异常后的恢复路径；与 home 的区别是面向
        # "限位状态丢失"场景而非日常收回——真机核实语义后精简注释）。
        "lift_recover_to_lower_limit": {"kind": "service",
                                        "service": "/lift/recover_to_lower_limit",
                                        "srv": "std_srvs/srv/Trigger",
                                        "parts": ["lift"]},
        # 速度区热更新（12-03 新增；仅在轴静止且未使能时接受，counts 为
        # 编码器原始计数。请求/响应字段见机器人侧
        # kinco_lift_control/srv/UpdateSpeedZones.srv）。
        "lift_update_speed_zones": {"kind": "service",
                                    "service": "/lift/update_speed_zones",
                                    "srv": "kinco_lift_control/srv/UpdateSpeedZones",
                                    "parts": ["lift"]},
        # 注：/lift 键盘通道（enable_keyboard / confirm_keyboard_coordinates
        # / keyboard_stop + /lift/keyboard_command Int8）是机器人本地前端
        # （手柄 joycontrol、键盘脚本）的内部接口，上位机走上面的 jog/move
        # 服务直达，不接入该通道，避免与本地前端互抢。
    },
}
