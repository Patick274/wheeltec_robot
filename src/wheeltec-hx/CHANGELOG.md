# CHANGELOG

## 0.1.1（2026-12-14）

- 话题表二次离线复读机器人侧源码（PHM/src，核对 11-10 之后的改动），
  三处实质更新，**仍待真机自省核实**：
  - 相机换代（12-07）：/image_raw/compressed 退役 →
    `/usb_cam/image_rect`（去畸变）+ `/usb_cam/image_raw`（原始鱼眼），
    raw sensor_msgs/Image 无压缩变体——订阅走 rosbridge png 压缩，
    族 `_worker` 新增 compression 透传，`parse_camera` 按 format
    分派 jpeg/png。
  - 速度通道（12-09）：/cmd_vel 归 twist_mux 独占输出 → 上行速度
    指令改发 `/cmd_vel_nav`（优先级 10，手柄 teleop 100 抢占）。
  - /lift 扩员：订阅补 `/lift/busy`、`/lift/base_motion_permitted`
    （联锁可见性）；指令补 `lift_home`（home_to_lower_limit，12-10
    受监督收回）、`lift_reset_fault`、`lift_reference_here`、
    `lift_recover_to_lower_limit`、`lift_update_speed_zones`（12-03
    速度区热更新）。
- `verify_wheeltec_03.py` 对账面同步：话题期望表加新五项（含 /imu、
  /cmd_vel、/cmd_vel_nav），新增 /lift 服务类型对账段。
- explain.yaml、docs/onboarding.md 同步（twist_mux 独占输出、相机
  raw 带宽纪律、待核实清单加 rosbridge png 压缩实测项）。

## 0.1.0（2026-11-10）

- 初始搭建：仿制 jdyw-hx 机型包架构的精简 CLI 客户端，落地于
  `PHM/src/wheeltec-hx/`。
- 机型包 `wheeltec_03`（轮式升降机器人）接入：话题表/指令表/parser/
  解帧/机型自报全套；模型资源（7×STL + URDF）复制自机器人侧
  `wheeltec_robot` 包。
- 话题/指令表来源：机器人侧 catkin 工作空间离线阅读（PHM/src，
  `turn_on_wheeltec_robot` + `kinco_lift_control` + `usb_cam`），
  **待真机自省核实**（docs/onboarding.md §二）。
- 交付提示词.txt 方法论的两份示例脚本：`scripts/introspection_probe.py`
  （5a 通用无资料探测）、`scripts/verify_wheeltec_03.py`（5b 实机对账）。
- 测试：机型契约机械校验 + parser/decode 纯数据测试（无需 ROS/真机）。
