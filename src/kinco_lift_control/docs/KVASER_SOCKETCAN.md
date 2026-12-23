# Kvaser兼容转换器接入Jetson（2026-10-19）

## 2026-12-22 CAN 会话失效与 USB 整改

现场日志记录 Kvaser 位于 `1-2.2.4`，Flydigi 接收器位于 `1-2.2.3.4`。二者共享 `1-2.2` 子树。15:45 出现 Kvaser TX URB -32，后续同树 cp210x 也出现 URB -32。16:02 虚拟重插时 USB 配置请求返回 -110，最终实际物理拔插后恢复。Linux USB 错误码说明这些是 USB 传输异常与超时，单靠错误码无法区分固件、线缆、Hub 或供电原因。[Linux USB 错误码](https://docs.kernel.org/6.18/driver-api/usb/error-codes.html)

### 软件优先的现场验证顺序

按用户确认的顺序，先部署和验证软件复联功能，保留目前的 USB 插口作为对照基线。整机停稳且升降柱具备可靠支撑时，验证 CAN 断开、退避、链路恢复、新会话及重新 RB 授权。软件验证通过后，再进行下面的 USB 分线及稳定性复测。

### 后续硬件整改与确认

1. 在整机已停止且升降柱具有可靠支撑的情况下，将 Kvaser USB 插到 Jetson 的另一个独立上游端口，手柄接收器留在原 Hub。底盘 CP210x 串口也优先避开存在反复断连的手柄 Hub。不同下游插口仍可能共享同一上游 Hub，须核对实际路径。
2. 在 Jetson 的工作区执行以下只读检查。诊断程序直接报告 can0 对应的 USB 路径、共享 Hub、运行时电源状态及近期开断事件。

   ```bash
   cd ~/wheeltec_robot
   lsusb -t
   python3 src/kinco_lift_control/scripts/diagnose_can.py --interface can0 --recent-events
   ip -details -statistics link show can0
   ```

3. 先在停稳态观察并执行手柄连接、断开、重连测试，记录内核错误及 `/lift/status`。分线完成的判据是 USB 上游路径分离，反复连接手柄时 Kvaser 和底盘串口保持正常收发。若 Kvaser 独立接入后仍有 -32/-110，检查其数据线、供电及兼容适配器固件/驱动，联系供应商核对 Linux ARM64 支持。

### 软件恢复行为

- CAN 启动自检新增独占只读 SDO 探测。有 `can0` 且处于 UP 状态时，仍须取得 FD125 实际响应。
- 运行中遇到 USB/SocketCAN 发送失败、接收错误或 SDO 超时，原会话立即失效，撤销底盘许可、升降授权和参考，并尽力停车。底盘及升降服务保留。旧状态字只作为历史值，`feedback_valid=false`、`drive_enabled=null` 表示实际反馈未知。
- 软件每隔 1、2、4、8、16、30 秒退避探测。新 SocketCAN 套接字沿用独占锁，丢弃旧接收队列，等待旧 SDO 回复静默后验证新反馈。对于本进程此前接管的轴，如果复联后仍使能或未停稳，只补发原快速停止指令并等待实际失能停稳。新会话号撤销全部旧运动状态。
- 链路恢复后 `connected=true`、`can_reconnect_pending=true`。已压下限位且停稳、失能、无驱动故障和标定核验通过时，重新按 RB 或启动一次 `quick_home.launch` 可确认新参考并执行新操作。悬空参考丢失需重新取得可信的物理参考。驱动器真实故障需要明确排查及人工复位。
- 如果 USB 设备配置仍超时，程序继续退避并保持运动锁定。Linux 的 CAN `restart-ms` 仅针对 CAN 控制器 bus-off，无法恢复 USB 设备配置超时。[Linux SocketCAN 文档](https://docs.kernel.org/networking/can.html)
- 每次丢链/复联尝试及新会话记录到服务账户的 `~/.ros/log/phm_lift/exit.jsonl`（设置 ROS_LOG_DIR 时使用其下 phm_lift）。配合 `field_check.py record --kernel` 与 `audit --exit-log` 对齐内核事件。

若复联后仍有驱动器 `2602=0x1000` 等错误字，先确认实际停稳、失能及机械条件，再通过原有故障复位流程处理。不要反复在运动中执行 USB unbind/bind、网卡 down/up 或整个 Hub 重启。物理链路恢复后，正常情况下无需再次重启整套 ROS 服务。

当前程序使用通用SocketCAN，不能仅凭商品写Kvaser就推断使用Windows DLL，
也不需要为了商品名字改写FD125的CANopen运动报文。

## 已在当前Windows电脑读到的事实

- USB设备报告名称：Kvaser Leaf Light v2。
- VID/PID：0BFD:0120。
- Windows问题码：28。
- DriverInfPath和Service为空：未安装匹配的Windows驱动。
- 第三方AP311板可以报告兼容设备的名字；上述结果不证明它是原厂设备，
  也不证明其固件完整实现Linux驱动需要的协议。
- 当前不需要为了Jetson使用而在Windows装驱动或刷机。

## 1. 先只接USB，在Jetson读取身份

先把本包最新改动同步到Jetson。假设工作区是~/PHM，以下命令在Jetson终端执行：

```bash
uname -r
lsusb -d 0bfd:0120
ip -details link show
python3 ~/PHM/src/kinco_lift_control/scripts/diagnose_can.py --interface can0
```

diagnose_can.py无需ROS和第三方Python库，只读采集USB/驱动/接口状态。
它不打开CAN套接字、不发送CAN帧、不加载模块或修改网络。
--json输出完整可复制报告；USB序列号不采集。

- USB能列出但没有CAN接口：进入第2步。
- 已有can0：先确认它属于这个USB适配器，进入第3步。
- 只有can1：可以使用can1，不强制改名；后续命令和启动参数保持一致。
- USB都没有：检查连接和线缆，再看dmesg；不是修改运动代码能解决的问题。
- 只有ttyUSB或厂商CANlib通道，不等于已具备SocketCAN。

## 2. 没有CAN接口时，检查候选内核驱动

对于报告Kvaser USB身份的设备，先检查当前内核的kvaser_usb支持；
第三方固件能否真正兼容，需要以绑定结果和后续通信实测为准。

```bash
modinfo kvaser_usb
sudo modprobe can_raw
sudo modprobe kvaser_usb
ip -details link show
sudo dmesg | tail -n 60
```

加载模块不会替你设置波特率或驱动电机。
USB驱动通常能够自动加载，已有接口时不必重复操作。

- Module not found：当前Jetson内核可能没有该模块，或支持为内建；
  先结合接口/dmesg判断，缺少支持时需要与uname -r一致的内核配置/模块。
- 模块可加载但没有接口：检查dmesg、USB VID/PID和绑定结果。
  不要用“加载成功”代替兼容验证。
- 出现can0：说明形成了SocketCAN接口，仍需配置和读取FD125。
- 明确的固件协议错误/USB超时：把诊断报告交给卖家，要求给出
  在Linux ARM64、对应Jetson内核上验证过的接入方法和固件版本。

不要给Kvaser兼容固件照抄sudo modprobe gs_usb；
gs_usb对应另一类协议，包括此前讨论的candleLight。
也不要未经确认把厂商CANlib驱动、内核SocketCAN驱动和多个程序同时用于同一设备。

## 3. 确认接口后配置500kbit/s

以下只适用于已经确认属于升降转换器的can0。操作前关闭KS3和其他控制程序。
若底盘也使用CAN，应先区分两个适配器，不能按编号猜测。

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000 restart-ms 0
sudo ip link set can0 up
ip -details -statistics link show can0
python3 ~/PHM/src/kinco_lift_control/scripts/diagnose_can.py --interface can0
```

FD125站号和波特率在KS3/拨码中按手册设置，本程序不替你修改。
不要为排障随意改成CAN FD。程序使用经典CAN的11位标识符。

诊断ready只代表接口已启用、状态可用、波特率一致，不代表电机控制成功。
没有接总线时也可能显示ERROR-ACTIVE；真正通信要看下一步SDO应答。
BUS-OFF/ERROR-PASSIVE时检查总线、终端和位速率，不自动反复重启。

## 4. 接驱动器，先只读

按已核对接线连接CAN_H/L/GND与FD125 X1A，核对两端120Ω终端，
确认驱动器供电、站号1和500kbit/s正确，保持motion_enabled=false。

```bash
cd ~/PHM
python3 src/kinco_lift_control/scripts/probe_drive.py --interface can0 --node-id 1
```

若接口名为can1或实际站号不是1，修改参数。
这个工具只发送SDO读取，不使能、不写参数、不执行升降。
读到6041、6063、606C、60FD、2601、2602、1001、6060才说明本包与驱动器建立了对应通信。
2601/2602是FD1X5手册表10-1/10-2(印刷页108-109)的Unsigned16错误状态位掩码:
2601 bit0(0x0001)=扩展错误(细节看2602);2602 bit12(0x1000)=CAN总线中断(EMCY 0x8100),
2602 bit1(0x0002)=固件内部软件看门狗(0x6010),与CAN监督无关。
节点保护超时(100C×100D内无RTR)且6007=1时报0x8100;总线通讯超时另有0x81FF。
注意:驱动器guard计时器从上次RTR起持续累计——重新武装100C前必须先6007=0,
等guard流确认后再6007=1,否则写入瞬间立即误报(2026-10-28 candump实证)。
EMCY帧格式(表9-24):byte0-1=错误码,byte2=1001,byte4-5=2601,byte6-7=2602。
1001/1003是补充只读诊断,须先核对固件支持;对象不支持会SDO中止并使会话失效,
只在probe这类独立无运动会话中使用,不能混入活动控制循环。
如超时，先检查供电、接线、波特率、站号和其他主站。

## 5. 再启动ROS只读节点

新增诊断脚本后，在Jetson重新编译，以更新catkin安装入口：

```bash
source /opt/ros/noetic/setup.bash
cd ~/PHM
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3
source devel/setup.bash
roslaunch kinco_lift_control lift.launch can_interface:=can0 node_id:=1
```

运行方式与之前相同。真实运动还需要标定、方向与上下限位验证，
不能因适配器识别成功就开放motion_enabled。

## 本次代码调整

- 保留SocketCAN及全部运动门禁，不改成Kvaser厂商API。
- 新增scripts/diagnose_can.py及src/kinco_lift/diagnostics.py。
- 接口打开失败时给出诊断脚本提示。
- 更新README和explain.yaml中的当前固件、驱动及操作步骤。
- docs中的旧PDF未重导出；其中candleLight专用驱动步骤由本指南替代。

## 需要反馈的最少信息

```bash
uname -r
python3 ~/PHM/src/kinco_lift_control/scripts/diagnose_can.py --interface can0 --json
sudo dmesg | tail -n 60
```

不需要提供密码，也不需要为了采集USB身份给电机通电。
