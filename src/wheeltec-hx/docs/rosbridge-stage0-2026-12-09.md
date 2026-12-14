# 无文档动态对接：阶段0检查及已有成果核对

检查日期：2026-12-09（Asia/Shanghai）。依据：当前 `src/提示词.txt`。本次仅执行本机只读检查，没有连接远端、启动机器人节点或发送控制请求。

结论：**环境未就绪，阶段0未通过，停止阶段1–4。** 方法论和真实场景两层结论均为“尚未验证”，不能据此判定技术不可行。

## 本次实际检查

| 检查项 | 实际命令/工具与结果 | 判定 |
| --- | --- | --- |
| 主机与 Python | Python `platform.platform()`：`Windows-10-10.0.26300-SP0`；`sys.executable`：`C:\Users\thunderobot\AppData\Local\Programs\Python\Python311\python.exe` | 当前执行主机是 Windows 客户端，不能套用提示词“运行在完整ROS服务端”的前提 |
| ROS 工具 | `Get-Command ros2,roscore,rosnode,rostopic,python,python3,wsl -ErrorAction SilentlyContinue` 只找到 python、python3、wsl；`Get-ChildItem Env:ROS*` 无输出；Python `importlib.util.find_spec`：`rospy=False, rclpy=False` | 当前进程没有可用ROS命令/客户端库，未能列出实际ROS节点和话题；不证明整台电脑任何位置均未安装ROS |
| roslibpy | Python `importlib.util.find_spec('roslibpy')` 为 True；`importlib.metadata.version('roslibpy')` 为 `2.1.0` | 仅安装可用，连通性未验证 |
| 本地监听 | `Get-NetTCPConnection -State Listen -ErrorAction Stop` 报错：`Exception calling "ProcessRecord" with "1" argument(s): "无法从客户端中访问 CIM 资源。"` | 未取得监听清单；不能称没有监听，也不能确认rosbridge实际端口 |
| WSL补充检查 | `wsl --list --quiet` 返回退出码1；输出含 `Wsl/E_ACCESSDENIED`（其余中文受编码影响不可读） | 未能枚举WSL；未尝试启动或修改发行版。此项不是提示词的必要条件，不影响已有ROS基线缺失的结论 |
| 端点配置 | 读取 `wheeltec-hx/robots.json`：`ws://192.168.1.100:9090` | 仅配置值，非当前现场确认；未把9090当作真实监听端口，未向该地址探测 |
| 自省与连接 | 无已确认的真实ROS服务端/rosbridge地址，未执行连接及话题列表调用 | 实际自省服务清单未知，roslibpy连通性未验证 |

没有实施修复动作：当前缺少已确认的服务端环境；安装库、猜测地址或修改本机设置无法替代现场ROS基线。本次也未运行离线测试来替代实机验证。

## 已有成果与尚缺内容

已确认存在 `wheeltec-hx/README.md`、`docs/onboarding.md`、`docs/architecture.md`、`explain.yaml`、`robots.json`、`src/core/features/robot/wheeltec_03/`、`resource/model/wheeltec_03/` 和 `test/`。这是既有离线客户端及模型资源。文档中的“19项测试通过”属于历史记录，本次未重跑，不是当前实机证据。本次在该项目文件清单及文档中未找到阶段0–4完整现场原始调用报告。

### 示例5a：`scripts/introspection_probe.py`

静态核对发现，它是探测草稿，尚不满足提示词完整交付要求：

- `probe_topic`、`probe_service`、`probe_action` 仅打印发现/类型/字段信息，没有实际订阅话题、调用测试服务、发送测试动作目标及逐层结构比对。
- `_CAP_VERBS` 写死自省服务后缀，`_pick` 使用固定候选返回键，`print_field_tree` 使用固定 `type` 键；不能声称不写死自省服务名或返回字段名。
- 本机 `inspect.getsource(roslibpy.Ros.get_services)` 的实际输出显示：该库内部直接使用 `/rosapi/services`、`rosapi/Services` 并读取 `services` 键。因此初次获取服务清单也依赖预设契约，不能声称任意命名空间的完全独立发现。
- 字段树按列表顺序猜字段名和类型，未消费数组长度元数据；缺失嵌套定义时直接返回，没有严格报错。不能据打印结果判定完整递归解析通过。
- 自省命名空间发现仅接受两段路径；动作使用 `/goal`、`/feedback`、`/result` 话题形态，未形成经过实际环境验证的ROS1/ROS2通用动作对接。

以上是源码和本机库实现观察，不是服务器原始返回或实测失败。后续应先明确必需的引导契约，再在实际自省返回上实现并验证适配；仅凭未知JSON的形状不能可靠确定任意字段语义。

### 示例5b：`scripts/verify_wheeltec_03.py`

- 文件已声明话题名/类型来自离线源码阅读，尚非阶段3发现值；不能改注释冒充现场确认。
- 固定订阅离线期望类型；`reconcile` 结果未用于阻止不匹配的订阅，也未通过消息定义自省取得字段结构并逐层比对。
- TF只打印最新帧前三条变换，未满足打印每条变换的要求；未收到目标消息或对账失败也可能返回0，因此退出码不能作为通过证据。
- 静态变换收不到时输出的latch解释是代码中的预设提示，不是本次实际观察的原因。

## 继续条件与顺序

需在用户可确认的真实ROS服务端环境中执行，并明确实际rosbridge地址、端口、TLS配置及只读访问条件。无需提供密码或购买服务。

1. 先重新完成阶段0：按实际ROS版本列节点和话题，确认rosbridge进程及配置端口，取得实际自省能力清单，并在服务端本机通过roslibpy连接、取到话题列表，保存命令与原始输出。
2. 阶段0全部通过后，才在独立测试工作空间进入阶段1；不要修改真实机器人工作空间。阶段2只用自省结果发现测试资源，服务/动作操作只针对独立测试节点。
3. 按当前授权约束，真实机器人仅做已运行资源的发现与只读订阅；未运行时报告缺口，不擅自启动或重启节点。保存原始返回后再完善两份独立示例，并按提示词条件执行交叉校验。

本报告是阶段0受阻交付与续办索引，不是阶段1–4验证报告或两份示例的验收证明。
