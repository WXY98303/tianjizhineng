# Agent 交接说明

**每次修改代码后，都要将本次改动提交到 Git，并向用户报告提交哈希。**

本文件供接手本项目的 agent 使用。工作目录是本文件所在的项目根目录。**仅在修改代码时更新本文件的“最近交接记录”**：记录用户本轮目标、实际改动、验证结果、是否部署到 tianji、未完成事项。没有改动代码（如仅回答问题、生成命令、只读排查）时无需更新本文件；只写已核实的事实，不把计划写成已完成。保留最近的重要记录，旧记录可合并归档，避免文件超过 24 KB 规则上限而被截断。更新时不要覆盖其他 agent 或用户刚写的内容。

## 项目与入口

- ROS 2 Humble 工作区在 `ros2_ws/`；主要包为 `gento_driver`（SDK 桥接）、`gento_control`（运动控制与逆解）、`gento_feedback`、`scene`（MQTT 抓取流程）、`gripper`。
- 项目总览见 `README.md`、`ros2_ws/README.md`；话题见 `ROS2_TOPICS.md`；场景细节见 `ros2_ws/src/scene/README.md`。
- **以代码为实际行为依据**：场景状态机在 `ros2_ws/src/scene/scene/node.py`，拍照位见 `config/photo_position.yaml`，动作参数见 `photo{1,2}_A{1,2,3}.yaml`，预设关节角和位姿在 `ros2_ws/src/scene/config/arm_positions_1216.json`。`抓取流程2.0.txt` 与 `抓取流程2.0.mmd` 是当前抓取流程说明，`放置流程.txt` 是当前放置流程说明；修改流程时同步更新。`抓取流程.txt` 是较早版本，可能过时。
- `ros2_ws/run_all_first.sh` 用于夹爪重新标零后启动；`ros2_ws/run_all_second.sh` 沿用同一上电周期的零位。二者共用 `ros2_ws/scripts/run_all_common.sh`，由 `dual_arm.launch.py` 包含 `scene.launch.py`，场景动作默认参数以所选拍照位对应的三份 YAML为准。`/scene/start` 的 `start` 启用自动循环并通过 HTTP 请求S6；到站自动调用 `grasp`，或已在S6时直接发送 `grasp`；测试配置grasp_require_s6_ready默认false，跳过到站检查；正式运行设true后每次异步GET /ready确认ready=true及currentStation=S6，不依赖start历史，通过后才同时向两夹爪发 0 mm，双方到位后双臂到 `pre`、躯干到 `body_photo`，随后向 MQTT `waitingforphoto` 发送 `grasp` 并等待首件目标。
- `/scene/start` 的 `end` 命令要求 scene 空闲且无附着工件：躯干六轴到 `body_home`，双臂同步到 `home`，然后向两个夹爪同时发出 0 mm 目标并等待双方反馈。

## 当前抓取流程要点

- MQTT原文：scene对抓取/放置订阅话题在过滤前记录INFO mqtt_target_received，含received_unix_ns、topic、retain、qos、scene_state和完整原始UTF-8 payload；非法UTF-8保存base64。记录收到不代表入队/运动，retained/忙/标签/拍照门控不变。越界角度分界使用scene.launch.py的outside_grasp_tilt_threshold_deg默认45.0，有效(0,90]，等于归A1低倾角侧且仍须满足原方位角条件；普通范围内grasp_tilt_threshold_deg不变，分流日志打印有效阈值。
- 2026-12-10新增仅Y越界高倾角背面：原始position2.X范围内/Y严格越界、无遮挡背面、α>outside_grasp_tilt_threshold_deg（默认45°），共用高倾角预设/固定姿态两段直线/J7归零/pre/0/body_photo复拍。按用户确认原始position2为80mm小圆筒端面中心、原始orientation定义端面平面，不加65mm或其他轴向补偿；半径40mm，目标为小圆筒真实高侧H（不使用正面内移1cm），先H上方3cm再下降到H。左肘Y<H.y−3cm/尖端Y≤H.y+2cm，右镜像，覆盖两段直线与J7全轨迹。新增outside_a2_back_diameter_m默认0.080m；沿用正面70～84cm躯干规则、选臂/第二件跳过及已有背面首件先交接；无附着计数。普通范围内正背面A2仍使用162mm大圆八段拨动，已有越界正面仍大圆高侧内移1cm。
- 2026-12-09仅Y越界高倾角正面：原始position2.X范围内含边界、Y严格越界、无遮挡正面、α>outside_grasp_tilt_threshold_deg（默认45°），沿用A2选臂/第二件跳过/躯干准备。到最终操作臂outside_grasp_left/right_high_inclination并等完成，夹爪0mm到位，读取新鲜实际法兰姿态保持不变，工具尖端目标T为真实高侧H水平向内1cm（T.XY=H.XY+inset×(nx,ny)/h，T.Z=H.Z，outside_a2_high_side_inset_m默认0.010m），先直线到T正上方3cm，再同XY/首段姿态下降到T；H.XY=position2.XY−r×nz×(nx,ny)/h，H.Z=position2.Z+r×h（n朝上、h=hypot(nx,ny)、r默认81mm），不再水平外退或取圆心Z+2/5cm。两段均成功后按新鲜七轴反馈仅J7=0，其余六轴保持；target_joints_elbow新String接口规划全关节轨迹并检查高侧Y约束含起点。H_y真实边沿，左肘Y<H_y−3cm/尖端Y≤H_y+2cm，右镜像。J7完成后pre→0mm→body_photo→grasp复拍，不附着计数；本分支取消八段拨动及姿态重试，范围内普通A2不变。预备位/pre/躯干沿用原控制；直线未执行的IK拒绝按最新记录回pre/body_photo；其他直线/J7拒绝或运行失败中止，不自动复拍；缺反馈拒绝继续。Y限制不等于完整护栏碰撞模型。 本分支躯干X专用阈值outside_a2_body_x_mid_threshold_m=0.70、outside_a2_body_x_forward_threshold_m=0.84，按原始position2.X在70～84cm含边界前移10cm，>84cm前移25cm；距离复用原body_x_*，原53cm后移规则保留，普通A1/范围内A2分界不变。
- 工件矩形范围只使用原始MQTT position2.x/y（含边界），缺失/全零position2拒绝，不回退position1；特殊仅Y越界例外的X/Y条件也按position2。此变更不改选臂、第二件跳过或躯干平移：A1选臂/跳过仍用position1.Y，A2/A3用position2.Y；A1/A3躯干X仍用position1.X，A2用position2.X。

- 2026-12-09新增优先例外：原始position2仅Y越界且X范围内、α≤outside_grasp_tilt_threshold_deg（默认45°），原始局部+Z投影方位角（+X=0°，朝+Y逆时针）正Y由A1.yaml配置（当前−2～182°），负Y关于底座X镜像时走同侧A1，四类正背面/遮挡均适用。仅接近/进给/回退过滤逆解并检查整段轨迹，左肘Y≤原始position2.y−0.03m、右肘Y≥原始position2.y+0.03m；另检查工具尖端左Y≤position2.y+0.01m、右Y≥position2.y−0.01m（使用实际局部Z工具偏移）；起点越限也拒绝。A3已删除；另有下述仅Y越界受限A2例外，两项例外外的越界目标忽略并发送no；pre/躯干/交接/home沿用原流程。

- `run_all_*` 与单独 `scripts/run_scene.sh` 启动时，scene 默认均订阅 MQTT `vs/workpiece/6d_pose`。处理非 retained 的 `无遮挡正面`、`无遮挡背面`，以及范围内的 `有遮挡正面`、`有遮挡背面`；忽略 `竖直`；`position2.X/Y` 按 `config/workpieceRange.yaml`（含边界）分流：越界先判断仅Y越界A1/A2例外，其余四类标签任意有效倾角均忽略并向waitingforphoto发送非retained纯文本no，不运动、不发送grasp，保持等待与持件计数；第一条、第二条及 A2 复拍均检查。自动抓取须有有效 `position1`、`position2`。
- 目标范围检查后，以 MQTT 工件局部 Z 在 `body_base` 中与世界 Z 的较小夹角 α（0°～90°，朝上/下均视为平放）分流；`grasp_tilt_threshold_deg` 在 scene launch 默认 20.0°。正常标签范围内且 α<阈值为 A1，范围内 α≥阈值为普通 A2，越界保留仅Y越界A1/A2例外，其余忽略并发送no，日志记录 flow 和 tilt_deg。A2 沿用本轮选臂、第二件跳过与背面首件先交接规则，要求有效 position2；普通A2保留J6左−0.5/右+0.5及其他五轴保持的准备和position2.X前移规则；改0mm闭合，从162mm圆形工件高侧边沿外20mm、圆心上方40mm高度水平向低侧拨动150mm，完成后直接J4+0.25/pre/夹爪0/body_photo复拍。A2 不附着、不计数；保留已有工件及第一/第二件等待阶段，可连续 A2，直至新目标走 A1。
- 第一次按 `position1.Y≥0` 选左臂，否则选右臂。`pre` 由 `arm_positions_1216.json` 配置；转躯干 J6 前不再额外发送双臂 J1 目标，第二次需要大角度转腰的目标发no并继续等待合法MQTT。`-0.10≤Y≤0.10 m` 首次抓取只将躯干 J6 送到左 `-0.5`／右 `+0.5 rad` 绝对目标；小角度幅值由 `scene.launch.py` 的 `body_j6_small_turn_rad` 配置，第二次右臂抓取 Y≥0.05 m 或左臂抓取 Y<-0.05 m 时发no继续等待，不进入抓取；背面首件在交接前过滤，合法目标才交接。Y 外边界由 `body_j6_y_min_m`／`body_j6_y_max_m` 配置。A1按原始 `position1.X`，A2按原始 `position2.X`，共用body_x_*参数：`X≤0.53 m` 躯干沿 body_base X 后移 `0.20 m`；`X≥body_x_forward_threshold_m`（当前 scene launch 为 0.82 m）前移 `0.25 m`；`0.70 m≤X<body_x_forward_threshold_m` 时不论 Y 均前移 `0.10 m`，中间区间阈值与距离由 `body_x_mid_*` 参数配置；X 分界分别由 `body_x_backward_threshold_m`／`body_x_forward_threshold_m` 配置，实际值以 `scene.launch.py` 为准。
- A1 中 `position1` 到 `position2` 后直接张开已使能的抓取侧夹爪至配置开度并确认电流保持、自动附着并回退。回退到 `position1` 后不额外发送抓取臂 J1 目标，直接按最新反馈将躯干 J4 增加 `0.25 rad`，再到 `pre`；第一次必须回 `body_photo`（恢复 `body_photo1` 走 `/gento_control/body/target_pose` 直线轨迹）。
- 默认开启调姿时首件背面先交接，正面直接调姿，完成后回 body_photo 请求第二件。首件先放，腾出另一臂再处理第二件。关闭调姿时沿用原流程。
- 自动抓取最终收尾时躯干六轴回零、双臂到 `home`，夹爪保持当前开度。`/scene/status` 为 `std_msgs/msg/String`，其 `data` 是 JSON，默认以 2 Hz（`status_publish_rate_hz:=2.0`）持续发布，状态变化时也会立即发布：`state` 为 `running`／`scrap_success`／`failed`，附带 `workpieces: {left, right}`（值为 `front`/`back`/`null`）；双臂到 `home` 后，两件均抓取发 `scrap_success`、`completed_grasps=2`，第二件跳过发 `scrap_success`、`completed_grasps=1`，错误用 `failed` 和 `reason`；`event` 不再发布，具体步骤见 scene 节点日志。状态表示程序流程，不证明实物抓牢。

- A1选优与预检查：a1_rank_candidates默认true时，position1下发前比较最多24个局部Z候选的接近PTP/进给直线/回退直线，各段从上一段规划终点经FK起步；禁止绕Z时检查单一姿态。三段硬检查均通过才按原接近评分选优；无可行候选且未执行时保持当前预备位发no、恢复原等待门及持件，不排队回pre/body_photo。后续仍依实际反馈逐段重规划校验。只执行所选方案，需control返回a1_choice后场景锁定姿态；并非完整抓取/环境碰撞规划，A2不变。候选校验/评分复用本候选的成对FK样本，保持逐点硬检查；下发前仍独立重验最终轨迹，不跨任务缓存。

- A1持件跟踪：首次夹取保存原始MQTT position2/orientation与夹取时实际反馈，内部完整T_F_W=inverse(T_B_F_grasp)×T_B_W_MQTT；以后当前法兰×T_F_W。交接用接收臂反馈重算变换，保留局部XY/姿态，局部Z恢复使用tool_tip_offset_z_m标定深度（当前0.20m），原始测量另存审计；背面局部X180°坐标修正保留。放置按保存变换反算，交接深度修正避免间隙引起高度偏差；新记录在内存/日志，重启需重新建立持件。

## 验证与部署

- 常用dual_arm.launch.py的acc默认9.0（9%，手臂/头部共用），body_acc仍6.0；速度不变，手臂/头部0.9余量与30deg/s²规划上限保留；躯干取消额外0.9余量，仍受控制器额定×较小比例及配置封顶限制。节点单独启动仍原保守默认，显式启动参数可覆盖。
- 执行前起点漂移：driver保留原速度/加速度阈值；仅手臂首点等于规划声明起点、实时反馈≤0.2°漂移导致sample0超限且确认尚未请求RunTraj、无停止/故障时返回结构化entry_state_changed许可。control同任务ID、同绝对目标从新反馈完整重规划最多2次（总3次），所有约束重验；持续漂移停止。上传后/播放比例切换后也检查，恢复比例失败或已请求执行不重试。stop回调兼容缺省MessageInfo，缺来源信息不阻断停止。
- 场景测试：`PYTHONPATH=ros2_ws/src/scene python3 -m pytest -q ros2_ws/src/scene/test`。
- 本机构建 scene：先加载 `/opt/ros/humble/setup.bash` 和 `ros2_ws/install/setup.bash`，再用 `colcon build --base-paths ros2_ws/src --packages-select scene`；若使用新的独立 install 目录，需先构建 gripper 等依赖。
- 用户明确要求部署时，从本机执行 `cd ros2_ws && ./deploy_arm.sh`。脚本先检查远端架构与运行进程、交叉编译 ARM64 SDK、rsync 项目，再在远端构建。默认 SSH 别名 `tianji`，目标路径 `/home/nvidia/wxy/tianjizhineng`。脚本**不会自动停止机器人节点，也不会启动机器人**；运行节点会令部署预检失败。远端可用 `ssh tianji` 验证。不要把本地构建等同于远端已部署。
- 涉及实机运动或部署时，先看当前设备状态和用户授权。不要为了验证文档而发送运动命令。

## 工作区注意事项

- 本工作区当前存在多处尚未提交的用户/前序 agent 改动，包括场景代码、文档、启动脚本；不要 `git reset`、`git clean` 或覆盖不相关改动。`gripper_RS485_so/tmp/` 是未跟踪目录，未经确认不要清理。
- 用户通常用中文交流。变更后说明改了什么、怎样验证、是否部署；没有实测就明确写未实测。

## 最近交接记录

### 2026-12-25：驱动到位确认

- 按要求将运动完成及J5暂停共用的连续确认从0.5秒改为0.2秒。驱动构建及18项模拟测试通过。未部署tianji，实机稳定性待测。

### 2026-12-25：取消回零中间停留

- J4、J3半程到位取消0.5秒停留，关节及末端首次同时满足容差后下一周期继续。放置不变。驱动构建及13项回零测试通过。未部署tianji，实机稳定性待测。

### 2026-12-25：普通回零改半程

- 按要求先J4再J3各到初值一半，分别到位保持0.5秒后六轴同步归零。放置专用单段保持不变。同步已迁至doc的图文，归档一条。
- gento_driver构建及12项回零测试通过。未部署tianji，实机间隙和稳定性待验证。

### 2026-12-25：放置躯干同步回零

- 放置交接、余件调姿和收尾走placement_home话题和动作标志，六轴单段同步回零。抓取首件调姿及普通回零仍分段。归档一条。
- 四包构建、驱动回零12项及控制159项通过，scene 1875通过、原13项失败。未部署tianji，实机间隙及稳定性待测。

### 2026-12-25：第二件视觉次数配置

- grasp.yaml 新增 second_vision_limit，默认5，超过即放置，重启生效。scene构建通过，1871通过、原13项失败。未部署tianji，待实测。

### 2026-12-25：单件等待上限和满坑返航

- 按优化.md，持一件等第二件时第6条有效目标直接去放，重复/越界计入，内部重放不计。仅余1坑跳过第二件。满8坑后躯干回零、双臂预设16，回S6等待；清空后新start/grasp进入抓取时从1号坑开始，无实物清空检测。归档12月24日一条。
- scene构建通过，自动循环16项通过，场景1863通过、原13项失败。未部署tianji，实际返航与间隙待验证。

### 2026-12-25：放置后复用搬运姿态

- 按优化.md，本轮放完躯干回零，未满8坑双臂复用抓取后搬运预设16（用户确认的±1.57rad配置），移除独立返程角度，自动循环到位后回S6。满8坑双臂home停循环。手动不自动发车，end不变。同步流程图文。归档12月24日一条。
- scene构建通过，1857项通过，与修改前相同13项失败。未部署tianji，返程间隙待实测。

### 2026-12-25：越界A1按尖端高度检查Y

- 替代原3cm容差，body_base尖端Z>45cm不限Y，≤45cm左Y<35cm、右Y>−35cm。同步逆解、评分、整段检查和流程图文，归档12月24日一条。
- gento_control构建及159项测试通过。未部署tianji，实机间隙和可达性待验证。

### 2026-12-25：越界A1尖端Y容差

- 左右尖端容差从1cm改为3cm，选姿评分和轨迹检查同步，其他模式不变。gento_control构建及159项测试通过。未部署tianji，实机间隙待验证。

### 2026-12-25：普通A1躯干X备选

- 普通A1在pre预检IK失败，按配置间距−5/+5cm虚拟验证两段手臂轨迹，限原X范围。通过才移动X，到位重规划。无解才记失败并回拍照位发no。同步图文，归档12月24日一条。
- 两包构建、control 159项通过。scene 1856通过，原13项失败。未部署tianji，实机间隙、耗时及可达性待测。

### 2026-12-25：抓取前双向横移

- A1/A2/A3 过近也调整，躯干目标 Y 为原始 position2.Y 左减右加15cm，按反馈双向限幅10cm。同步流程与测试。归档12月24日一条。
- scene构建及56项专项通过，全量1853通过、与修改前相同13项失败。未部署tianji，实机间隙和可达性待测。

### 2026-12-25：放宽 acc 范围

- 手臂和头部 acc 上限从10%改为15%，保留用户本地12%配置，躯干上限不变。driver构建及22项测试通过。未部署tianji，实机待测。

### 2026-12-25：越界A1仅检查尖端、取消手臂固定加速度上限

- a1_tip_only覆盖逆解、评分和整段轨迹，保留尖端1cm容差。手臂关节和直线运动仅按AccMax×较低比例×0.9限加速度，头部和躯干不变。
- 三包构建通过，control 156及驱动专项12通过。scene 1833通过原13失败，legacy bridge 82通过原40失败，失败清单与基线一致。未部署tianji，肘部间隙、负载及运动待实测。归档两条。

### 2026-12-25：抓取前躯干Y补偿

- 按优化.md，A1/A2/A3同侧抓取根据原始position2.Y和最新反馈与X同步横移。两套A1配置body_y_distance_m=0.15、body_y_max_shift_m=0.10。归档一条。
- scene构建及36项专项通过，工作区1833通过、原13失败。未部署tianji，躯干XY可达性、间隙和J2改善待实测。

### 2026-12-25：手臂直线固定100区间

- 含起点101点，50Hz至少2秒。速加速度超限仅重采样关节并校验插值FK，原始跳变拒绝。归档一条。
- control构建通过，2°、2.5°、5°各154通过。未部署tianji，长路径可达性和耗时待测。

### 2026-12-25：手臂直线IK跳变重采样

- 保留用户2°阈值，跳变按步长与速度比例留20%余量，延长时长从起点重算。沿用次数、限位及速加速度检查。
- gento_control构建及152项测试通过。未部署tianji，实际可达性和耗时待验证。

### 2026-12-25：A1/A2/A3规划失败记忆

- 同轮同臂同面复用2cm/10°容差，逆解恢复时记录，命中直接no。新grasp正式启动清空，复拍保留，SDK=-12不记。
- scene构建、35专项通过，完整1787通过、原13失败。日志回放换臂放行、第三次命中。未部署tianji，误判及实机流程待测。

### 2026-12-25：A1缩短选姿等待

- 3个可行姿态或满5秒已有解后选优，仍无解沿用45秒候选间上限，最多24个。仅进给预检限2次计算，实际进给仍6次。计划增加可行数和停止原因。
- gento_control构建及148项测试通过。未部署tianji，实机耗时及提前选姿效果待测。归档两条。

### 2026-12-24：A1两段预检查

- 只预检接近和进给，夹后按成功进给任务ID倒序回退，保留驱动校验。首次无解从pre回拍照位完成后发no，越界或重选先回pre。归档一条。
- 两包构建通过，control 145通过，scene 1771通过、同配置基线原13失败。未部署tianji，回退起点漂移及夹持间隙待实测。

### 2026-12-24：A2背面小圆增加两侧点

- α<70°高低侧IK失败后依次试±90°，已悬停先补足高度再横移对齐径向，不经pre。scene构建及265项通过。未部署tianji，转爪间隙待实测。

### 2026-12-24：A2背面小圆低侧备用

- 按优化.md，α严格小于70°且小圆时，高侧悬停候选耗尽或下探执行前IK拒绝可试一次对径低侧，已悬停改为保持原姿态和开度，在高侧悬停高度直线移到低侧上方，再竖直下降，不经pre。同步图文，归档一条。
- scene构建及264项专项通过。未部署tianji，低侧可达性及夹爪与工件间隙待实测。

### 2026-12-24：修复读参重试后误判命令过期

- control按接收时刻复核命令年龄，重连恢复同步更新时间。保留过期、未来和上一任务完成前命令拒绝。归档一条。
- 模拟快照延迟1.05秒及边界回归，控制/驱动/场景共186项通过，控制包构建通过。未部署tianji，现场重试待验证。

### 2026-12-24：启动完整日志与SDK终端去重

- 两个run_all入口用session_log.py保存每次独立的log/runtime/*/complete.log，含构建/ROS/SDK完整输出。终端首显指定workspace/J4奇异错误、每5秒汇总，原始日志不删减。保留信号/退出码，日志失败不启动。归档一条。
- 6项离线测试、bash语法通过。未部署tianji、未启动实机，现场待验证。

### 2026-12-24：放宽躯干速度/加速度检查

- 用户要求放宽，躯干统一读限函数取消额外0.9余量，最多提高约11.1%；保留当前/配置比例较小值及绝对封顶，手臂/头部不变。直线规划8轮失败增加峰值轴/点/值/限值诊断。影响躯干直线、执行前检查及回零；归档一条。
- 58项相关测试及gento_driver本地构建通过。未部署tianji、未实机验证，原前移失败根因尚未确认。

### 2026-12-24：驱动参数缓存重试与场景执行前被拒恢复

- 针对现场 `arm0 joint4 VelMax failed: SDK=-12`（UDP读参500ms超时）及场景停机卡死，按用户确认双管齐下：`gento_driver` 按会话缓存手臂/躯干/头部静态 `VelMax`/`AccMax`（`reset_errors`/`reconnect`/`close` 清空，每次仍实时读 `vel_ratio`/`acc_ratio`），并对 `SDK=-12` 参数读取在链路在线未取消时最多重试3次（覆盖限速限加、初始化限位及肘部DH参数）；`scene` 在抓取执行前遇到 `SDK=-12` 或肘部/尖端Y约束拒绝时，先回 `pre`、躯干回 `body_photo`，到位后发 `no` 并重开拍照门，保留原等待阶段与持件（已运动/断连/故障/恢复本身失败仍停机）。同步流程图文，归档三条旧记录。
- `gento_driver` 非legacy 231项、`gento_control` 140项、`scene` 专项450项（含新增34项）全部通过；`scene` 全量1756通过、13失败（与改前未提交工作区配置一致）；两包本地 `colcon build` 通过。未部署tianji、未实机验证。

### 2026-12-24：A1运动前三段预检查

- 按用户要求，在现有默认开启的A1选优中增加进给/回退预规划；从上段终点关节经FK接续，保持工具补偿与各段硬约束。全候选失败且未运动时直接no，保留等待阶段及持件，A2/A3不变。同步图文，归档两条。
- 控制包140项、场景专项14项通过，两包本地构建通过；场景全量1722通过、13失败，修改前同配置也有相同13失败。未部署tianji、未实机验证。后续执行仍从实际反馈重规划，预检查不保证实机可达或夹持。

### 2026-12-24：A1尖端Y增加1cm容差

- 按用户确认，右尖端Y≥原始position2.y−0.01m、左≤position2.y+0.01m，统一用于逆解及轨迹检查，修正回退起步边界过严；肘部/A2/A3边界不变，同步流程图文。归档12月23日两条。
- 控制包127项测试通过，含左右容差边界及越界拒绝。未部署tianji、未实机验证，原现场超限量日志不足，待实测回退。

### 2026-11-24～25：历史记录归档

- 早期抓取、交接、MQTT 过滤、状态话题、参数化、恢复/诊断、多次部署及部分12月7～8日记录保存在 `AGENTS_HISTORY.md`。当前行为以本文件开头流程要点和代码为准；旧记录反映当时版本，部分已被后续修改覆盖。
