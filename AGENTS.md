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

- 2026-12-09新增优先例外：原始position2仅Y越界且X范围内、α≤outside_grasp_tilt_threshold_deg（默认45°），原始局部+Z投影方位角（+X=0°，朝+Y逆时针）正Y由A1.yaml配置（当前−2～182°），负Y关于底座X镜像时走同侧A1，四类正背面/遮挡均适用。仅接近/进给/回退过滤逆解并检查整段轨迹，左肘Y≤原始position2.y−0.03m、右肘Y≥原始position2.y+0.03m；另检查工具尖端左Y≤position2.y、右Y≥position2.y（使用实际局部Z工具偏移）；起点越限也拒绝。A3已删除；另有下述仅Y越界受限A2例外，两项例外外的越界目标忽略并发送no；pre/躯干/交接/home沿用原流程。

- `run_all_*` 与单独 `scripts/run_scene.sh` 启动时，scene 默认均订阅 MQTT `vs/workpiece/6d_pose`。处理非 retained 的 `无遮挡正面`、`无遮挡背面`，以及范围内的 `有遮挡正面`、`有遮挡背面`；忽略 `竖直`；`position2.X/Y` 按 `config/workpieceRange.yaml`（含边界）分流：越界先判断仅Y越界A1/A2例外，其余四类标签任意有效倾角均忽略并向waitingforphoto发送非retained纯文本no，不运动、不发送grasp，保持等待与持件计数；第一条、第二条及 A2 复拍均检查。自动抓取须有有效 `position1`、`position2`。
- 目标范围检查后，以 MQTT 工件局部 Z 在 `body_base` 中与世界 Z 的较小夹角 α（0°～90°，朝上/下均视为平放）分流；`grasp_tilt_threshold_deg` 在 scene launch 默认 20.0°。正常标签范围内且 α<阈值为 A1，范围内 α≥阈值为普通 A2，越界保留仅Y越界A1/A2例外，其余忽略并发送no，日志记录 flow 和 tilt_deg。A2 沿用本轮选臂、第二件跳过与背面首件先交接规则，要求有效 position2；普通A2保留J6左−0.5/右+0.5及其他五轴保持的准备和position2.X前移规则；改0mm闭合，从162mm圆形工件高侧边沿外20mm、圆心上方40mm高度水平向低侧拨动150mm，完成后直接J4+0.25/pre/夹爪0/body_photo复拍。A2 不附着、不计数；保留已有工件及第一/第二件等待阶段，可连续 A2，直至新目标走 A1。
- 第一次按 `position1.Y≥0` 选左臂，否则选右臂。`pre` 由 `arm_positions_1216.json` 配置；转躯干 J6 前不再额外发送双臂 J1 目标，第二次需要大角度转腰的目标发no并继续等待合法MQTT。`-0.10≤Y≤0.10 m` 首次抓取只将躯干 J6 送到左 `-0.5`／右 `+0.5 rad` 绝对目标；小角度幅值由 `scene.launch.py` 的 `body_j6_small_turn_rad` 配置，第二次右臂抓取 Y≥0.05 m 或左臂抓取 Y<-0.05 m 时发no继续等待，不进入抓取；背面首件在交接前过滤，合法目标才交接。Y 外边界由 `body_j6_y_min_m`／`body_j6_y_max_m` 配置。A1按原始 `position1.X`，A2按原始 `position2.X`，共用body_x_*参数：`X≤0.53 m` 躯干沿 body_base X 后移 `0.20 m`；`X≥body_x_forward_threshold_m`（当前 scene launch 为 0.82 m）前移 `0.25 m`；`0.70 m≤X<body_x_forward_threshold_m` 时不论 Y 均前移 `0.10 m`，中间区间阈值与距离由 `body_x_mid_*` 参数配置；X 分界分别由 `body_x_backward_threshold_m`／`body_x_forward_threshold_m` 配置，实际值以 `scene.launch.py` 为准。
- A1 中 `position1` 到 `position2` 后直接张开已使能的抓取侧夹爪至配置开度并确认电流保持、自动附着并回退。回退到 `position1` 后不额外发送抓取臂 J1 目标，直接按最新反馈将躯干 J4 增加 `0.25 rad`，再到 `pre`；第一次必须回 `body_photo`（恢复 `body_photo1` 走 `/gento_control/body/target_pose` 直线轨迹）。
- 默认开启调姿时首件背面先交接，正面直接调姿，完成后回 body_photo 请求第二件。首件先放，腾出另一臂再处理第二件。关闭调姿时沿用原流程。
- 自动抓取最终收尾时躯干六轴回零、双臂到 `home`，夹爪保持当前开度。`/scene/status` 为 `std_msgs/msg/String`，其 `data` 是 JSON，默认以 2 Hz（`status_publish_rate_hz:=2.0`）持续发布，状态变化时也会立即发布：`state` 为 `running`／`scrap_success`／`failed`，附带 `workpieces: {left, right}`（值为 `front`/`back`/`null`）；双臂到 `home` 后，两件均抓取发 `scrap_success`、`completed_grasps=2`，第二件跳过发 `scrap_success`、`completed_grasps=1`，错误用 `failed` 和 `reason`；`event` 不再发布，具体步骤见 scene 节点日志。状态表示程序流程，不证明实物抓牢。

- A1接近选优：a1_rank_candidates默认true且allow_tool_z_rotation=true时，position1运动下发前比较最多24个局部Z候选的完整PTP轨迹；先验硬约束再按关节变化/限位/已启用Y边界余量评分。只执行所选方案，需control返回a1_choice后场景锁定姿态；并非完整抓取/环境碰撞规划，A2不变。候选校验/评分复用本候选的成对FK样本，保持逐点硬检查；下发前仍独立重验最终轨迹，不跨任务缓存。

- A1持件跟踪：首次夹取保存原始MQTT position2/orientation与夹取时实际反馈，内部完整T_F_W=inverse(T_B_F_grasp)×T_B_W_MQTT；以后当前法兰×T_F_W。交接用接收臂反馈重算变换，保留局部XY/姿态，局部Z恢复使用tool_tip_offset_z_m标定深度（当前0.20m），原始测量另存审计；背面局部X180°坐标修正保留。放置按保存变换反算，交接深度修正避免间隙引起高度偏差；新记录在内存/日志，重启需重新建立持件。

## 验证与部署

- 常用dual_arm.launch.py的acc默认9.0（9%，手臂/头部共用），body_acc仍6.0；速度不变，0.9余量/控制器额定/30deg/s²规划上限保留。节点单独启动仍原保守默认，显式启动参数可覆盖。
- 执行前起点漂移：driver保留原速度/加速度阈值；仅手臂首点等于规划声明起点、实时反馈≤0.2°漂移导致sample0超限且确认尚未请求RunTraj、无停止/故障时返回结构化entry_state_changed许可。control同任务ID、同绝对目标从新反馈完整重规划最多2次（总3次），所有约束重验；持续漂移停止。上传后/播放比例切换后也检查，恢复比例失败或已请求执行不重试。stop回调兼容缺省MessageInfo，缺来源信息不阻断停止。
- 场景测试：`PYTHONPATH=ros2_ws/src/scene python3 -m pytest -q ros2_ws/src/scene/test`。
- 本机构建 scene：先加载 `/opt/ros/humble/setup.bash` 和 `ros2_ws/install/setup.bash`，再用 `colcon build --base-paths ros2_ws/src --packages-select scene`；若使用新的独立 install 目录，需先构建 gripper 等依赖。
- 用户明确要求部署时，从本机执行 `cd ros2_ws && ./deploy_arm.sh`。脚本先检查远端架构与运行进程、交叉编译 ARM64 SDK、rsync 项目，再在远端构建。默认 SSH 别名 `tianji`，目标路径 `/home/nvidia/wxy/tianjizhineng`。脚本**不会自动停止机器人节点，也不会启动机器人**；运行节点会令部署预检失败。远端可用 `ssh tianji` 验证。不要把本地构建等同于远端已部署。
- 涉及实机运动或部署时，先看当前设备状态和用户授权。不要为了验证文档而发送运动命令。

## 工作区注意事项

- 本工作区当前存在多处尚未提交的用户/前序 agent 改动，包括场景代码、文档、启动脚本；不要 `git reset`、`git clean` 或覆盖不相关改动。`gripper_RS485_so/tmp/` 是未跟踪目录，未经确认不要清理。
- 用户通常用中文交流。变更后说明改了什么、怎样验证、是否部署；没有实测就明确写未实测。

## 最近交接记录

### 2026-12-24：A2背面高倾角改大圆高点

- A2 grasp背面含遮挡，较小倾角严格>70°用a2_workpiece_diameter_m默认162mm，其余80mm；两套A2新增a2_back_large_circle_tilt_threshold_deg。沿用position2圆心及back参数，不加轴向补偿。A3保留小圆。归档12月23日一条。
- scene构建通过，提交版1673通过、原1项失败。未部署tianji，圆心及夹取待验证。

### 2026-12-24：J4避让零值跳过

- a1_body_j4_clearance_rad=0时不入队body_j4_clearance，继续pre/拍照位；非零保持原动作。同步说明，归档12月23日一条。
- scene构建、4项专项通过；提交版1638通过、原1项失败。未部署tianji，待实测。

### 2026-12-24：第二件跨中心线阈值配置

- 两套A1新增second_grasp_left_y_min_m默认−0.05、second_grasp_right_y_max_m默认0.05，过滤和转腰共用，左下限含边界、右上限不含。归档12月23日一条。
- scene构建及21项第二件专项通过，提交版1637通过、原1项失败。未部署tianji，待实测。

### 2026-12-24：左右内撑调角位后恢复对称

- 检查确认左臂同阶段缺恢复，将align_owner完成至J5规划前的128恢复改为OwnerPreTurnRecovery，按实际持件侧清错、复夹、核对开度及双臂/躯干后继续。原右侧及其他右爪恢复保留，日志带arm，关节快照固定。归档12月23日一条。
- scene构建通过，左右12项新阶段恢复回归通过，提交版1615通过、原1项失败。未部署tianji，实机待验证；内撑过载根因和滑移检测未解决。

### 2026-12-24：右臂调角位后128恢复

- 按用户实物未滑移，新增align_owner完成至plan_right_turn前的右爪128失能恢复。静止等清错、使能及新鲜反馈后重撑，电流保持且与故障前健康开度差≤2mm，双臂/躯干变化≤0.005rad后续原J5规划。保留工件变换，不复用中断目标。归档12月23日两条。
- scene构建通过，6项新恢复回归通过，提交版1609通过、原1项失败。未部署tianji，实机待验证；未消除内撑过载根因，不能检测实物滑移。

### 2026-12-24：手臂X逆解失败改躯干移动

- A2/A3夹后手臂X段仅在执行前IK rejected且未running/recovering时，替换为躯干同配置X位移，完成继续原Y及松爪。新鲜躯干/夹爪检查保留，躯干失败停止，不循环回退。归档12月23日一条。
- scene构建通过，提交版1603通过、原1项失败，覆盖左右臂±10cm、非IK/运行后/故障不回退及缺反馈。未部署tianji，实机可达性和间隙待测。

### 2026-12-24：夹后手臂X、躯干Y

- 按要求依次手臂Z+5cm、手臂配置X平移、躯干配置Y平移，零位移段跳过。四份A2/A3配置和直接启动默认Y位移改±7cm，规则方向保留。躯干保持X/Z/姿态，各段复核夹爪；诊断分列臂/躯干偏移。归档12月23日两条。
- scene构建通过，提交版1576通过、原1项失败，覆盖左右A2/A3及X前后/不动、躯干反馈异常。未部署tianji，间隙和可达性待实测。

### 2026-12-24：夹后先Z后XY

- A2/A3先按pick_move_lift_height_m抬升（默认5cm），完成后从新鲜位姿执行配置XY平移，保持高度和姿态，XY全零跳过。两段都检查夹爪及A3尖端约束，夹后躯干不动。归档12月23日一条。
- scene构建及96项专项通过，提交版1521通过、原1项失败。未部署tianji，实机可达性待验证，不能保证消除J2超限。

### 2026-12-24：夹后移位参数化

- 按优化.md将13项阈值/XYZ位移以a2/a3_pick_move_*分放四份拍照位A2/A3 YAML。保留默认动作、包含边界；新增有限值、范围及阈值顺序校验。未覆盖用户原配置，归档12月23日一条。
- scene构建通过，提交版1516通过、原1项失败，覆盖非默认参数及无效阈值。未部署tianji，待实测。

### 2026-12-24：夹后移位包含边界

- 按优化.md，A2/A3夹后X≤50cm及X≥80cm、左夹Y≥15cm及右夹Y≤−15cm均包含边界。同步测试及图文，归档12月22日两条。
- scene构建及91项专项通过。未部署tianji，待实测。

### 2026-12-24：A2/A3 外侧工件夹后横移

- 按优化.md新增原始position2.Y>15cm且左夹时Y−10cm、Y<−15cm且右夹时Y+10cm，等于边界不触发。与Z+5cm和原X规则合为一段直线，夹后躯干不动。归档12月22日一条。
- scene构建及91项专项通过，覆盖±15cm内外及边界。未部署tianji，待实测可达性和间隙。

### 2026-12-24：A2/A3 夹后只动手臂

- 按优化.md取消夹后躯干抬升/横移，手臂Z+5cm，同段按原始position2叠加X<50cm时+10cm、X>80cm时−10cm；Y在±5cm含边界时左臂+10cm、右臂−10cm。其余不加位移，回pre及复拍保留。归档12月22日两条。
- scene构建及61项专项通过，提交版1343通过、原1项失败。未部署tianji，复合直线可达性和间隙待实测。

### 2026-12-24：调姿辅助外夹不等电流确认

- 按用户现场已夹紧仍超时，holder_clamp及两类外夹复夹同A2/A3允许保持输出完成后继续，持续保持与恢复接受torque_cycle_completed。不再因未达2A阻止解除内撑。保留故障、命令号和新鲜反馈检查，不能证明实物夹持。归档12月21日一条。
- scene构建通过；左右新回归通过，提交版1318通过、原1项失败。工作区调姿118通过、原2项开度配置失败。未部署tianji，待实测。

### 2026-12-24：外夹后不等待电流及躯干向中心移动

- 连接tianji核对，原逻辑未达阈值等待10秒。A2/A3升至保持力矩即完成闭合步骤并持续输出，不等待电流确认。躯干Z+50mm同时Y向中心50mm，右夹Y+、左夹Y−，保留姿态和X。归档12月21日一条。
- 两包构建、3项CTest和36项外夹流程测试通过。未部署tianji，待实测时长和复合平移间隙。

### 2026-12-24：A2/A3 抬升期间持续保持力矩

- A2/A3闭合无需先达电流阈值即可渐升至保持力矩，未确认或失持继续保持到显式松爪。深度未改，阈值仍用于确认。调姿不允许空夹的超时撤力保留。归档12月21日一条。
- 两包构建及3项CTest通过，覆盖未确认后保持30%到松爪撤力。未部署tianji，夹紧效果及速度待实测。

### 2026-12-24：力矩外夹按电流确认

- 保留CUR及15%/30%输出，复用current_threshold_a，连续3帧达阈值接触、3帧低于阈值失持。取消外夹开度/速度/实际力矩及复夹开度差判据。标定表外有限角度仅上报诊断，不阻断电流。归档12月21日两条。
- A2/A3 allow_empty 默认10秒限时，未确认或失持撤力并继续；调姿不允许空夹。消息新增torque_cycle_completed。阈值未改，现有2A与输出匹配待实测。
- 两包构建与3项CTest通过，提交版1316通过、原1项失败，工作区1304通过、原13项失败。未部署tianji，电流不能证明实物在位。

### 2026-12-24：A2/A3 夹空继续

- 外夹闭合完成后两次抬升仅复核同命令新鲜健康反馈，失去保持仍继续。调姿仍要求保持。力矩各阶段采到距闭合边界≤2mm时撤力保持当前角度，增加失持诊断。归档12月21日两条。
- 两包构建、3项CTest、36项外夹测试通过。提交版1316通过、原1项失败，工作区1304通过、原13项失败。未部署tianji，轮询间越界风险待实测。

### 2026-12-24：两类外夹改力矩

- 调姿辅助外夹及复夹、A2/A3 grasp 外夹共用 TORQUE_GRIP，左右默认15%接近、30%保持。内撑不变。更新消息和流程图文。
- gripper、scene 构建与3项CTest通过。提交版场景1303通过、原1项失败，工作区1291通过、原13项失败。未部署tianji，待实测力矩、切模和128。

### 2026-12-24：调姿左爪重撑时右爪128

- 左爪owner_regrasp期间右外夹128失能，清错使能、确认左内撑和姿态后复夹，电流保持且开度差≤2mm才续原步骤。归档12月21日抬升记录。
- 构建及29项通过，提交版1303通过、原1失败，工作区1291通过、原13失败。未部署tianji，待实测，128根因和掉件检测未解决。

### 2026-12-23：去掉回零X区间限制

- 按要求取消回零规划和反馈的起终点X范围，保留分段到位检查。构建、安装比对及64项通过，现场角度回放X到−124.24mm。未部署tianji，未实测稳定性。归档拍照配置拆分记录。

### 2026-12-23：J4优先分段回零

- 按优化.md，J4、J3依次到初值2/3，再依次到1/3，逐段确认0.5秒后最终同步归零。保留全程X保护，Photo2转腰样例第二段越界，执行前拒绝。构建、安装比对及63项通过。未部署tianji，未实测整机稳定性。

### 2026-12-23：躯干回零

- 为减小前倾，driver将全零单点改为50Hz六轴同步回零，检查BD_J6及双臂基座X起终点范围。优化.md交替1/3模拟有后摆，未采用。归档12月21日三条。
- 构建及安装比对通过。并发测试一次延迟109ms触发停止，最终独立61项通过。未部署tianji或实测，未验证负载、整机重心与防倾覆。

### 2026-12-23：躯干限幅

- 按优化.md，A1/A2/A3单次前移上限25cm、后移15cm，可配。构建及21项通过，提交版1293通过、原1失败，工作区1282通过、原12失败。未部署tianji，待实测。

### 2026-12-23：躯干X间距

- 按优化.md，A1/A2/A3取消分档，J6照旧，躯干目标X=原始position2.x−两套A1的body_x_distance_m（默认0.75）。归档12月11日两条。
- 构建、临时paho导入、9项模拟通过。提交版1278通过、原1失败，工作区1267通过、原12失败。未部署tianji，待实测可达性。

### 2026-12-23：A1下降规划超限

- 修复执行前点数或预计时长超限未换姿，control标记cartesian_plan_limit并记录调速峰值，scene沿用下降重试上限。归档12月18日两条。
- 两包构建、控制127项通过。提交版scene 1270通过、1项改前复现，工作区1259通过、12失败含Photo1 A2开度60mm超限。未部署tianji，需同时更新两包，待实测。

### 2026-12-23：外夹配置

- 两套A2/A3正面悬停、下探及正背开度可配，释放同开度。保留Photo2 A2背面0mm未提交值。构建、安装比对、23项通过，全套1250通过、原11项失败。未部署tianji，待实测。归档12月18日两条。

### 2026-12-23：背面外夹深度

- A2/A3悬停和下探可配，30+5mm。构建、安装比对及23项通过，全套1210通过、原11项失败。未部署tianji，待实测。

### 2026-11-24～25：历史记录归档

- 早期抓取、交接、MQTT 过滤、状态话题、参数化、恢复/诊断、多次部署及部分12月7～8日记录保存在 `AGENTS_HISTORY.md`。当前行为以本文件开头流程要点和代码为准；旧记录反映当时版本，部分已被后续修改覆盖。
