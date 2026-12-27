> 历史记录：本文件中的状态和计划以各段日期为准。当前入口见 [文档索引](../README.md)、[当前基线](current_baseline.md) 与 [飞行里程碑](../flight/flight_milestones.md)。

# 实施状态

以实际验收为准，不用目录存在代表完成。

2026-10-20 观测解释更正：历史迭代中把 debug/rotor_pwm 称为“电机实际输出”的依据不足，应撤回该解释。该记录的值更换约 20Hz，消息时间戳约 100Hz，会漏掉或延长短脉冲；旧动力学残差不能排除实际电机输入变化。原始观测全部保留，受影响证据已附更正。新 ROS 指令独立记录仅证明线上序列化内容，仍不证明电机消费确认。详见 [actuation_observability.md](../experiments/control/actuation_observability.md)。

| 阶段 | 当前状态 | 下一步 |
|---|---|---|
| P0 接口与工程 | 基础代码已实现，运行观测结果见 validation_report.md | 补齐 PWM 类型、标定和正式权限证据 |
| P1 PWM 闭环 | 混控、SE(3)、多开发种子悬停/阶跃、短时恢复及 VEL 对照；新增低速制动观测，未阶段验收 | 定位重复出现的角速度冲击、持续失联回退、制动包络与冻结验收批测 |
| P2 定位感知 | 只读 ESKF/历史位姿、LiDAR 端点及名义世界滚动图、双目配对/诊断；世界图已做留存扫描重放，在线未验收 | 曝光/外参/不确定度标定、真正运动补偿与可信自由空间、在线深度/VIO和工厂定位 |
| P3 在线穿门 | 已实现单帧双目门边候选、名义多帧位置关联、局部静态候选与连续轨迹核验；在线穿门尚未实施 | 在线门几何、可信地图、多未见种子低速 1→3、官方事件 |
| P4 动态/线障/风 | 已实现未认证LiDAR候选、预测盒和局部规划的动态候选拒绝；其余尚未实施 | 动态保守占据、扫掠净空、扰动与能力监测 |
| P5 前三段 | 尚未实施 | 无人工干预连续换段与留出批测 |
| P6 工厂/后三段 | 尚未实施 | GPS 失效定位、红灯搜索、读表复核、上报确认 |
| P7 性能 | 尚未实施 | 稳定性验收后提高速度 |

下一批开发按设计第 16 节 Sprint A 的未完成项推进，然后进入 Sprint B。旧版仅作参考，任何算法迁移都需接口、坐标和回归证据。

2026-10-27 迭代 68：新增离线名义 IMU 姿态/比力积分与双目相对位移松耦合原型，缺样本断链；同一低速历史片段 11.42s 末端误差融合约 0.0728m、纯视觉约 0.0419m，未表现出改善。增益、零初速、偏置及协方差未标定，未用于在线控制；宿主 271 项通过、Noetic 268 项通过/3 跳过。见 docs/experiments/estimation/inertial_visual_fusion.md 和 docs/evidence/p2_inertial_visual_fusion.json。

2026-10-27 迭代 67：在线规划诊断增加至多 1mm 的极短探针，以区分运动学和地图约束；seed2165 的 64 帧探针中 128 个候选有 111 次运动学拒绝、17 次 UNKNOWN 拒绝，无轨迹。原 1m 候选 128 次全因运动学拒绝；宿主/Noetic 各 6 项在线链路专项通过，新增 UNKNOWN 断言在场后加入。仅诊断，见 docs/experiments/planning/joint_planner_online.md 和 docs/evidence/p3_joint_planner_short_probe.json。

2026-10-27 迭代 66：在线只读接通官方目标、LiDAR 端点图、动态候选及局部规划；seed2166 模拟器启动前 SIGSEGV 保留，seed2165 处理 71/72 帧，68 帧规划的 136 候选均因运动学限制拒绝，未进入净空检查。场后补目标时效检查并重审留存行；宿主 269 项通过、Noetic 266 项通过/3 跳过。无控制输出，源 lease、可信 FREE、目标坐标和制动时域仍是卡点；见 docs/experiments/planning/joint_planner_online.md 与 docs/evidence/p3_joint_planner_online.json。

2026-10-27 迭代 65：增加同设备候选、三红灯和整数的有限窗口多帧一致性诊断；重复/倒序、过期、源变化和 epoch 均有拒绝或重置，输出始终无上报资格。两环境各 3 项合成专项通过，无真实工厂识别或官方服务调用；见 docs/experiments/inspection/meter_consensus.md。

2026-10-27 迭代 64：新增仅几何的表盘角度整数候选，输入需提供表盘中心、指针和刻度角；不确定区间跨整数边界则拒绝，固定不可上报。宿主/Noetic 各 3 项合成专项通过；缺真实工厂图像、表盘检测与标定、多帧复核及服务业务验证，工厂任务未验收。见 docs/experiments/inspection/meter_angle_candidate.md。

2026-10-27 迭代 63：以有完整 IMU 覆盖的陀螺积分传播视觉局部轨迹姿态，缺样本或视觉失败断链；一场低速历史数据相同 24 步、11.42s 片段，纯视觉与陀螺辅助末端真值误差约 0.0419/0.0400m。单场差别不足以证明改进；无 IMU 偏置校准、加速度融合或在线控制。宿主/Noetic 新增专项各 1 项通过，上一轮完整回归 261 项。见 docs/experiments/estimation/gyro_aided_trajectory.md 和 docs/evidence/p2_gyro_aided_trajectory.json。

2026-10-27 迭代 62：实现相对视觉旋转与同 epoch 原始陀螺积分的因果一致性诊断，缺边界括号/样本间隙超 40ms 拒绝；一场历史低速 PWM 数据 24 对可比较、2 对缺括号，中位旋转差约 0.00088rad。未校准陀螺偏置和残差界，未融合定位或授权控制；宿主 261 项通过、Noetic 258 项通过/3 跳过。见 docs/experiments/estimation/visual_gyro_consistency.md 和 docs/evidence/p2_visual_gyro_consistency.json。

2026-10-27 迭代 61：双目相对运动可串接为初始机体系局部轨迹，拒绝不连续/非法旋转并在相对估计失败后断链；一场历史低速飞行 26 次有效估计分两段，最长段约 11.92s，隔离真值对照末端位置误差约 0.048m。宿主/Noetic 各 257 项回归（Noetic 3 项跳过），追加专项 4 项两环境通过；没有在线定位融合、协方差标定或无 GPS 验收。见 docs/experiments/estimation/visual_trajectory.md 和 docs/evidence/p2_visual_trajectory.json。

2026-10-27 迭代 60：点云时间领先时最多等待 30ms 以取得因果 IMU 历史，不延长原始租约；同 seed2165 单场 76/77 帧完成，1 帧状态健康拒绝，中位处理约 30ms，但关联歧义 1078 次，不能用于控制。宿主 254 项通过，Noetic 251 项通过、3 项跳过；证据见 docs/evidence/p4_dynamic_lidar_imu_wait.json 和 docs/experiments/planning/dynamic_lidar_online.md。

2026-10-27 迭代 59：接通只读 LiDAR 世界坐标聚类、候选跟踪和静止探针动态冲突检查；两场分别处理 31/77、27/78 帧，第二场 51 次输入拒绝均由点云时间领先当前 IMU，关联歧义仍多。宿主 252 项通过；Noetic 249 项通过、3 项跳过。结果只供诊断，不代表检测覆盖、FREE、飞行安全或整机验收。证据见 docs/evidence/p4_dynamic_lidar_online.json 和 docs/experiments/planning/dynamic_lidar_online.md。

2026-10-27 迭代 58：实现连续动态候选相交拒绝并可选接入局部规划，检查候选交叉/擦边、误差膨胀、源lease、预测时域和预算；无候选冲突明确不认证动态净空。两场历史各20帧静止几何探针分别5/7帧候选冲突，输入未标定、时间理想化，不代表真实碰撞或可飞行。宿主249通过、Noetic246通过/3跳过；见 docs/experiments/planning/dynamic_candidate_veto.md 和 docs/evidence/p4_dynamic_veto.json。

2026-10-27 迭代 57：新增可选聚类质心及互为最近、次优距离有余量的关联；原严格策略不变。同两场20帧匹配数13→154、27→183，歧义261→153、291→178，但最大候选速度仍19.70/18.55m/s，缺目标真值、不同轨迹集合不能当正确率或精度提升。无控制授权；宿主241通过、Noetic238通过/3跳过。见 docs/experiments/planning/dynamic_association_experiment.md 和 docs/evidence/p4_dynamic_association_experiment.json。

2026-10-27 迭代 56：实现LiDAR连通聚类、歧义拒绝的一对一候选关联与显式界短时预测盒；两场各20帧重放产生大量歧义261/291，最大候选速度约19.95/18.71m/s，不能当真实车辆运动或安全占据。帧使用最早估计括号而非计算完成时刻，未做逐点补偿/在线控制；宿主239通过、Noetic236通过/3跳过。见 docs/experiments/planning/dynamic_lidar_candidates.md 和 docs/evidence/p4_dynamic_lidar_candidates.json。

2026-10-27 迭代 55：复用同一不可变左图的门边提取，跨图缓存拒绝；两场历史回放11帧候选逐项一致。200ms在线实验131对、6次及时检查、首次1条非空在线轨迹但仅1次观测且剩约2ms；150ms场17对仅1次及时检查、结果为空。未证明连续实时性或门准确，未授权控制；宿主234通过、Noetic231通过/3跳过，见 docs/experiments/perception/gate_shared_edges.md 和 docs/evidence/p3_gate_shared_edges.json。

2026-10-27 迭代 54：只读在线接通局部门候选、IMU/GPS历史位姿与世界门关联，保留原lease并再次检查输出；两场200ms实验配对131/128组，仅6/5次及时候选检查，关联1/3次均为空，非空候选未形成在线轨迹。缺历史括号、估计不健康与过期拒绝均保留；运行后增强审计重核轨迹lease。宿主232通过、Noetic229通过/3跳过；见 docs/experiments/perception/gate_tracks_online.md 与 docs/evidence/p3_gate_tracks_online.json。

2026-10-27 迭代 53：新增门边区域 SGBM，保留全图坐标和源lease、区域外UNKNOWN；两场历史图11帧候选数与全图一致，1个中心差0.077m，离线局部中位0.056–0.060s。在线200ms实验131对中11次限期内检查、3次非空候选、111次处理拒绝；默认150ms场13对全拒绝。无控制、无门真值及真实净空验收。宿主228通过、Noetic225通过/3跳过；见 docs/experiments/perception/gate_roi_online.md 与 docs/evidence/p3_gate_roi_online.json。

2026-10-27 迭代 52：实现门候选按历史姿态转换世界坐标及有界一对一多帧关联；歧义、重复、过期、跨epoch拒绝，关联不续源lease。两场历史飞行候选分别连续关联3/4帧，各首帧缺状态括号拒绝；重放使用最早状态括号而非实际处理结束时刻，图像链已知超时，不证明在线或真实门几何。宿主222通过、Noetic219通过/3跳过；见 docs/experiments/perception/gate_track_replay.md 和 docs/evidence/p3_gate_tracks.json。

2026-10-27 迭代 51：实现红橙竖直门边与同图诊断视差的名义3D候选，保留源时间并拒绝裁切/不一致深度；两场历史飞行抽样11帧中9帧产生候选、2帧无候选，另1帧未配对。缺真值/误报集，不代表识别准确；计算中位约0.29–0.34s、超过图像寿命，未接在线或控制。宿主214项通过、Noetic211项通过/3项跳过；见 docs/experiments/perception/stereo_gate_candidates.md 和 docs/evidence/p3_stereo_gate_candidates.json。

2026-10-27 迭代 50：实现官方当前终点输入的稳定确认、接收时效、epoch 与非零时间戳重复拒绝；三场只读分别接收120/100/100条，输出稳定目标，第二场1条因IMU未就绪拒绝。所有已接受目标stamp=0且frame_id为空，禁止虚构采样时间或以目标变化确认换段；坐标语义和控制可用性未验收。前两场后加非零时间戳去重并用第三场复核；宿主210项通过、Noetic207项通过/3项跳过。见 docs/experiments/planning/goal_observation.md 与 docs/evidence/p3_goal_observation.json。

2026-10-27 迭代 49：新增显式半分辨率 ORB/LK 候选及匹配内参缩放；离线三场共同帧相对全分辨率 PWM 误差中位0.014→0.030m、VEL 0.014→0.017m、另场0.015→0.018m，部分精度下降。在线默认150ms场次4次估计全部过期；200ms场次58次全部过期，计算中位97ms、图像stamp至检查中位243ms。未更改默认方法或授权控制。宿主205通过、Noetic202通过/3跳过，见 docs/experiments/estimation/visual_motion_half_scale.md 和 docs/evidence/p2_visual_motion_half.json。

2026-10-27 迭代 48：实现只读在线双目视觉相对运动链、容量1最新帧队列及前后原始时效核验。seed2151/200ms 130对、31次估计全部过期，计算中位219ms、源stamp至结果检查中位351ms；seed2152/默认150ms仅6对、1次估计也过期。ROS白名单/计龄审计通过但时效不通过，未融合或发控制。seed2150入口漏传settings失败保留并修复；宿主204项通过、Noetic201项通过/3项跳过。见 docs/experiments/estimation/visual_motion_online.md 与 docs/evidence/p2_visual_motion_online.json。

2026-10-27 迭代 47：稀疏双目候选增加 ORB 关联后双向 LK 亚像素细化，原 ORB 默认不变；同图、共同成功帧的 PWM 平移误差中位数0.052→0.014m（22组），VEL 0.037→0.013m（21组）；另一低速悬停记录0.023→0.015m（12组），部分帧变差。首次合成测试失败与后续修正已记录；宿主200项通过、Noetic197项通过/3项跳过。约141–151ms离线中位数不证明在线时效；未融合/授予控制。见 docs/experiments/estimation/stereo_odometry_lk.md 与 docs/evidence/p2_stereo_lk_flight.json。

2026-10-27 迭代 46：用隔离真值评测两场既有实际飞行的双目相对运动。PWM 28对配对图中23个相邻估计通过、4次拒绝，平移误差p50/p90/最大0.051/0.177/0.306m；VEL 23对中21次通过、1次拒绝，误差0.037/0.080/0.103m。实际位移同量级，不能用于融合授权。估计与真值评测分进程执行；图像仅用合法输入。宿主199项通过、Noetic196项通过/3项跳过；见 docs/experiments/estimation/stereo_odometry_flight_replay.md 和 docs/evidence/p2_stereo_flight_replay.json。

2026-10-27 迭代 45：实现稀疏双目相对运动候选，ORB 双向关联、三角化和 PnP RANSAC 含机体/相机杠杆臂；两场留存图像各5对完成估计，和同场 ESKF 平移差约0.025–0.103m、旋转差约0.014–0.054rad，ESKF非真值。宿主197项通过，Noetic194项通过/3项跳过。属于离线诊断，未融合定位、无控制资格；无 GPS 实际飞行、动态场景、标定与实时性仍待验证。见 docs/experiments/estimation/stereo_odometry.md 和 docs/evidence/p2_stereo_odometry.json。

2026-10-27 迭代 44：接通只读历史位姿、LiDAR 滚动占据图和静态规划诊断，按记录到达时间回放两场12帧；6帧停止时域不足、6帧运动学界拒绝，全部无候选且不授予控制。专项5项宿主/Noetic通过，宿主194项通过、Noetic191项通过/3项跳过；首次宿主回放缺 rospy 失败，在 Noetic 重跑成功并保留失败。官方两份规则 PDF 摘要与基线一致。无可信 FREE、标定、实时性或比赛验收；见 docs/experiments/planning/lidar_static_probe.md 与 docs/evidence/p2_lidar_static_probe.json。

2026-10-24 迭代 43：实现名义扫描头位姿对齐的 world_ned 端点与有界滚动 OCCUPIED 图，保留逐命中原始期限，空/重复帧不续期、容量失败原子拒绝、epoch 清空。两场12帧留存扫描变换与独立齐次计算/体素索引一致，每帧4528–4852个占用体素，计算段中位约16.32ms，不宣称在线有效期或标定通过。几何探针11未知/1占用，候选规划6停止时域不足/6运动学拒绝；无FREE、无控制。新增12测试，宿主189通过；Noetic186通过、3跳过。326文件快照及42份原输入独立核验。见 docs/experiments/planning/rolling_world_endpoints.md 与 docs/evidence/p2_rolling_world_endpoints.json；逐点补偿、可信地图及P1/P2仍未验收。

2026-10-24 迭代 42：完成五次局部参考候选与静态选择，保持初始 p/v/a、路点归零/C2 连接，用导数控制多边形细分取得全区间速度/加速度界，再检查完整停止参考；输出仅发不超出源状态的短租约。未知、时间/状态失效及预算不足不产生轨迹。新增 15 项测试，宿主 177 项通过；Noetic 174 项通过、3 跳过。六场合成重放均符合预期，绕墙规划 10 次中位约 19.28ms，322 文件快照独立复核。未接 PWM、未创造真实 FREE；P1/P2 与在线穿门未验收。见 docs/experiments/planning/static_local_planner.md 与 docs/evidence/p3_static_local_planner.json。

2026-10-24 迭代 41：完成现有轨迹/三态地图契约之间的连续静态扫掠核验，按机体盒、跟踪偏差与连续加速度偏离界检查沿途体素及其接触时段，未知/过期/其他 frame/epoch/预算不足均拒绝。新增 12 项测试；宿主 162 项通过，Noetic 159 项通过、3 跳过。独立合成重放 5 场景全部符合预期，清晰输入重复 100 次中位约 0.272ms；317 文件快照独立复核。本轮推进规划基础模块，未生成真实 FREE 或接入 PWM；P1/P2、在线穿门仍未验收。见 docs/experiments/planning/static_swept_volume.md 与 docs/evidence/p3_static_sweep.json。

2026-10-24 迭代 40：扩展到几何采样/坐标/值链，合计 411 层请求约束。先导场只约束搬移输出，inspector 暴露 16 条 Half→Float 坐标，失败保留；补齐输入精度及构建后审计，最终场 16 个可见采样坐标均为 Float。但对四种数值参考仍为 10/12，0000/0001 失败，加掩码离线中位约 159.64ms，未接在线。宿主 150 项通过；Noetic 147 项通过、3 跳过；310/312 文件归档、两场各39份输入及引擎摘要独立核验，官方两份 PDF/README 今日重取摘要未变。见 docs/experiments/perception/stereo_geometry_precision.md 与 docs/evidence/p2_stereo_geometry_precision.json；几何精度约束不足以独立解决模型偏差，P1/P2 仍未验收。

2026-10-23 迭代 39：新增可选 sensitive_fp32/严格精度约束，真实引擎匹配 92 层；12 组对四种参考均为 11/12，0000 掩码覆盖仍失败，不能用共同像素误差改善代替覆盖一致。离线双向/加掩码中位数约 117.45/144.89ms。单独对原 FP32 输出舍入 FP16 的 12 组均通过，说明并非仅最终舍入；inspector 确认 16 个几何采样使用 Half 坐标，与原几何 FP32 路径不同，留待受控验证。两次 SDK 接口预检失败保留并修正。宿主 146 项通过；Noetic 143 项通过、3 跳过；308 文件归档与39份原输入摘要重核通过。见 docs/experiments/perception/stereo_mixed_precision.md 与 docs/evidence/p2_stereo_mixed_precision.json；未接在线或控制，P1/P2 未验收。

2026-10-23 迭代 38：复用修复后的同一 ONNX 构建实际 FP16 引擎，12 组对原 AMP/FP32、ORT FP32 和修复 TRT FP32 均只 10/12 通过，0000/0001 失败保留；不能认为 FP32 修复自动解决低精度误差。离线双向/加掩码中位数 95.15/121.96ms，未证明在线 150ms lease。重新取得官方附件列表、两份 PDF 与模拟器 README，原件摘要与基线一致。305 文件源码归档和父提交逐文件相符，39 份输入摘要与引擎/图摘要通过独立核对。本轮只追加离线证据和说明；未接在线或控制。见 docs/experiments/perception/stereo_frozen_fp16.md 与 docs/evidence/p2_stereo_frozen_fp16.json；下一步受控精度约束，P1/P2 未验收。

2026-10-23 迭代 37：用原 ONNX 的 ORT CUDA、8 形状独立采样算子和特征前缀对照，将 FP32 转换偏差定位至 Fourier 位置编码分支。可选固定投影前形状网格保留原学习投影与步长，12 组原 PyTorch FP32 正反向原始结果零差；新完整 TRT FP32 对原 FP32 最低 IoU 0.99993066、共同像素最大 P99 0.00105286px。旧 AMP 兼容门限仍只 11/12 通过，保留失败，约 237/262ms 仍未解决时效。宿主 146 项通过；Noetic 143 项通过、3 跳过；11 份不同版本源码归档逐文件重核，原输入和引擎摘要复核通过。未接在线或控制。见 docs/experiments/perception/stereo_conversion_diagnosis.md 与 docs/evidence/p2_stereo_conversion.json；下一步同图 FP16，P1/P2 未验收。

2026-10-23 迭代 36：固定 TensorRT 10.13.3.9 隔离环境，完成官方单 ONNX 导出、两个真实引擎和 12 组同图对照。FP16/FP32 双向中位数约 95/237ms，加掩码约 123/262ms；相对原 AMP 数值门限仅 11/12、6/12 通过，两者均保留失败且未接在线。首组导出替换对原 FP32 差为零，额外 FP32 PyTorch 参考仍显示引擎偏差，需进一步定位而非认定 FP32 修复。新增可选关闭 AMP 的参考路径，默认首对逐字节回归一致。宿主 142 通过；Noetic 139 通过、3 跳过。引擎两场同一 291 文件归档，参考独立归档；缓存路径先导失败保留。见 docs/experiments/perception/stereo_tensorrt_candidate.md 与 docs/evidence/p2_stereo_tensorrt.json；P1/P2 继续未验收。

2026-10-23 迭代 35：实现无控制的异步学习双目实验，独立 GPU 进程、有界字节传输、一个处理中/一个最新待处理项，原始有效期不续期。两个新场次各 10s：200ms 实验 56 对、28 份结果全部过期，图像头至检查中位数约 375ms；150ms 默认 20 对，19 对发送前过期，唯一结果也过期。独立审计两场原始首份载荷、全部时效/身份、图与队列通过，GPU0 同场共用确认；不证明控制或几何实时性。宿主 139 项通过；Noetic 136 通过、3 跳过；同一 282 文件归档独立重核，原环境/权重/源码未变。先导审计语法失败保留并修正后重跑。见 docs/experiments/perception/learned_stereo_live_latency.md 与 docs/evidence/p2_learned_stereo_live.json；优先降低推理/传输成本，P1/P2 未验收。

2026-10-23 迭代 34：跑通官方 C-Fast-FoundationStereo 实际 GPU 与 SGBM 离线对照，固定源码/权重和隔离 Python3.12 环境。两开发种子共 12 组，双向推理、原图单位和共同纹理门限；独立参考不依赖任一视差结果，1,412 个相同交集点的名义绝对视差差中位数 SGBM/FFS 为 0.297/0.233px，P90 为 0.558/0.606px；新增覆盖仍有较大差值，不认定精度/可信净空。离线计算中位数约 282/153ms，未计 ROS/模拟器争用，未接入控制。首对重复逐字节一致，273 文件归档和上游归档独立重核，原输入/代码/权重不变。宿主 133 项通过；Noetic 130 通过、3 跳过，旧 NumPy 非有限值兼容问题已修正并重跑。见 docs/experiments/perception/learned_stereo_comparison.md 与 docs/evidence/p2_learned_stereo.json；P1/P2 未验收。

2026-10-23 迭代 33：新增同场双目/LiDAR/原始 IMU-GPS/ESKF 联合记录，左右头差≤5ms，扫描分别距两图头≤20ms，显式 200ms 图像实验预算，原 lease 不续期。两场各 10s/6 组，12 组载荷独立解码、元数据/时窗和三份历史位姿重放一致；估计头位姿对齐后的每组稀疏视差差绝对值中位数约 0.28–0.35px，只是严格有效覆盖子集的诊断，不认证外参、曝光、逐点运动或真实精度。raw 队列无丢弃，仍声明 ROS/latest-only 记录有损。124 项宿主测试通过；Noetic 121 项通过、3 项 Git 测试跳过。两场运行源码和原环境摘要一致、归档独立重核，捕获后仅追加异常值测试。证据见 docs/evidence/p2_joint_sensors.json 与 docs/experiments/perception/joint_sensor_capture.md；没有生成 FREE 或控制输入，P1/P2 未验收。

2026-10-23 迭代 32：增加可追溯的名义相机/LiDAR 几何，明确 FRD/光学轴、安装偏移、前后双目左右顺序；仅模型测试通过，不宣称米制标定。两份真实前视输入得到 863/852 对互相确认特征、805/785 个基础矩阵内点，全部匹配垂直差 P95 为 1.20/1.44px，统计前未垂直预过滤。仅支持后续几何核验，仍可能沿极线错配，不生成可信净空。113 项宿主测试通过；Noetic 110 项通过、3 项 Git 测试跳过。两个几何实验与默认 SGBM 路径回归共三份 254 文件归档独立重核，输入和配置摘要不变。证据见 docs/evidence/p2_stereo_geometry.json 与 docs/experiments/perception/stereo_geometry_baseline.md。下一步同场联合传感器对照；P1/P2 未验收。

2026-10-23 迭代 31：增加 1s/256 条 ESKF 历史位姿缓存，要求新鲜当前状态、同 epoch 和健康历史括号，不外推，不把历史位姿作为新的当前控制状态。位置线性/姿态 SLERP，拒绝明显估计跳变；原源协方差保留但不宣称已标定插值误差。两场前视左图头只读查询 182/71 次，历史匹配 179/68 次，均保留 3 个启动拒绝；完整源状态重放 182/182、71/71 一致，查询 P99 约 0.48/0.61ms。103 项宿主测试通过；Noetic 100 项通过、3 项 Git 测试跳过；契约收紧后各重跑 10 项相关测试通过。两个 248 文件归档独立重核，原环境不变。可选历史挂接默认关闭，图像预算未变，尚无外参/曝光标定、真实投影或融合。证据见 docs/evidence/p2_pose_history.json 与 docs/experiments/estimation/historical_pose_observation.md；P1/P2 未验收。

2026-10-23 迭代 30：实现仅像素单位的 SGBM 离线诊断基线，正反一致性与双侧纹理检查保留 NaN/UNKNOWN，不换算深度或生成自由空间。合成 8/16px 位移恢复、遮挡/纯色/垂直错位拒绝测试通过；配对契约禁止跨 epoch 和延长源有效期。两份真实首对输入严格有效覆盖约 8.95/8.87%，单线程中位耗时 275/328ms，计算已超出 200ms 实验图像有效期，不接入在线深度。95 项宿主测试通过；Noetic 92 项通过、3 项 Git 测试跳过；契约收紧后各重跑 10 项相关测试通过。同一冻结代码的两个 242 文件归档与原始输入独立重核，三次重复输出一致。证据见 docs/evidence/p2_sgbm_baseline.json 和 docs/experiments/perception/stereo_sgbm_baseline.md；真实深度精度、标定和 P1/P2 验收仍开放。

2026-10-23 迭代 29：新增有界前视双目头时间戳配对，以 IMU 为时钟，逐图像记录到达/处理年龄；来源按订阅话题识别，不将空 header.frame_id 当成标定 TF。默认 150ms 两场各仅 1 对后触发过期保护，失败保留。显式 200ms 只读实验两场完成 10s，182/181 对，最大 IMU 年龄约 189/192ms；左右首帧与 cv_bridge 逐像素一致。默认保持 150ms，不把头时间一致等同曝光同步或可信深度。91 项宿主测试通过；Noetic 88 项通过、3 项 Git 测试跳过。共享启动器默认 LiDAR 3s/29 帧回归通过，五份源码归档独立重核、原环境不变。证据见 docs/evidence/p2_stereo_pairing.json 和 docs/experiments/perception/stereo_pairing_observation.md；P1/P2 未验收。

2026-10-23 迭代 28：新增严格有界 PointCloud2 解码与独立在线 LiDAR 单帧端点占据，保留传感器坐标，不创建 FREE 或跨帧累积；未做世界变换/运动补偿，不接入控制。两场未插桩 10s 只读场次处理 96/98 帧，首帧 15745/15881 点与 ROS 解码器逐点匹配，图审计仅订阅 LiDAR、无控制/debug 输入；P99 处理耗时约 41.76/34.19ms，不是端到端时延认证。修复 Noetic 旧 NumPy 的空点云去重兼容问题后，85 项宿主测试通过；Noetic 82 项通过、3 项 Git 测试跳过。两份源码归档独立重核，原环境不变。证据见 docs/evidence/p2_lidar_endpoints.json 和 docs/experiments/planning/lidar_endpoint_observation.md；P1/P2 继续未验收。

2026-10-23 迭代 27（实验运行于 10-20）：官方 README 复核仍指向 12.0.0.5。新增显式 native-input 原生入口四路 float32 快照与原回调区间记录，仅用于本地诊断。两场入口分别 520/520、3125/3125 匹配发送值转换，线上 77/77、950/950 匹配；前者仍触发角速度保护，后者完成 14s。原型捕获采样至返回之间的释放，但实际调用开始未知，不归类为回调期间释放。修订版补齐实际区间与控制结束时刻，延迟排除退出持有尾部；原约 1.59s 的延迟解释撤回，原数据保留。两份 220 文件归档独立重核，源码/原环境运行前后不变。79 项宿主测试通过；Noetic 76 项通过、3 项 Git 测试跳过，三项原生集成测试通过。证据见 docs/evidence/p0_native_input.json 与 docs/experiments/control/native_input_observability.md；实际执行器读取和冲击因果未证明，P1 不通过。

2026-10-19 迭代 1：核对官方文档后建立纯白名单状态读取与 15 状态 ESKF。宿主机及 Noetic 容器 22 项单元测试通过；seed1001 的 8 秒只读观测生成 788 个状态（784 OK，初始化等待 GPS 的 4 个 LOST），10 个重复 IMU 时间戳被拒绝，无 GPS 拒绝，无控制发布。记录见 docs/evidence/p0_seed1001_state.json。该验证仅证明链路运行，不能证明定位精度或悬停。

2026-10-19 迭代 2：实现协作式单发布者租约、同 ROS 场次模式锁、ROS 图冲突检查和失败锁存指令门（范围、100Hz 上限、过期、epoch、序号）。26 项单元测试通过。新增有界本地 PWM 辨识，宿主启动全新模拟器并在实验结束/失败后关闭该场次；无已验收失联悬停策略，不能用于比赛部署。seed1002 发出 125 条有效指令，collective 0.2/0.25/0.3 对应竖直比力约 -11.02/-13.60/-15.60m/s²，达到 1.2m 位移限制后正常触发实验中止并关闭模拟器。证据见 docs/evidence/p0_seed1002_pwm.json；这证明有限范围 PWM 能够驱动电机，不证明全范围、旋向、首次接口锁定或闭环悬停。

2026-10-19 迭代 3：seed1003 的逐电机 +0.003 PWM、0.1s 脉冲确认 FRD 力矩符号：roll=(-,+,+,-)，pitch=(+,-,+,-)，yaw=(+,+,-,-)，109 条指令，实验正常结束。按官方参数建立暂定转/秒单位推力模型，与 seed1002 响应相符，但不把单位推断当成完整动力学标定。实现 collective 优先限幅混控、已实现力矩反馈、SE(3) 反馈、积分限幅与饱和冻结；32 项测试通过。seed1004 运行 10s 升高 1m 后悬停，697 条 PWM 指令，无保护中止；4s 后估计状态跟踪 RMSE 为 (0.107,0.079,0.038)m。未记录独立真值，不宣称真实精度或 P1 已通过。小型证据在 docs/evidence/p0_seed1003_motor_signs.json 和 p1_seed1004_hover.json。

2026-10-19 迭代 4：加入独立真值进程和飞行后离线插值评测，检查控制节点的实际订阅白名单。34 项单元测试通过。seed1005 的 14s 悬停真值匹配率 100%，4s 后真实位置跟踪 RMSE=(0.054,0.071,0.029)m，估计位置 RMSE=(0.024,0.026,0.019)m；seed1006 的 14s x 方向 +0.4/-0.4m 阶跃全程无保护中止，真实跟踪 RMSE=(0.340,0.046,0.024)m，指标包含阶跃瞬间误差；估计位置 RMSE=(0.019,0.023,0.026)m。后一轮已将指令计时移到 publish 后，最短间隔 10.43ms，P99 间隔 24.57ms。前一轮 loop 起点的间隔含图查询抖动，不能用于判断真实发布限频。指标和订阅审计见 docs/evidence/p1_seed1005_hover_truth.json、p1_seed1006_step_truth.json。这两个是开发种子，不是冻结的留出集；尚未满足失联恢复、实测制动和独立 VEL 对照门槛。

2026-10-19 迭代 5：独立 Docker 多阶段构建与默认持久只读入口，固定 OSRF Noetic digest，构建关闭网络，不依赖 beta 挂载；镜像内 34 项测试、ROS/NumPy/OpenCV/控制消息导入通过，无 master 时持续等待。docker image inspect 报告大小 1,163,189,792 bytes；开发镜像无飞行启动/30s 出发验收，不能提交参赛。核对发现官方 Base 的 Twist 版 VelCmd 与模拟器定义不兼容，已改为模拟器 commit 9f0afea 的 Header/vx/vy/vz/yawRate/va/stop 版，重新编译并记录 MD5=1a888a503939ba521aed68feee8eab6d；实际 VEL 连接仍待独立场次验证。证据见 docs/evidence/p0_deployment_image.json。

2026-10-19 迭代 6：独立 VEL 节点建立 TCPROS 连接（1 个订阅者），MD5 与修正后的模拟器消息一致，实际确认 body 速度、z 向上、yawRate 度/秒适配。与 PWM 共享同一小幅参考生成器，始终不同场次启动，36 项单元测试通过。seed1007 的 14s 同种子对照，两场均正常完成，真值匹配率 100%；PWM/VEL 的真实 x 跟踪 RMSE 分别为 0.311/0.322m（含阶跃瞬间），y 为 0.089/0.008m，z 为 0.032/0.006m；这是单次开发对照，不能推断统计性能优劣。控制输入均只有 initial_pose/IMU/GPS。证据见 docs/evidence/p1_seed1007_pwm_vel_pair.json。参考发生器这一版仍用 wall elapsed，后续改成 IMU 时间进度后须重新测量；wall 仅保留实验时长和 deadline。

2026-10-19 迭代 7：PWM/VEL 参考和 PWM 积分步长改为 IMU 时间；未来 GPS 先排队等 IMU，修复全零位置/四元数的拒绝顺序，坏 GPS 不得终止 IMU 传播。发布完成后更新限频基准，防止 publish 阻塞后赶发形成短间隔。40 项单元测试及 Python 语法检查通过。seed1008 的 150ms GPS_ZERO 注入（2 个零包）后恢复，12s 悬停完成，真实跟踪 RMSE=(0.032,0.072,0.046)m；seed1009 的 200ms IMU_DROP 在 10 个丢包后检测 STALE_IMU；seed1010 时间回退检测 IMU_CLOCK_RESET。后两场停止实验并由宿主关闭模拟器，仅证明故障检测，不是飞行失联恢复。三场源码哈希前后一致，最短发布间隔分别 10.61/10.64/10.58ms。证据见 docs/evidence/p1_sensor_faults.json。仍需独立监督/控制线程隔离、可执行恢复策略、实测制动与冻结批测。

2026-10-19 迭代 8：ROS 图 RPC 移到独立监督线程，控制循环只检查缓存新鲜度（300ms）；采用请求起始时刻保守计龄，图冲突锁存；先停止监督再注销发布者，避免退出竞态误报。新增仅面向本地悬停的 GPS 桥接：GPS age 超过 0.3s 时冻结位置/速度参考并停止积分，age >1s 或 LOST 拒绝；恢复后继续正常参考。状态与 GPS stamp 在同一个锁内读取，防止跨回调时间不一致。44 项单元测试通过，包含阻塞 RPC 与关闭竞态。seed1014 800ms GPS_ZERO（9 包）后恢复并完成 14s，正常→桥接→正常，实际跟踪 RMSE=(0.088,0.084,0.041)m，最大范数 0.283m；seed1013 30ms IMU_DROP（3 包）后恢复并完成 14s，实际跟踪 RMSE=(0.060,0.056,0.036)m。两场无监督/控制故障，源码哈希不变；证据见 docs/evidence/p1_hover_recovery.json。支持的仅是上述局部悬停短时异常，尚不能用于工厂 GPS 长期失效或持续 IMU 失联。

2026-10-19 迭代 9：SE(3) 增加世界偏航角速度到机体系的前馈，VEL 单位适配采用同一 rad/s 参考转换为 deg/s，实验增加机体角速度 <=1rad/s 的中止边界。46 项单元测试通过。seed1015 的 VEL/PWM 独立 14s 场次均完成 0.1rad/s×2s 的小幅偏航；真实偏航跟踪 RMSE 分别 0.0151/0.0306rad，VEL 响应增益支持 deg/s 单位。无控制/监督故障，真值匹配率 100%。证据见 docs/evidence/p1_seed1015_yaw_pair.json；尚需实际制动测量与冻结批测，不把单次响应验证扩展成高速转弯能力。

2026-10-19 迭代 10：增加连续位置/速度阶跃的低速制动辨识、持续低速阈值的真实停止判据、图像/LiDAR 场景快照和独立电机实际输出记录；debug 电机数据仅由评测进程读取，控制仍只读 initial_pose/IMU/GPS。49 项单元测试通过。seed1016 首次组合实验在 sim_elapsed≈4.9s（尚未开始偏航）触发 ANGULAR_RATE_LIMIT，没有制动样本；后续同种子静止悬停、单独制动和组合复测均完成，但**首次角速度突增根因仍未确认，不视为修复或 P1 通过**。单独制动 PWM 初速 0.310m/s、前向位移 0.263m、阈值内停止 1.008s；VEL 初速 0.537m/s、位移 0.428m、停止 1.191s。初速不同不能直接比较，测得的有效平均减速度不是瞬时保守下界，配置中的 verified braking 仍为 null。证据与失败保留于 docs/evidence/p1_seed1016_braking.json。允许输入 IMU 的 orientation 在本机运动观测中与独立真值接近，但目前仅记录用于标定，未进入滤波器。

2026-10-19 迭代 11：官方 PDF 原件已逐页核对并冻结 URL/MD5/SHA256，核心工程约束与设计一致。新场次启动前强制核对真实 GameConfig 碰撞/超时、RpcEnabled、碰撞透传及二进制/设置哈希。支持独立不可变镜像控制器，记录控制器与模拟器不同镜像 digest、控制源码 revision；独立镜像 16da241（1,163,205,947 bytes）内 49 项测试通过，seed1017 完成 14s 前移/制动/偏航，seed1018 完成 10s 悬停，未挂载 beta。当前宿主 50 项单元测试及 UUID 精确清理集成测试通过；seed1019 的传统容器路径也完成 8s 悬停。控制器超时按自有容器名/精确 run UUID 清理，邻近进程不受影响，readiness 探针也携带 run UUID。证据见 docs/evidence/p1_standalone_image.json；原先未解释角速度突增仍未关闭，不标记 P1 通过。

2026-10-19 迭代 12：添加冻结参数/源文件哈希的开发复现协议与批次报告；故障发生时保留最新状态、原始 IMU、估计偏置、是否成功读取及发布间隔。51 项单元测试通过。8 次 14s 前移/制动/偏航（1016 重复 5 次，2021/2022/2023）全部完成，源文件哈希始终不变，机体角速度峰值 0.261–0.414rad/s。随后 seed2024 起飞约 1.18s 触发 ANGULAR_RATE_LIMIT，原计划 6s 后的 IMU_ROLLBACK 尚未开始（注入包数 0）；原始俯仰角速度约 1.813rad/s、比力 z≈-16.87m/s²，而同刻电机实际反馈仍在约 0.184–0.190，未发现大幅指令跃变。该事件已完整保留，不能把 8 次正常复测当作原失败已修复。证据见 docs/evidence/p1_frozen_reproduction.json。另修复 enter_env.sh 对非 TTY 标准输入的转发并实测管道 Python 脚本可执行。

2026-10-19 迭代 13：补齐经本地协议验证的 MeterReport 兼容定义，新增只读服务头审计模式；seed2025 在线服务 MD5 与本地一致，未发送业务请求；Noetic 两项序列化测试通过。正式上报业务语义和权限保持未验收。预检新增 ROS 插件 SHA256，防止主程序未变但接口插件被替换。证据见 docs/evidence/p0_meter_report_contract.json；P1 物理冲击问题仍待定位。

2026-10-20 迭代 14：增加隔离进程的有界相机/LiDAR 连续记录，以及离线实际电机反馈积分与 IMU 动力学残差诊断；新增两项残差测试。seed2024 PWM 起飞再次触发 ANGULAR_RATE_LIMIT（约 1.33s），同种子独立 VEL 完成 10s，seed1016 PWM 制动/偏航完成 14s。三场源文件哈希均前后一致，记录进程无故障。失败瞬间暂定模型的角动力学残差峰值约 1.85Nm，同期反馈俯仰力矩约 0.0011Nm；残差不是碰撞分类器，也不证明时延/电机模型已标定。LiDAR 近场平面随离地远离机体，不能当成静态机体回波剔除。公开话题没有碰撞事件接口；参考上游 AirSim 接地代码仅形成调查假设，不证明本机根因。证据见 docs/evidence/p1_scene_trace_diagnosis.json，P1 保持未验收。

2026-10-20 迭代 15：新增仅在新场次、控制发布者创建前使用的可选静止初始化。要求超过 1s 连续静止 IMU、至少 7 个有效 GPS、一致的初始姿态；以 GPS 均值初始化位置、静止约束初始化速度、均值初始化陀螺偏置，不把不可观的加速度偏置当成已标定。保留保守协方差，不改变 epoch/时间戳，不允许重复或飞行中重置。55 项单元测试及 Noetic 新增测试通过。seed2024 窗口 106 个 IMU/10 个 GPS 通过检查，但起飞约 3.49s、估计 z≈-0.622m 后仍触发角速度保护，原始俯仰角速度约 1.675rad/s。初始化收敛不是该物理突增的充分解释，功能保持实验开关，P1 不通过。证据见 docs/evidence/p1_stationary_bootstrap.json。

2026-10-20 迭代 16：独立评测器增加完整频率 IMU、风速与 ROS 日志，离线残差限定在控制开始至最后指令/故障之间，避免把退出后持有指令的运动当成闭环故障前响应。6 次 seed2024 实验中 5 次完成、1 次未开启静止初始化的起飞在约 0.26s 发生俯仰角速度突增；6 场风速记录全部为零，未收到 ROS 事件日志。失败时 IMU 角速度从约 0.034 突增至 1.860rad/s，实际 PWM 反馈仍在约 0.184–0.187；不能据此认定碰撞或排除动力衰减场。所有运行源哈希不变，证据见 docs/evidence/p1_full_rate_imu_wind.json，根因与 P1 验收继续开放。

2026-10-20 迭代 17：增加可选局部角速度恢复监督：健康状态下触发后冻结位置/偏航目标、停积分并提高有界角速度阻尼；连续稳定 0.35s 后保持原地，不恢复比赛任务。硬边界为 2.5rad/s、0.35rad 倾角、距触发点 0.8m，恢复超时 3s；失定位/跨 epoch/越界中止。80Hz 控制与假设 20ms 电机迟滞的刚体模型在三轴 1.8/2.3rad/s 的六种情况通过，3.7rad/s 超出该模型恢复范围，未扩大边界掩盖失败。58 项单元测试及 Noetic 新增测试通过。seed2030 的一次约 0.50Nm 单周期俯仰脉冲产生约 0.86rad/s 角速度，约 0.456s 后进入保持；真值倾角峰值约 0.059rad、位移约 0.084m，完成 12s。随后 seed2024 两次 14s 无外加脉冲场次完成，但未出现自然冲击，不能作为大冲击恢复证据。控制器输出有效车辆模型快照供离线评测，历史文件用源码哈希防止参数漂移。证据见 docs/evidence/p1_angular_recovery.json。原物理冲击、持续 IMU 失联回退和 P1 总体验收仍未关闭。

2026-10-20 迭代 18：基准参考生成移至可选独立 spawn 进程，最新值队列容量为 1，不在控制循环中等待计算；按源 IMU 时间与请求开始 wall 时间保守计龄。超过 80ms 传感器时间/150ms wall 有效期即用新鲜 IMU/GPS 闭环保持当前位置/偏航并停积分，参考恢复后仍保持，不自动跳回旧轨迹。工作进程无 ROS 发布者，并绑定父进程死亡信号。60 项单元测试、Noetic IPC 测试及强制父进程终止清理测试通过。seed2031 正常参考 12s 与阶跃中参考进程阻塞约 500ms 的 14s 场次均完成；后者 33 次过期观测、正确进入 REFERENCE_HOLD，8s 后参考坐标保持不变，工作进程退出无遗留，源哈希前后不变。证据见 docs/evidence/p1_reference_process_isolation.json。该验证依赖健康 IMU/GPS，不是持续 IMU 丢失恢复；物理冲击根因与 P1 总体验收仍未完成。

2026-10-20 迭代 19：独立镜像 e14b265（约 1.163GB）构建通过，构建脚本自动执行镜像内 60 项单元测试并核对 <15GB，MeterReport 编译 MD5 与已核实协议一致。network=none、无挂载的默认只读观察器观察 3s 仍运行，没有开启比赛控制。两次镜像控制器只挂载各自输出目录，均实际检测约 500ms 参考进程卡顿并进入保持；seed2033 随后在约 8.03s 再次触发已有未解释角速度冲击，seed2034 完成 14s。首次失败完整保留，不能用后一场完成掩盖。证据见 docs/evidence/p1_standalone_reference_worker.json；部署与 P1 验收仍未通过。

2026-10-20 迭代 20：增加健康静止悬停下的一条集体 PWM 激励（0/0.4/0.6/1），正常混控上限保持 0.6；未成功发出激励的实验不算完成。新增独立 ROS 指令订阅，启动同时确认 IMU 提供者也是 PWM 后端订阅者，诊断订阅者不能掩盖后端断连；旧不可变镜像默认关闭新增指令订阅，8s 兼容实验完成。63 项单元测试与 Noetic 三项新增测试通过。五次线上核对中一场 0.6 激励前约 2s 再次出现角速度冲击，另四场完成，累计 3417 条线上指令与发送日志逐位匹配（考虑 rospy 自动重写 Header.seq）。0 与 1 端点线上值及相应 IMU 响应已记录，但单周期响应不能证明稳态满量程曲线。debug PWM 的时间分辨率不足，已撤回历史“实际输出平稳”的推断并保留原始数据。证据见 docs/evidence/p0_pwm_wire_observability.json；根因与 P1 总体验收仍开放。

2026-10-20 迭代 21：修正指令审计的 float32 精度错误，按官方四个 float64 字段逐位重核 3417 条线上记录，全部匹配；新测试明确拒绝精度截断。Noetic 序列化测试验证实际 PWM 载荷为 32 字节。只读插件接口检查确认输入 double→float 内部转换，以及 debug PWM 值和消息时间戳分别来自电机查询与 IMU 查询，不保证同一采样时刻；该事实支持上一轮的观测边界更正，不证明物理冲击根因。官方 README 重新核对仍指向 12.0.0.5，原模拟器与配置未改。证据见 docs/evidence/p0_pwm_interface_precision.json。

2026-10-20 迭代 22：增加仅本地使用的两函数桥接时序诊断，源文件/二进制摘要入清单；observe 只记录入口时序，serialize 对这两个调用加互斥。两种模式都会改变运行时序，统一标记 P0_INSTRUMENTED_BRIDGE_DIAGNOSIS、acceptance_eligible=false，不进入部署镜像。原模拟器文件与规则设置运行前后校验一致，参数内容不读取或修改。原生 mock 验证透传及跨线程互斥；实际 observe 场次记录 27 次重叠入口，serialize 为 0，两场控制均完成，但 observe 丢失一条独立指令记录，严格审计判失败，保留该限制。未插桩默认启动的服务握手复核完成。此结果只证明并发存在，不证明悬空指针或物理冲击根因。证据见 docs/evidence/p0_bridge_concurrency_probe.json。

2026-10-20 迭代 23：每场实验启动前保存确定性 source_snapshot.tar.gz 与摘要，保留未提交/未跟踪但未忽略的源码、配置和执行权限；源码在归档中变化则拒绝启动，禁止覆盖旧归档。实际只读服务握手场次保留 201 个文件，独立解包逐个重算 SHA256 与启动清单一致，未发控制或上报业务请求。宿主 66 项单元测试通过；Noetic 63 项通过，3 项依赖 Git 的宿主归档测试跳过（容器无 Git）。快照范围不包含模拟器、容器和忽略的模型/数据，相关二进制仍需单独摘要。证据见 docs/evidence/p0_source_archive.json；P1 保持未验收。

2026-10-20 迭代 24：冻结开发种子 2024/2041，每种子三次原始/observe/serialize 轮换对照，共 18 场；205 文件源码内容、探针构建与原模拟器摘要均一致，19 份源码归档逐文件独立重核。原始 2/6、observe 3/6 触发角速度保护，serialize 0/6；五次故障线上载荷审计均通过且独立姿态确认运动。另两场完成控制但漏录指令，严格审计失败，分别记录而不混称物理故障。三个 observe 故障最近重叠入口在对应姿态消息到达前约 15–20ms，支持继续调查桥接所有权，但不证明 use-after-free 或原始环境修复。证据见 docs/evidence/p0_bridge_frozen_comparison.json 与 docs/experiments/control/bridge_concurrency_investigation.md。P1 仍未通过，下一步验证参数借用/销毁/消费存活期。

2026-10-20 迭代 25：增加独立 lifetime 编译变体，命令参数地址与原调用透传，记录原控制块释放和 Command 交接，不读取载荷/游戏对象；自有双线程 mock 验证两种构造入口及释放前后顺序。72 项宿主单元测试通过；Noetic 69 项通过、3 项宿主 Git 测试跳过，两项原生集成测试通过。8 场冻结对照中，四场 lifetime 的两场各捕获一次参数借用完成后被另一线程释放、仍经 Command 交接的时序；探索场次另捕获一次。全部控制完成，一场线上记录缺 seq479，严格审计失败。211 文件源码和原环境摘要一致，9 份归档独立重核。Command 原构造函数只存裸指针。已复现存活期问题，但未观察消费端实际读取，历史冲击因果仍未证明；P1 不通过。证据见 docs/evidence/p0_bridge_lifetime.json。下一步验证主控制器的瞬态角速度恢复能力。

2026-10-20 迭代 26：增加显式 fast 恢复候选（姿态/阻尼 4/3），standard 默认仍为 1/2，硬边界 2.5rad/s/0.35rad/0.8m/3s 不变。128 个固定目标探索模型用于配比筛选；真实状态机的 2.3rad/s、24 组延迟/滞后/惯量偏差组合通过，但不把模型视为实飞包络。两批分级实测均首场停止：v2 先恢复保持导致脉冲未发，v3 已发 0.5Nm 脉冲后触发 2.862rad/s 硬保护；0.8Nm 均未执行。fast 未通过实测，只保留为显式实验选项。standard 单独复核完成 14s，峰值约 1.174rad/s、约 0.459s 后保持，960 条线上指令匹配。75 项宿主单元测试通过；Noetic 72 项通过、3 项宿主 Git 测试跳过。五份归档独立重核，原环境未改。证据见 docs/evidence/p1_recovery_gain_study.json 与 docs/experiments/control/angular_recovery_gain_study.md。P1 与大冲击根因继续开放。
