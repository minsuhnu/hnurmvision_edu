# 第二阶段课程知识底稿：第二~五讲 + 总结与考核

> 用途：为答辩 Word 文档与交互式 HTML 提供“课程知识”母本。**只读研究底稿**，不修改仓库源码、配置、权重与数据。
> 覆盖：第二讲（业务分析到程序 IO）、第三讲（装甲板检测：OpenCV 与神经网络入门）、第四讲（位姿、坐标与基础跟踪）、第五讲（弹道解算与开火）、总结与考核（四项测试、DPS、归一化、答辩）。
> 仓库基线：hnurmvision_edu，分支 sprint-20261201，HEAD 54560eb；最新权威数据文档为《2026-12-02 双模型考核评估报告》（下称《12-02 报告》）。

## 0. 证据等级、来源与冲突规则

### 0.1 证据标签

| 标签 | 含义 | 使用要求 |
|---|---|---|
| 【文档】 | 讲义、官方考核文件、仓库既有文档的原文结论 | 必须能指到“讲次+章节”或“file:line” |
| 【代码】 | 当前仓库代码/配置直接可读出的事实 | 给 file:line；代码可执行不等于实验已验收 |
| 【实测】 | 仓库归档的真实运行/复测数据（含仿真面板、日志统计） | 注明场景、协议、版本；旧协议的实测不能冒充当前成绩 |
| 【推断】 | 由公式/数量级/结构推出的结论，未直接测量 | 必须写“推断”，禁止在答辩中说成实测 |
| 【外部】 | 讲义外的 OpenCV/ROS2 官方资料或公开文献 | 只作 API 语义补充，不替代本项目证据 |

### 0.2 来源清单

| 代号 | 材料 | 位置（只读） |
|---|---|---|
| S1 | 第二讲 PDF 文本《从业务分析到程序 IO》 | /tmp/aim_doc/src/lecture02.txt（原 PDF 见任务书附件） |
| S2 | 第三讲《识别一块装甲板——OpenCV 和神经网络入门》 | 任务书附件（正文仅链接清单与任务） |
| S3 | OpenCV 基础教程（第三讲配套，3.2） | /tmp/aim_doc/src/3.2-OpenCV基础.md（下称“CV 教程”） |
| S4 | 第四讲《从观测到目标状态：位姿、坐标与基础跟踪》 | /tmp/aim_doc/src/第四讲 从观测到目标状态：位姿、坐标与基础跟踪.md |
| S5 | 第五讲《弹道解算与开火》 | 任务书附件（下称“讲5”） |
| S6 | 《总结与考核》（考核规则原文） | 任务书附件；仓库存档副本 |
| S7 | 当前仓库代码/配置 | include/、lessons/、src/、configs/、simulation/simulator/config.toml |
| S8 | 《12-02 报告》 | 20261202_双模型考核评估报告.md（冲突时最高优先级） |
| S9 | 仓库 README 与 docs/*.md 历史报告 | 只作对照；被推翻的说法必须标注【历史/已否决】 |

### 0.3 三条使用规则

1. **讲义给“定义与教学基线”，代码给“当前实现”，12-02 报告给“当前数据”**。三者冲突时：数据以 S8 为准，实现以当前代码为准，概念定义仍以讲义为准并说明演化。
2. **不把被推翻的说法当结论**：hybrid 旧 yaml 成绩、depth_sigma=600、修复前 QueryFailure 的旋转分数、端点亚像素默认开启、PnP 联合选解默认开启、开火朝向门控 0.85 等，均为【历史/已否决】，只在“冲突与负结果”一节引用。详见 §8。
3. **每个数字都带口径**：DPS 要说“best-of-2 / 20 s 面板 / 哪个仿真器版本”；误差要说“p50/p90、哪一场景、几个样本”；延迟要说“处理延迟还是全链路”。

### 0.4 已知资料局限（答辩时要敢于说明）

- 第三讲讲义正文在附件中只有链接与任务清单；本底稿的“传统视觉细节”以 CV 教程（S3）为骨架、用当前检测代码（S7）补工程细节，两者不同处见 §3.9。
- 第四讲讲义的内参、畸变、旋转矩阵推导大量以图片给出，文本不完整；本底稿按标准模型转写公式，并在 §4 标注。
- 讲义代码基线是“最简实现”（第四讲匀速、无延迟；第五讲 8 ms/仿真 delay=0），当前仓库已演化为卡尔曼+运动模型库+整车旋转估计+coast+门控；冲突见 §8。


---

## 1. 课程知识地图：五讲 + 考核的逻辑主线

### 1.1 一条数据处理流水线

```text
仿真器/相机 ──/image_raw、/vision_receive_data──► 第二讲 IO（ROS2 DDS/QoS、时间对齐、姿态插值）
   └─► SensorData{image(BGR), timestamp, imu_q, bullet_speed}
          └─► 第三讲 检测（OpenCV 灯条几何 / YOLO26n-pose）──► Armor{4 角点, large, confidence}
                 └─► 第四讲 选板 + IPPE PnP + 坐标变换 + 状态机 + 测速/运动模型 ──► Target{position, velocity}
                        └─► 第五讲 命中时刻预测 + 弹道解算 + 火控门控 ──► Command{control, shoot, yaw, pitch}
                              └─► 第二讲 IO 最终安全门控 ──/vision_send_data──► 仿真器
                                    └─► 计分面板 DPS（每发 10 伤害、射频量化、20 s 窗口）
反馈回路：云台 yaw/pitch/roll ──► poses_ 队列 ──► 按图像 timestamp 做 slerp 插值 ──► 下一帧 imu_q
```

一句话：**第二讲定义“输入/输出与边界”，第三讲解决“看见”，第四讲解决“定位与状态”，第五讲解决“打中”，考核用 DPS 量化“打得多好”。**

### 1.2 五讲对照表

| 讲次 | 解决的核心问题 | 输入 | 输出（类型） | 关键公式/机制 | 考核对应 | 代码入口 |
|---|---|---|---|---|---|---|
| 第二讲 | 程序对外输出什么、需要什么输入、如何与仿真器/实车解耦并长期稳定运行 | 图像、拍摄时刻、该时刻姿态、弹速；相机标定 | SensorData；Command | 四个必要输出（control/shoot/yaw/pitch）；Open/Read/Write/Close；Topic/Message/QoS；帧率与延迟；安全门控 | 无独立 DPS 权重，但四项的启动、时间对齐、通信、限位与退出都靠它；第二讲作业录屏（Open/Read/Write/Close） | lessons/lesson02_io.cpp；io/io_context.hpp；include/types.hpp:26-32,97-108 |
| 第三讲 | 从一张 BGR 图像里找出装甲板，输出四个角点 | cv::Mat（CV_8UC3，BGR） | vector<Armor>（corners 左上/右上/右下/左下、large、confidence） | 通道相减→阈值→轮廓→minAreaRect→灯条配对；或关键点网络；不涉及 3D | 四项全部的上游；检测覆盖率决定旋转/远静止上限；第三讲任务 1（OpenCV 或 NN 二选一）+任务 2（权重/曲线） | lessons/lesson03_detection.cpp:402-607（配对）、671-791（OpenCV）、793-884（pose） |
| 第四讲 | 由二维角点、相机参数、图像时刻姿态，求目标三维位置/速度并跨帧跟踪 | Armor；timestamp；imu_q；CameraCalibration；TrackingState | std::optional<Target>（position/velocity，m、m/s） | 针孔投影与畸变；PnP（X_c=R·X_o+t）；坐标链相机→云台→世界；状态机；差分/最小二乘测速 | 平移/旋转预测的基础；第四讲作业（PnP 与真值误差、250 ms 预测框、MP4） | lessons/lesson04_tracking.cpp:215-307（PnP 内核）、338-343（入口）；src/lesson04_runtime.cpp:761 起（选板/PnP/状态） |
| 第五讲 | 子弹到达时目标在哪、炮口抬多少、什么时候开火 | Target；timestamp；bullet_speed | Command（绝对 yaw/pitch，rad；control、shoot） | 命中时刻预测 p_hit=p+v·(Δt₁+delay+t_f)；弹道二次方程 tanθ；飞行时间迭代；pitch=25°−θ；火控到位判据 | 四项 DPS 的直接决定层；第五讲作业（静止+平移仿真录屏） | lessons/lesson05_aiming.cpp:122-266；include/fire_control.hpp:19-32 |
| 总结与考核 | 用统一规则衡量“自瞄好不好”，并给出改进方向与答辩要求 | 四项测试 DPS、作业记录、自由演示、答辩表现 | 量化总分 + 非量化评价 | DPS=伤害/时长；s_i=min(DPS_i/DPS_ref,i,1)；总分=Σw_i s_i；w=(20,20,25,35) | 期末：近静止 20 + 远静止 20 + 平移 25 + 旋转 35 | 20261202_双模型考核评估报告 §1；总结与考核 §三 |

### 1.3 考核与课程的映射（必须背熟的数字口径）

四项基本功能共 4 项，由“3 种运动状态 × 3 档距离”组合：

| 项目 | 目标状态 | 距离档 | 权重 | 课程链路主要考点 |
|---|---|---:|---:|---|
| 项目 1 | 静止靶 | 近 | 20 | IO 通、检测稳、PnP 准、弹道零位 |
| 项目 2 | 静止靶 | 远 | 20 | 远距小目标检测（灯条仅 ~11 px）、深度噪声、俯仰容差 |
| 项目 3 | 平移靶（示例 1 m/s 往复） | 中 | 25 | 差分测速、正弦/二次模型、提前量、延迟补偿 |
| 项目 4 | 旋转靶（示例 2 rad/s） | 中 | 35 | 换板、yaw 二义性、整车旋转建模、选板与开火门控 |

**【文档】S6 §三：**
- DPS = 统计时段内的有效命中伤害总量 ÷ 统计时长；有效命中以仿真器计分面板为准。仿真器射频与单发伤害对所有考生一致，所以 DPS 同时反映命中率与持续输出能力。
- 单项归一化：s_i = min(DPS_i / DPS_ref,i, 1)，DPS_ref,i 为**本次参加考核所有同学该项 DPS 的 90% 分位数**；超过参考值按满分计。
- 量化总分 = Σ_i w_i·s_i，权重 w=(20,20,25,35)，合计 100。示例：中距旋转实测 DPS=1.2、参考 2.0 → s=0.6 → 该项 21 分。
- 测试规则：**每项测 2 次取较高**；测试中不得手动干预云台、开火或程序参数（开始前允许改 yaml）；崩溃/失去响应时测试继续，可重启后用第二次机会；顺序为先静止、后平移、最后旋转，同运动状态由近到远。
- 非量化指标：作业提交记录、自由演示（可选）、答辩表现；综合评价信息素养、逻辑能力、分析能力、工程能力、比赛动机与协作能力。

**【实测】S8 §6.6/§1.6：**本地仿真物理量级为“单发 10 伤害、10 Hz 射频、20 s 窗口”，理论上限 100 DPS，考虑消息量化后实测等效上限约 **91.4 DPS**；近/远静止已贴住该上限，继续优化静止项收益≈0。**注意：这是本地仿真口径，现场射频/伤害/距离/速度均可能不同，不能当作官方保证值。**

### 1.4 为什么课程顺序不能颠倒

- 没有第二讲的时间戳/姿态对齐，第四讲 PnP 会“落在上一个云台姿态”里；没有第三讲稳定角点，单目深度噪声（4.5 m 小板 ±0.35 m）会传进第五讲俯仰；没有第四讲命中位置，第五讲只能朝“现在看到的位置”打（0.12 s 走 10 cm，超过小板半宽 6.75 cm，S5 §一）。
- 反过来，第五讲不能替第三/四讲“补精度”：弹道/提前量只补偿可建模延迟，不能修复错板、错解、错时间戳。


---

## 2. 概念卡（13 张：定义 + 公式/接口 + 常见误解）

> 每张卡都按“答辩可复述”的粒度写：先给定义，再给必须能写出来的公式/接口，最后给最常见的错误说法。

### 2.1 ROS2 / DDS / QoS

**定义**：ROS2 是在 IPC（进程间通信）之上约定“Topic 名称 + Message 类型 + QoS 策略”的机器人通信框架，底层用 DDS 传输，使用者不直接接触 DDS。Node 是“谁在通信”，Topic 是“在哪条通道”，Message 是“传什么”。本项目三个 Topic：/image_raw（sensor_msgs/msg/Image，仿真器→程序，BGR/RGB 图像）、/vision_receive_data（hnurm_interfaces/msg/VisionRecvData，仿真器→程序，yaw/pitch/roll、弹速、工作模式）、/vision_send_data（VisionSendData，程序→仿真器，target_state、目标 yaw/pitch、距离）。QoS 规定可靠性、队列深度、历史与寿命：图像用 SensorDataQoS（尽力投递，丢了不重传），队列只留最近几条；参数/模式类消息才需要可靠传输。双方 QoS 必须兼容，否则“Topic 存在但收不到”。

**公式/接口**：create_publisher<T>(topic, qos)；create_subscription<T>(topic, qos, callback)；QoS 关键量：reliability（reliable/best_effort）、history（keep_last(N)/keep_all）、durability。处理速度跟不上时，若 keep_all，延迟会随队列累积；keep_last(N) 的稳态是“只处理最新 N 条”。

**常见误解**：① “Topic 存在就一定能收到”——还要 Domain ID 一致、类型一致、QoS 兼容；② “图像这么重要应该可靠传输、全部保留”——重传与排队只会把延迟越积越大，自瞄要的是“现在”；③ “ROS2 就是 DDS”——ROS2 是框架，DDS 是底层传输；④ 以为 publish() 与回调对称——发布是主动调用，订阅回调要由 Executor 调度执行。【文档】S1 §4.1–4.5；【代码】lessons/lesson02_io.cpp:73 使用 SensorDataQoS().keep_last(1)。

### 2.2 图像与 IMU 话题、时间戳

**定义**：算法输入 SensorData 有四个字段：image（CV_8UC3、BGR、独立拥有像素内存）、timestamp（**图像拍摄/曝光时刻**，已从 ROS 时间映射到程序单调时钟 steady_clock）、imu_q（该时刻的云台姿态四元数）、bullet_speed（m/s）。图像与姿态必须是同一时刻：云台在转动时，用“处理完的时刻”代替“拍摄时刻”，姿态就错了。当前代码把云台反馈转成四元数压入 poses_ 队列（约保留 1 s），read() 时按图像 timestamp 做 slerp 插值；插值超过 30 ms 边界或相邻姿态间隔 >0.1 s 则整帧丢弃。

**公式**：image_age = now − timestamp（秒）；不同步造成的方向误差 ≈ ω·Δt。第二讲思考题：云台 2 rad/s、处理延迟 30 ms → 0.06 rad = 3.44°；3 m 处横向偏差 ≈ 3·tan(0.06) = 18 cm（【推断】，按小角近似）。当前实测 image_age p50 约 35–40 ms（S8 §3.4），远大于教学 8 ms。

**常见误解**：① “用最近一次 IMU 反馈代替图像时刻姿态就行”——云台一转就会错，且误差随转速线性增长；② 把 ROS epoch 时间戳直接和 steady_clock 相减——时基不同，必须映射；③ 图像晚了就重传/排队——应丢旧帧保新帧；④ 认为时间戳只是日志字段——它是 PnP 与提前量公式的输入。【文档】S1 §1.3/§3.3/§5.3；【代码】lessons/lesson02_io.cpp:80-96,232；include/pose_history.hpp:15-28。

### 2.3 世界系—云台系—相机系—像素坐标变换

**定义**：像素坐标系 u 向右、v 向下，原点左上；相机光学系 x 右、y 下、z 前；云台/IMU 稳定系 x 前、y 左、z 上；世界系是上电时初始化的 IMU 稳定系，原点为云台旋转不变点、会随整车平移，但轴方向不变。链式关系：相机坐标 p_c → 云台坐标 p_g → 世界坐标 p_w → 投影到像素。主程序用外参 camera_to_gimbal（R_cg、t_cg）和图像时刻 imu_q 做变换；瞄准原点按“子弹出膛点（枪口）”标定，而不是相机光心（configs/simulation.yaml:39-47）。

**公式**：p_g = R_cg·p_c + t_cg；p_w = R_wg·p_g；像素 u = fx·X/Z + cx，v = fy·Y/Z + cy（含畸变时先畸变归一化坐标）。代码等价写法：R = imu_q.toRotationMatrix()·R_cg，p_w = R·p_c + imu_q·t_cg。

**常见误解**：① “世界系就是场地坐标系”——它是上电初始化的稳定系，原点跟着车走；② 把相机系（z 前、y 下）与云台系（z 上、x 前）混用；③ 只做旋转、漏掉相机→枪口的平移（本项目 t=(−0.0393,0.0002,0.0930) m，configs/simulation.yaml:47）；④ 给云台发“相对上一帧转多少度”的增量角——丢一帧就永久偏，必须发绝对角。【文档】S4 §坐标系变换、附录 2；S1 §3.3；【代码】include/types.hpp:17-24,64-68；configs/simulation.yaml:36-47。

### 2.4 相机内参、畸变与针孔投影

**定义**：针孔模型把三维点 X=[X,Y,Z]ᵀ 投到归一化平面 (X/Z, Y/Z)，再经内参矩阵 K 映射到像素。K = [[fx,0,cx],[0,fy,cy],[0,0,1]]；fx/fy 是水平/垂直缩放因子（像素/米），cx/cy 是主点（像素）。畸变分径向（桶形/枕形，k1,k2,k3）与切向（装配不对称，p1,p2），OpenCV 系数顺序 [k1,k2,p1,p2,k3]。仿真内参 fx=fy=1303.6753236814714、cx=720、cy=540、D 全零、图像 1440×1080（S7）；实车海康 MV-CS016-10UC 必须用张正友棋盘格标定，不能照抄仿真值。

**公式**：u = fx·x_d + cx，v = fy·y_d + cy；径向 x_d = x(1+k1r²+k2r⁴+k3r⁶) + 2p1xy + p2(r²+2x²)，y_d 同理（讲义图示，按标准模型转写）。反投影只有方向、没有深度：单目必须靠已知物体尺寸/多点 PnP 拿距离。

**常见误解**：① 内参=外参（K 描述相机自身，外参描述相机相对云台/车体）；② 仿真零畸变就以为实车也能用零畸变；③ 换分辨率只 resize 图像、不改 K 和主点（docs/lesson04_engineering_baseline.md:26 明确禁止）；④ 标定一次永久有效（碰撞、换镜头、温度都会变）；⑤ 低重投影误差就说明相机标定/物点尺寸正确。【文档】S4 附录 1“相机成像模型/相机标定”；【代码】configs/simulation.yaml:29-32；io/config.cpp:56-62。

### 2.5 刚体变换、四元数与欧拉角

**定义**：位姿 = 位置 + 姿态。旋转矩阵 R 是 3×3 正交阵（RᵀR=I，det R=1），无万向锁但 9 个参数冗余；四元数 q=w+xi+yj+zk（单位四元数，||q||=1）紧凑、可插值、无万向锁；欧拉角 roll/pitch/yaw 最直观，但依赖“绕哪三个轴、内旋还是外旋、顺序如何”，且 pitch 接近 ±90° 时出现万向锁。齐次变换 T=[[R,t],[0,1]] 把旋转和平移统一为矩阵乘法；复合变换从右往左作用，顺序不能交换。当前代码用 Eigen::Quaterniond 存姿态，用 slerp 插值。

**公式**：v' = q·v·q*（q* 为共轭）；R(q) = [[1−2(y²+z²), 2(xy−wz), 2(xz+wy)], [2(xy+wz), 1−2(x²+z²), 2(yz−wx)], [2(xz−wy), 2(yz+wx), 1−2(x²+y²)]]；旋转向量 rvec 与 R 由 Rodrigues 公式互转；欧拉角与 R 的转换必须说明顺序（如 R=Rz(yaw)·Ry(pitch)·Rx(roll)）。

**常见误解**：① 三个欧拉角数值一样就姿态一样（顺序/内外旋不同结果不同）；② 四元数随便存、不归一化（旋转会缩放/畸变）；③ 把旋转矩阵转置当逆矩阵用于任意矩阵（只有正交阵才成立）；④ 用欧拉角做连续插值/滤波（跨 ±180° 会跳变），应使用四元数/旋转矩阵。【文档】S4 §位姿、附录 2；【代码】include/types.hpp:29；include/pose_history.hpp:24。

### 2.6 PnP：DLT / EPnP / IPPE / 迭代法、重投影误差与 yaw 二义性

**定义**：PnP 已知 n 组 3D 物点、2D 像点与内参，求物体到相机的 R、t。DLT 用线性方程直接解（对噪声敏感，常作初值）；EPnP 用 4 个虚拟控制点表达 3D 点，适合非平面点集；IPPE 对共面点集给解析解，通常返回两个候选（镜像双解）——本项目 4 个灯条端点共面，所以用 IPPE；迭代法（LM）需初值，常作精修。评价靠重投影误差：用解出的位姿把物点再投影回图像，与检测像点比较。

**公式**：X_c = R·X_o + t；u_i = π(K,D,R,t,X_i)；RMSE = √( (1/N)·Σ‖π_i − u_i‖² )。yaw 二义性：斜视板接近正对时两个 IPPE 解残差都小但 yaw 可能差上百/几十度；代码按“RMSE + 安装法线先验（期望 n_z=−0.2588，即 15° 安装角）+ 上一帧位姿连续性”选解，门限 3 px。【实测】3 m/55° 斜视错支约 21%，yaw p90 可达 110°。

**常见误解**：① 重投影误差小就说明物理位姿对（低残差只说明像点被拟合）；② 搞反变换方向（PnP 输出是物体→相机）；③ 把灯条端点当 MARKER 物理顶点；④ “迭代法一定比 IPPE 准”（距离精度等价，差别在 yaw 双解）；⑤ 认为 4 点 PnP 唯一。

### 2.7 角点、灯条与装甲板几何

**定义**：Armor 四角点顺序固定为左上、右上、右下、左下（include/types.hpp:50），来源是两条 LED 灯条的最小外接矩形长轴端点，不是装甲板物理四角。灯条需满足长宽比、长度、方向足够竖直；两条同色灯条按长度比、水平间距、竖向错位、方向夹角配对成板。小板/大板用几何比例区分：当前模型小板 0.1258 m×0.0596 m、大板 0.2208 m×0.0596 m（灯条中心线虚拟平面，configs/lesson04.yaml:19-31）。理想 bar_h：小板 2.11、大板 3.70；阈值削短灯条后端实测真实小板 2.35–2.8，跨板伪配对 3.2–3.8。

**公式**：bar_h=两灯条中心水平间距/平均长度；bar_v=竖向错位/平均长度；alignment=两灯条方向单位向量点积；配对置信度 confidence=length_ratio·alignment·(1−bar_v)（lesson03_detection.cpp:583，几何评分不是网络概率）。

**常见误解**：① 四角点顺序可随意（顺序错会让 PnP 解出翻转/斜视位姿）；② “角点=物理角”（实际是灯条端点近似）；③ 用框的像素宽度判大板（应使用比例）；④ 哪两块灯条近就先配——这正是本项目“跨板伪装甲”的主要来源。

### 2.8 跟踪状态机、差分测速、Kalman 滤波与 α-β 滤波

**定义**：检测每帧独立，跟踪负责跨帧记住目标。状态机：LOST→第一次发现进入 DETECTING→连续 N 帧同一目标进入 TRACKING；丢失进入 TEMP_LOST，短时恢复则继续，否则回 LOST。差分测速 v=(p_now−p_prev)/Δt，预测 p_future=p_now+v·dt；差分对噪声敏感，工程上改用短窗最小二乘或卡尔曼。卡尔曼用“预测+增益修正”，测量噪声 R 可建成各向异性（单目横向误差约 1–2 cm、深度约 35 cm），只信横向不信深度。α-β 是固定增益的简化跟踪器，是卡尔曼增益收敛到稳态的特例。

**公式**：α-β：x̂⁻=x̂+v̂T，r=z−x̂⁻，x̂=x̂⁻+αr，v̂=v̂⁻+βr/T（0<α<1，0<β<4−2α）；卡尔曼：K=P⁻Hᵀ(HP⁻Hᵀ+R)⁻¹，x̂=x̂⁻+K(z−Hx̂⁻)。本项目速度用 0.08–0.2 s 窗最小二乘；位置用 CV 卡尔曼（σ_lat=20 mm、σ_depth=350 mm，横向新息>80 mm 只预测不更新）；旋转靶由整车模型接管。

**常见误解**：① 用差分速度算飞行时间（t_f 由距离和 v0 解出，速度只外推）；② “卡尔曼一定更好”（参数/模型不匹配时更差）；③ “α-β 是另一种卡尔曼”（它是固定增益特例）；④ 单帧 PnP 跳变直接进速度（一次 10 cm 野值可把速度推到 2–6 m/s）。

### 2.9 运动模型：CV / CA / 正弦 / 整车旋转

**定义**：跟踪层用运动模型把“当前状态”外推到“命中时刻”。CV（匀速）：x=x0+v·t；CA（匀加速）：x=x0+v·t+½a·t²；正弦：x=A·sin(ωt+φ)+c，适合往复平移靶；整车旋转（turret）：把四块板建模为绕车体竖轴旋转的四个槽位，估计转轴、半径、角速度、相位，命中时刻选最正对的一块。模型不是越复杂越好：当前 MotionBank 用“提前 h 秒预测当前观测”的在线验证误差做选择，只有误差 ≤80 mm 且比匀速好 25% 才采用，否则回退匀速。

**公式**：CV：p(t)=p0+v·t；CA：p(t)=p0+v·t+½a·t²；正弦：x(t)=a·sin(ωt)+b·cos(ωt)+c；旋转板心：p(t)=C+R·[cos(θ0+ωt), sin(θ0+ωt)]（竖直高度单独给四槽位）。本项目平移靶教学示例：幅值 0.3 m、周期 4 s、峰值速度约 0.785 m/s（S5 §一）。

**常见误解**：① 用匀速模型打旋转靶（目标是“车体平移+板绕中心旋转”的叠加，简单模型跟不上）；② 模型越复杂越准（旋转模型曾因板法线相位被安装先验压缩而失效，改用板心方位角才成立）；③ 把当前观测直接当预测；④ 模型切换不设滞回，导致每帧换模型、瞄点抖动。【文档】S4 §基础跟踪；S5 §三；S8 §6.5；【代码】include/motion_predictor.hpp:13-24,75-101；configs/lesson05_tracking.yaml:92-119。

### 2.10 弹道：真空抛物线、二次方程、低伸解、无解与空气阻力

**定义**：子弹非激光。忽略空气阻力时，弹丸做抛物线运动：水平匀速、竖直匀加速。已知水平距离 d、相对炮口高度 h、弹速 v0、重力 g，求抬枪角 θ 和飞行时间 t_f。把 t=d/(v0cosθ) 代入竖直方程，得到关于 tanθ 的一元二次方程。判别式 <0 表示“打不到”（太远/太高/弹速太低），此时必须明确“不控制”。空气阻力会让轨迹更“扁”，同距离需要更大仰角、更长飞行时间；本仿真 aerodynamics.enabled=false，弹丸只受重力，阻力解算器已实现但默认关（开启反而打低，属负结果）。

**公式**：水平 d=v0·cosθ·t，竖直 h=v0·sinθ·t−½gt²；令 a=g·d²/(2v0²)，则 a·tan²θ − d·tanθ + (a+h)=0；tanθ=[d ± √(d²−4a(a+h))]/(2a)；低伸解（飞行时间短）tanθ=2(a+h)/(d+√Δ)，t_f=d/(v0·cosθ)；下坠量=½g·t_f²。例：d=3 m、v0=25 m/s → t_f≈0.12 s，下坠≈7.2 cm，大于讲义小板高 5.6 cm。

**常见误解**：① “瞄哪打哪”（只有激光成立）；② 把 d 当直线距离（应为水平距离 √(x²+y²)，h 是相对炮口高度）；③ 只抬一次枪、不迭代飞行时间（t_f 依赖 d，d 又依赖命中位置，需不动点迭代）；④ 判别式 <0 还输出控制/开火；⑤ 以为仿真有空气阻力/风/散布（本地仿真没有，实车有）。【文档】S5 §二；【代码】lessons/lesson05_aiming.cpp:10-26,229-259；simulation/simulator/config.toml:92-106；S8 §6.6。

### 2.11 延迟分解：曝光→推理→通信→云台→飞行

**定义**：从“目标被拍到”到“子弹命中”经过四类时间：① Δt₁（图像年龄 image_age，曝光→本帧解算被调用，含传输、排队、推理）；② delay（发弹延时，真机的电控响应/摩擦轮起转；仿真≈0）；③ t_f（子弹飞行时间）；④ τ_g（云台响应滞后，由限速/加速度决定，影响“炮口此刻指哪”，**不属于提前量**）。还有一段“解算→发布”的通信/调度延迟，当前被经验偏置吸收。预测命中位置 p_hit=p_obs+v·(Δt₁+delay+t_f)，其中 t_f 又由 p_hit 的距离决定，所以迭代到收敛（判据 |Δt_f|<1 ms）。

**公式**：dt=image_age+lead+lead_bias；p_hit=p_obs+v·(dt+t_f)；t_f=d/(v0·cosθ)；pitch=25°−θ；yaw=atan2(p_hit.y,p_hit.x)。【文档/实测】教学示例 Δt₁=8 ms、仿真 delay=0；真机 delay=0.11 s；当前本地实测 image_age p50≈35–40 ms、处理 p50≈8.5–9.6 ms、历史全链路≈70.6 ms（采集→read 34.3 + read→解算 27.2 + 解算→发布 9.1/19.6 p50/p90）。

**常见误解**：① 把仿真 delay=0 当成实机也 0（实机通过不等于实机通过）；② 把 τ_g 算进 t_lead（云台慢应该限制角速度需求/提前换板，而不是多给提前量）；③ 用消息接收时刻当曝光时刻；④ 以为迭代次数越多越准（横向靶两三次就收敛，收益 0.5 ms 级）；⑤ 以为“处理快”就没有延迟（image_age 才是大头）。【文档】S5 §一/§三；S1 §2.2；【代码】lessons/lesson05_aiming.cpp:122-266；S8 §3.4/§6.6；docs/round22_latency_detection_research.md:7-9。

### 2.12 火控门控：什么时候允许开火

**定义**：视觉只输出“请求”：Command.control（是否控制）、Command.shoot（是否请求发射）、yaw/pitch（世界/IMU 系绝对角）、target_distance。最终是否发弹由 IO 层与仿真器/下位机决定。IO 门控：输入有效、AUTO_AIM 模式、反馈新鲜、角度有限且在俯仰限位内、target_distance>0、allow_fire、gimbal_settled（实测角已收敛到本帧指令附近，且本帧指令相对上一条无大跳变）。target_state：0 停止、1 控制不发射、2 控制并发射。

**公式**：|wrap(θ_meas−θ_cmd)|<ε（yaw/pitch 分开，pitch 更严），|wrap(θ_cmd−θ_prev)|<jump；当前 ε_yaw=0.016 rad、ε_pitch=0.007 rad、jump=0.05 rad（configs/simulation.yaml:4-9）；还要求“有上一条控制指令”，首帧不能开火。

**常见误解**：① shoot=true 就一定发射（只是请求）；② 门控越严命中率越高就越好（门控只交换命中率与 DPS，子弹免费、射频固定，掉一发期望伤害>0，DPS 不升）；③ 只比“当前指令 vs 上一条”就够（还要比实测角）；④ 以为开火朝向门控是主力（fire_min_facing=0.5 在数学上不生效）。

### 2.13 云台限速 2.5 rad/s 与 pitch 零位 25°

**定义**：仿真云台不是理想执行器：它以 gimbal_rotation_speed=2.5 rad/s 的角速度上限做四元数 slerp 逼近指令，死区 0.05°，pitch 机械限位 0.785 rad（45°）。相机与枪口在车模上还有 25° 固定安装仰角，所以“相机/枪口水平”时 ROS 反馈 pitch=25°；瞄准时命令 pitch=25°−θ（θ 为弹道抬枪角，抬头为正）。也就是说，**ROS 的 pitch 字段是带 25° 零位的伺服角，不是物理抬升角**。仿真里云台在一帧内最多转 2.5×T（10 ms→0.025 rad≈1.43°，30 ms→0.075 rad≈4.3°），所以指令与实际总有差，火控必须等“到位”。

**公式**：pitch_cmd = 25° − θ；物理抬升角 θ = 25° − pitch_cmd；每帧最大转角 Δθ_max=ω_max·T；等效“指令角速度”应与目标角速度匹配（2 rad/s 旋转靶的板心角速度就在云台能力边缘）。

**常见误解**：① “pitch=0 就是水平”（水平是 +25°）；② 把命令 pitch 直接当物理仰角写进论文/答辩；③ 以为云台能瞬间到位（每帧最大步长 2.5·T，误差≤步长才吸附）；④ 想靠加大提前量弥补云台慢（提前量补偿的是飞行/延迟，不是执行器跟不上；云台跟不上应限制角速度需求/提前选板）。【文档】S5 §二/§三；S1 §6.3；【代码】simulation/simulator/config.toml:78-85；simulation/simulator/src/setup.rs:361-366；lessons/lesson05_aiming.cpp:258。

---

## 3. 传统视觉 OpenCV 检测细节（答辩深挖用）

> 骨架来自 CV 教程（S3），工程参数来自当前检测代码（S7，lessons/lesson03_detection.cpp）。教程未覆盖 inRange/cornerSubPix/solvePnP，已单独标注，避免把没讲的当课上内容。

### 3.1 表示与预处理 API

| 主题 | C++ API | 关键参数 | 本项目/答辩要点 |
|---|---|---|---|
| 彩色表示 | cv::Mat（CV_8UC3） | OpenCV 默认 **BGR**；原点左上、u 右 v 下 | rgb8 先 cvtColor 转 BGR（lesson02_io.cpp:280） |
| 色彩转换 | cv::cvtColor(src,dst,code) | COLOR_BGR2GRAY / COLOR_BGR2HSV / COLOR_RGB2BGR | 差分检测不需灰度；8U 下 HSV 的 H∈[0,180]（S3 §3.7） |
| HSV 阈值 | cv::inRange(src,lower,upper,dst) | 三通道上下界逐通道取与 | 教程未讲；主链路不用，用通道相减（§3.9） |
| 通道分离 | cv::split / cv::merge | 拆/合 BGR 三通道 | 检测层 split 后做 R−B、B−R（:675-691） |
| 缩放/金字塔 | cv::resize / pyrDown / pyrUp | INTER_LINEAR 通用、INTER_AREA 缩小更稳 | 640 网络输入 letterbox；ROI 0.5× 降采样（:626-641） |
| ROI 裁剪 | image(cv::Rect) | Rect(x,y,w,h)，注意越界与坐标回加 | 低阈值兜底只在预测 ROI 内做（:610-669） |
| 平滑 | blur / GaussianBlur / medianBlur / bilateralFilter | 核大小、σ；median 抗椒盐、bilateral 保边 | 局部阈值用 11×11 box 估背景（:632-635）；S3 §4.1–4.4 |
| 边缘 | cv::Canny(src,dst,low,high) | 双阈值+滞后；输入灰度 | 教程推荐；主检测链路不用 |

### 3.2 阈值与二值化

cv::threshold(src,dst,thresh,maxval,type)：THRESH_BINARY（>thresh→maxval）、BINARY_INV、TRUNC、TOZERO、TOZERO_INV、OTSU（自动阈值）、TRIANGLE（S3 §3.12）。工程上只对**单通道差分图**做阈值；OTSU 适合双峰灰度图，不适合本场景（灯条亮、背景有路灯/反光、亮度逐帧呼吸）。当前严格阈值 70 DN、远距/ROI 兜底 40 DN；太高远距灯条被削成 0 宽，太低会把场地灯带配成伪灯条。

### 3.3 形态学

getStructuringElement(shape,ksize,anchor) 生成结构元（RECT/CROSS/ELLIPSE）；erode 取邻域最小（去小亮点）、dilate 取最大（补洞/连断）；morphologyEx 统一做开（去噪点）、闭（填小孔）、梯度、顶帽、黑帽（S3 §4.5–4.7）。**当前主检测链路不用形态学**：开闭会改变灯条长度/端点，直接影响 PnP 尺度；噪声主要由面积/长宽比/配对门限处理（【推断】）。

### 3.4 轮廓与几何量

| 主题 | API/类型 | 关键参数与含义 |
|---|---|---|
| 找轮廓 | findContours(image, contours, hierarchy, mode, method) | image 为 8 位单通道二值图（会被修改）；RETR_EXTERNAL 只要外轮廓 / RETR_LIST / RETR_TREE；CHAIN_APPROX_SIMPLE 只存拐点 |
| 面积/周长 | contourArea(c, oriented=false)、arcLength(c, closed) | 面积用格林公式；自交轮廓结果不可信 |
| 多边形逼近 | approxPolyDP(curve,out,epsilon,closed) | epsilon 为最大偏差（像素），越小越贴曲线 |
| 凸包/凸性 | convexHull、isContourConvex | 灯条应凸；凹轮廓大概率粘连/干扰 |
| 最小外接矩形 | minAreaRect(points)→RotatedRect | center、size（全边长）、angle（顺时针）；points(Point2f[4]) 取四角 |
| 正外接矩形 | boundingRect(points)→Rect | 轴对齐，适合快速 ROI/远距退化兜底 |
| 绘制 | drawContours / polylines / rectangle / line / circle / ellipse | thickness<0 填充；LINE_AA 抗锯齿（S3 §7.2、§5.1–5.6） |

### 3.5 从灯条到装甲板的几何链（当前代码口径）

1. **分色**：split 后 color=0 取 R−B（红），color=1 取 B−R（蓝）；差分图两条路径共用（:675-692）。
2. **二值化**：严格 threshold=70；全空时走低阈值 40 / ROI 局部阈值兜底。
3. **轮廓→灯条**：findContours(RETR_EXTERNAL, CHAIN_APPROX_SIMPLE)；minAreaRect 取长边 length、短边 width；门限 length≥6 px、width≥1 px、contourArea≥8、2.6≤length/width≤35；长轴单位向量翻到 y>0，要求 |dir.y|≥0.866（与竖直夹角≤30°）；top=center−dir·L/2、bottom=center+dir·L/2（:402-527）。
4. **配对**：同色两条；length_ratio≥0.5、水平间距/平均长度∈[1.2,4.5]、竖向错位/平均长度≤0.5、方向点积 alignment≥0.906（≤25°）；角点 {left.top,right.top,right.bottom,left.bottom}；large_armor=bar_h>3.2；confidence=length_ratio·alignment·(1−bar_v)（:534-597）。
5. **伪配对/大板门限**：考核靶车全为小板；跨板伪配对 bar_h 实测 3.2–3.8、真实小板 2.35–2.8，默认 max_bar_ratio=3.0；但比例是两个量化量的商，只在平均灯条长度≥14 px（≈4.9 m 内）时才相信，否则 6 m 远静止靶空检率 0.8%→29.5%（:544-577；configs/simulation.yaml:11-18）。
6. **配对求解**：默认按置信度贪心（或 prefer_adjacent 按更小 bar_h）；旋转靶帧可开全局最大权匹配（小规模 DP，n≤18），用运行时 hint 只在旋转模型有效时生效（:288-401、:598）。

### 3.6 精修、ROI、透视变换与 cornerSubPix

- **ROI**：用上一帧检测框/预测板位置裁 ROI，在 ROI 内低阈值检测；弱候选被限制在目标附近，避免场地灯带配成伪装甲（:609-669）。坐标要加回原图。
- **透视变换**：getPerspectiveTransform(4 对点)→3×3 单应 H（8 自由度），warpPerspective 把斜视板“拉正”，常用于数字/编号识别（submission/round10_20261125/sign_experiment.py:77-88 即 inRange+透视）。透视破坏几何关系，**拉正后的板宽不能当 PnP 尺度**。
- **cornerSubPix**：cv::cornerSubPix(gray,corners,winSize,zeroZone,criteria)，在角点邻域迭代“到梯度正交”的最小二乘：q=(ΣDIᵢDIᵢᵀ)⁻¹ΣDIᵢDIᵢᵀpᵢ；winSize 半窗（如 {4,4}），zeroZone=−1 无死区，criteria 常为 EPS+COUNT（5 次、0.03 px）。**教程未覆盖**；仓库调研记录见 docs/research/detection_and_corners.md:190，主链路未调用——当前精修是“灯条端点 1D 剖面 50% 交点”（默认关）＋“灯条网格重投影 LM 精修”（默认开，10 次迭代）。原因是检测角点是灯条端点而非物理角，且真实渲染“平顶+辉光”下 50% 交点会系统外移（§8）。
- **端点亚像素（历史负结果）**：合成图角点 p50 0.359→0.058 px，但真实闭环旋转 −6 点、平移 −13~−16 点，默认关闭（docs/lightbar_subpixel.md §4.3/§6.1）。答辩口径：合成好、闭环坏。

### 3.7 PnP/投影/绘图调试 API

| API | 作用 | 关键参数 |
|---|---|---|
| cv::solvePnP / solvePnPGeneric | 单解/多解 PnP | flags：ITERATIVE/EPNP/IPPE/IPPE_SQUARE/P3P/AP3P/DLS/SQPNP；IPPE 通常 2 解 |
| cv::Rodrigues(rvec,R) | 旋转向量↔旋转矩阵 | 同时检查 RᵀR=I、det=1 |
| cv::projectPoints(obj,rvec,tvec,K,D,img) | 3D→像素 | 用于重投影误差与预测框（lesson04_demo） |
| drawContours/rectangle/polylines/line/circle | 检测框、角点、预测框 | 不同颜色区分当前/预测/真值 |

调试顺序：差分图/二值图（阈值是否削短灯条）→灯条长轴/端点（粘连/方向）→配对框（是否跨板）→PnP 重投影（3 px 内）→3D 板心/预测框（是否跳变）。

### 3.8 第三讲任务 2：神经网络入门

第三讲允许“OpenCV 或神经网络二选一”完成检测，并提交 best.pt/last.pt、带置信度推理图、loss/mAP 曲线（S2 任务 2）。关键概念：关键点回归、置信度阈值、NMS、mAP/IoU、训练/验证集、过拟合与数据质量。当前 Hybrid 网络契约（models/README）：输入 1×3×640×640 letterbox、pad 114、RGB、/255；输出 80/40/20 三尺度、每格 26 通道=4 box + 14 类 + 8 关键点；关键点标签顺序 TL/BL/BR/TR，C++ 转 TL/TR/BR/BL；14 类=7 标签×2 颜色。**数据质量是上限**（S6：漏标/错标/角点偏移/场景单一，调网络也补不回来）。【实测】final_v3 训练场景 held-out 旋转 recall 99.1%、角点 mean/p50=1.91/1.67 px（S8 §4.4），但网络强不等于闭环 DPS 高（§8）。

### 3.9 讲义/教程 vs 当前实现（避免“背课文”）

| 主题 | 讲义/教程口径 | 当前实现 | 答辩怎么说 |
|---|---|---|---|
| 颜色分割 | HSV+inRange 常规做法 | B−R/R−B 通道相减+固定阈值 | 灯条主动发光，通道差对曝光/白平衡更稳【推断】 |
| 阈值 | threshold 类型、OTSU | 固定 70，空检时 40/ROI 局部 | 阈值按漏检+伪配对统计选【代码/实测】 |
| 形态学 | 腐/膨/开/闭 | 主链路不用 | 会改变灯条长度/端点，副作用大 |
| 角点精修 | cornerSubPix | 网格 LM 精修默认开；端点 50% 剖面默认关 | 精修要闭环验证 |
| PnP | solvePnP 一行 | IPPE 双解+法线先验+时序选解+网格精修 | 二义性与选解是重点 |

## 4. 公式与数字速查表

### 4.1 公式速查（单位必须一起写）

| # | 名称 | 公式 | 单位/说明 | 来源 |
|---|---|---|---|---|
| F1 | 针孔投影 | u = fx·X/Z + cx；v = fy·Y/Z + cy | X,Y,Z 为相机系 m；u,v 为 px；K 为 px | S4 附录 1；【文档】 |
| F2 | 畸变（径向+切向） | x_d = x(1+k1r²+k2r⁴+k3r⁶)+2p1xy+p2(r²+2x²)；y_d 对称 | x=X/Z，y=Y/Z，r²=x²+y²；系数无量纲 | S4 附录 1（图示转写） |
| F3 | 内参矩阵 | K=[[fx,0,cx],[0,fy,cy],[0,0,1]] | fx,fy,cx,cy 单位 px | S4；configs/simulation.yaml:29-31 |
| F4 | 刚体变换 | p_g = R_cg·p_c + t_cg；p_w = R_wg·p_g | R 3×3 正交，t 单位 m | S4；types.hpp:17-24 |
| F5 | 四元数旋转 | v' = q·v·q*，‖q‖=1 | q=(w,x,y,z) | S4 附录 2；【外部】 |
| F6 | 旋转向量↔矩阵 | Rodrigues(rvec)→R；R→rvec | 角度 rad | S4；【代码】lesson04_tracking.cpp:153 |
| F7 | PnP 重投影 | e_i=π(K,D,R,t,X_i)−u_i；RMSE=√(Σ‖e_i‖²/N) | 像素；本项目门限 3 px | lessons/lesson04_tracking.cpp:196-207 |
| F8 | IPPE 双解判别 | 两解旋转差 ΔR=acos((tr(R1ᵀR2)−1)/2)；平移差 ‖t1−t2‖ | rad；明显不同=MultipleUnresolved | lessons/lesson04_tracking.cpp:289-301 |
| F9 | 弹道水平/竖直 | d=v0cosθ·t；h=v0sinθ·t−½gt² | d,h 为 m；θ rad；g=9.81 m/s² | S5 §二 |
| F10 | 弹道二次方程 | a=g·d²/(2v0²)；a·tan²θ−d·tanθ+(a+h)=0 | 判别式 Δ=d²−4a(a+h) | S5 §二 |
| F11 | 低伸解 | tanθ=2(a+h)/(d+√Δ)；t_f=d/(v0cosθ) | 取飞行时间短的解；Δ<0 无解 | lessons/lesson05_aiming.cpp:20-24 |
| F12 | 下坠量 | Δz=½g·t_f² | m；3 m/25 m/s→7.2 cm | S5 §二 |
| F13 | 命中位置迭代 | p_hit=p_obs+v·(Δt₁+delay+t_f)，t_f←d/(v0·cosθ)；abs(Δt_f)<1 ms 停 | m、s | S5 §三；lesson05_aiming.cpp:162-265 |
| F14 | 绝对角 | yaw=atan2(p_hit.y,p_hit.x)；pitch=25°−θ | rad；yaw 跨 ±π 用 remainder 规整 | lessons/lesson05_aiming.cpp:257-258 |
| F15 | 云台每帧转角 | Δθ_max=ω_max·T=2.5·T | rad；T 秒；10 ms→0.025 rad | config.toml:80；【推断】 |
| F16 | 火控到位 | abs(wrap(θ_meas−θ_cmd))<ε 且 abs(wrap(θ_cmd−θ_prev))<jump | rad；当前 0.016/0.007/0.05 | configs/simulation.yaml:4-9 |
| F17 | 差分测速 | v=(p_n−p_{n−1})/(t_n−t_{n−1}) | m/s | S4 §基础跟踪 |
| F18 | α-β 更新 | x̂=x̂⁻+αr；v̂=v̂⁻+βr/T | r=z−x̂⁻；0<α<1，0<β<4−2α | 【外部/教材】 |
| F19 | 卡尔曼更新 | K=P⁻Hᵀ(HP⁻Hᵀ+R)⁻¹；x̂=x̂⁻+K(z−Hx̂⁻) | R 为测量噪声协方差 | 【外部/教材】；target_filter.hpp |
| F20 | 灯条几何比 | bar_h=Δx/L̄；bar_v=Δy/L̄；alignment=u₁·u₂ | 无量纲；真实小板 2.35–2.8 | lesson03_detection.cpp:539-543 |
| F21 | 配对置信度 | conf=length_ratio·alignment·(1−bar_v) | 0–1 几何评分 | lesson03_detection.cpp:583 |
| F22 | DPS | DPS=有效命中伤害/统计时长 | 本地 10 伤害/发、10 Hz、20 s 窗口 | S6 §三；S8 §6.6 |
| F23 | 归一化与总分 | s_i=min(DPS_i/DPS_ref,i,1)；S=Σw_i·s_i | DPS_ref 为同场 P90；w=(20,20,25,35) | S6 §三 |
| F24 | 角度差 | wrap(a)=remainder(a,2π)∈[−π,π] | rad；跨 ±180° 比较必须用 | fire_control.hpp:8-11 |

### 4.2 数字速查（答辩前最后背一遍）

| 类别 | 数字 | 单位/口径 | 来源 |
|---|---|---|---|
| 图像 | 1440×1080、RGB8；渲染 60 fps，处理约 59–60 fps | 仿真 | io/config.hpp:32-33；S8 §3.4 |
| 相机内参 | fx=fy=1303.6753236814714，cx=720，cy=540，D=0 | px；仿真理想透视 | configs/simulation.yaml:29-32 |
| 装甲板模型 | 小板 0.1258×0.0596 m；大板 0.2208×0.0596 m | 灯条中心线虚拟平面 | configs/lesson04.yaml:19-31；S8 §6.3 |
| 弹速/弹丸 | v0=25 m/s；17 mm；3.2 g | 仿真 | config.toml:92-106 |
| 重力/阻力 | g=9.81 m/s²；空气动力学 enabled=false | 仿真 | lesson05_aiming.cpp:13；config.toml:102-106；S8 §6.6 |
| 伤害/射频 | 10 伤害/发；10 Hz；20 s 窗口；DPS 上限≈91.4 | 本地仿真口径 | S8 §6.6/§1.6 |
| 云台 | 2.5 rad/s；死区 0.05°；pitch 限位 0.785 rad=45°；25° 安装仰角 | 仿真 | config.toml:78-85；S5 §二 |
| 火控容差 | yaw 0.016、pitch 0.007、指令跳变 0.05 | rad | configs/simulation.yaml:4-9 |
| 检测阈值 | 严格 70、低阈值/兜底 40 | DN（8 位） | lesson03_detection.cpp:684-691,786 |
| 灯条门限 | 长≥6 px、宽≥1 px、面积≥8、长宽比 2.6–35、方向 abs(dir.y)≥0.866 | px/无量纲 | lesson03_detection.cpp:498-509 |
| 配对门限 | 长度比≥0.5、水平 1.2–4.5、竖错≤0.5、夹角≤25°（alignment≥0.906） | 无量纲 | lesson03_detection.cpp:547-549 |
| 大板/跨板 | large 判据 bar_h>3.2；max_bar_ratio=3.0 且灯条≥14 px 才生效 | 无量纲 | lesson03_detection.cpp:553,567-574 |
| PnP | 重投影门限 3 px；IPPE 双解；法线先验 n_z=−0.2588 | px/无量纲 | configs/lesson04.yaml:4,11；S8 §6.3 |
| 跟踪 | confirm_frames=2（当前主配置；lesson04.yaml=3）；temp_lost 0.3 s；max_gap 0.4 s；关联门限 100 px；量程 8 m | 当前主配置 | configs/lesson05_tracking.yaml:5-13 |
| 测速/滤波 | velocity_window 0.08 s；横向 σ=20 mm、深度 σ=350 mm；新息门限 80 mm；accel_psd=3.0 | 当前主配置 | configs/lesson05_tracking.yaml:12,141-146 |
| coast | 运动 50 ms、静止 100 ms、旋转 120 ms | ms | configs/lesson05_tracking.yaml:130-137 |
| 提前量 | aim_lead 5 ms；lead_bias 45 ms；vertical_bias 32 mm；prediction_horizon 250 ms（预览/作业） | ms/mm | configs/lesson05_tracking.yaml:18,207,215；lesson04.yaml:3 |
| 旋转模型 | 窗 1200 ms、最小样本 8、半径 0.21 m、角速度 0.8–9.0 rad/s、latch 450 ms、选板迟滞 0.10 | 当前主配置 | configs/lesson05_tracking.yaml:163-201,218 |
| 延迟 | 处理 p50 8.5–9.6 ms；image_age p50 35–40 ms；历史全链路≈70.6 ms | 12-02 实机复测/历史 | S8 §3.4/§6.6 |
| 四项成绩 | 近 90.89 / 远 90.90 / 平移 89.41 / 旋转 85.43；加权 88.61（A 线，best-of-2 单会话） | 12-02 本地面板 | S8 §3.6 |
| 权重 | 近 20、远 20、平移 25、旋转 35 | 分 | S6 §三 |
| 测试规则 | 每项 2 次取高；顺序静止→平移→旋转；计分中不得手动干预 | 规则 | S6 §三 |

---

## 5. 20 条“一句话解释 + 常见误区”

| # | 一句话解释 | 常见误区 |
|---|---|---|
| 1 | 内参描述相机自身（fx/fy/cx/cy/畸变），外参描述相机相对云台/车体的 R,t | 内参外参混用，把标定误差当机械误差 |
| 2 | PnP 求物体→相机的 R,t：X_c=R·X_o+t | 方向搞反，位姿全错 |
| 3 | 重投影误差小只说明像点被拟合，不证明物点尺寸/角点身份/位姿物理正确 | 拿低残差当“精度已验” |
| 4 | 共面四点 IPPE 常有两解；斜视时两解 yaw 可能差上百，需法线先验+时序选支 | 以为四点 PnP 唯一 |
| 5 | 四角点顺序固定为左上、右上、右下、左下 | 顺序乱，PnP 解出翻转/斜视 |
| 6 | 检测角点是灯条端点，不是 MARKER 物理顶点 | 两套几何混用，系统偏差被忽略 |
| 7 | 差分速度只用于外推命中位置；飞行时间由水平距离和弹速解出 | 拿差分速度算 t_f |
| 8 | 单目深度误差远大于横向误差（4.5 m 小板约 ±0.35 m） | 把 PnP 距离当精确量 |
| 9 | 旋转靶=车体平移+板绕中心旋转，匀速模型跟不上 | 一套 CV 打所有目标 |
| 10 | 复杂模型要有在线验证误差与回退，否则不如匀速 | 模型越复杂越准 |
| 11 | 子弹会下坠：3 m、25 m/s 下坠 7.2 cm，比板高还大 | 瞄哪打哪 |
| 12 | 弹道用水平距离 d=√(x²+y²) 和相对炮口高度 h | 用直线距离/绝对高度 |
| 13 | 判别式<0 时明确“不控制、不开火” | 硬解出 NaN 还发指令 |
| 14 | pitch 零位 25°：水平是 +25°，命令 pitch=25°−θ | 把 pitch=0 当水平 |
| 15 | 仿真云台 2.5 rad/s 限速，指令不可能瞬时到位 | 把云台当理想执行器 |
| 16 | 仿真 delay=0 不代表实机，真机 delay≈0.11 s | 用仿真通过宣称实机通过 |
| 17 | shoot=true 只是视觉请求，最终由 IO/仿真器/电控判断 | 把请求当“一定发射” |
| 18 | 门控只交换命中率与 DPS：子弹免费、射频固定，掉一发期望伤害>0 | 门控越严分数越高 |
| 19 | DPS≠命中率≠FPS；参考值 DPS_ref 是同场考生 P90 | 拿本地命中率/本地 DPS 当正式分 |
| 20 | 图像时间戳、IMU 姿态、标定必须同刻同系；世界系是上电稳定系 | 时间不同步/坐标系混用 |

## 6. 名词表（中英对照，55 条）

| 中文 | English | 一句话 |
|---|---|---|
| 自瞄 | auto-aim | 自动锁定并射击装甲板 |
| 装甲板 | armor plate | 受击判定面板 |
| 灯条 | light bar | 板两侧 LED 竖条 |
| 角点 | corner/keypoint | 图像上的灯条端点 |
| 位姿 | pose | 位置+姿态 |
| 内参 | intrinsic parameters | 焦距、主点、畸变 |
| 外参 | extrinsic parameters | 相机到云台的 R,t |
| 畸变 | distortion | 镜头引起的像差 |
| 针孔模型 | pinhole model | 理想小孔成像模型 |
| 重投影误差 | reprojection error | 解算位姿再投影的残差 |
| 二义性 | ambiguity | 多解都拟合得好 |
| 四元数 | quaternion | 紧凑、无万向锁的旋转表示 |
| 欧拉角 | Euler angles | roll/pitch/yaw |
| 万向锁 | gimbal lock | 两轴重合导致丢自由度 |
| 旋转矩阵 | rotation matrix | 3×3 正交阵 |
| 旋转向量 | rotation vector | 轴角表示，Rodrigues 转换 |
| 刚体变换 | rigid transform | 只含旋转与平移 |
| 世界系 | world frame | 上电初始化的稳定系 |
| 云台系 | gimbal frame | x 前 y 左 z 上 |
| 相机光学系 | camera optical frame | x 右 y 下 z 前 |
| 像素坐标系 | pixel coordinates | u 右 v 下、原点左上 |
| 状态机 | state machine | LOST/DETECTING/TRACKING/TEMP_LOST |
| 差分测速 | finite difference velocity | 相邻帧位置差/时间差 |
| 卡尔曼滤波 | Kalman filter | 预测+增益修正 |
| α-β 滤波 | alpha-beta filter | 固定增益的简化滤波 |
| 协方差 | covariance | 状态/噪声的不确定度 |
| 各向异性噪声 | anisotropic noise | 不同方向噪声不同 |
| 匀速模型 | constant velocity model | 位置+速度外推 |
| 匀加速模型 | constant acceleration model | 多一个二次项 |
| 正弦模型 | sinusoid model | 往复运动拟合 |
| 整车旋转模型 | turret/rotation model | 转轴、半径、角速度、相位 |
| 外推保持 | coast | 漏检时用模型续输出 |
| 数据关联 | association | 检测与已锁目标配对 |
| 选板 | target selection | 多板中选一块打 |
| 门控 | gating | 满足条件才控制/开火 |
| 提前量 | lead | 观测到命中的时间差外推 |
| 飞行时间 | time of flight | 弹丸从出膛到命中 |
| 低伸弹道 | low trajectory | 飞行时间短的弹道解 |
| 空气阻力 | aerodynamic drag | 使弹道更扁、需更大仰角 |
| 延迟 | latency | 曝光到命中的时间总和 |
| 抖动 | jitter | 逐帧随机波动 |
| 覆盖率/占空 | coverage/duty | 有检测/有控制的帧比例 |
| DPS | damage per second | 每秒有效命中伤害 |
| P90 | 90th percentile | 同场考生 90% 分位参考值 |
| 阈值 | threshold | 二值化门限 |
| 轮廓 | contour | 二值图边界点集 |
| 最小外接矩形 | min area rect | 旋转矩形 |
| 透视变换 | perspective transform | 单应变换把板拉正 |
| 感兴趣区域 | ROI | 只处理图像局部 |
| QoS | quality of service | 通信可靠性/队列策略 |
| DDS | data distribution service | ROS2 底层发布订阅 |
| ROS2 | robot operating system 2 | 机器人通信框架 |
| 仿真器 | simulator | 提供图像/姿态的虚拟环境 |
| 命中判定 | hit detection | 仿真器判定有效命中 |
| 标定 | calibration | 求内参/外参/畸变 |

## 7. 自检：公式单位、三讲边界与易混点

### 7.1 单位自检（写完公式逐项对）

| 量 | 正确单位 | 常见错误 |
|---|---|---|
| PnP 物点/平移、Target position、弹道 d/h | m | 把 mm 直接代入 m 公式（差 1000 倍） |
| 像素坐标、K 的 fx/fy/cx/cy、重投影误差 | px | 把归一化坐标当像素 |
| Command 内部 yaw/pitch、弹道 θ、四元数旋转 | rad | 与 ROS 消息的 deg 混用（IO 边界才转 deg） |
| 时间戳/图像年龄/飞行时间 | s（日志可 ms） | 把 ms 当 s 代入 t_f |
| 弹速、速度 | m/s | 把 cm/s 当 m/s |
| DPS | 伤害/s（20 s 窗口） | 用命中率当 DPS |

### 7.2 三讲边界自检

- **第三讲只输出图像观测**：四角点+置信度；不包含 PnP、不包含 3D、不包含弹道。答辩若把 PnP 说成第三讲内容，是串讲。
- **第四讲只输出目标状态**：位置/速度（m、m/s，世界系）；包含 PnP、坐标变换、状态机、测速/运动模型；不包含弹道、不包含开火门控、不包含 25° 零位换算。
- **第五讲只输出指令**：绝对 yaw/pitch + control/shoot；包含命中时刻预测、弹道、云台限速/延迟补偿、火控请求；不包含检测、PnP、选板（选板在第四讲）。
- 常见混淆：把“25° 零位”说成第四讲标定；把“延迟补偿”说成第四讲；把“IPPE 双解”说成第五讲；把“DPS”说成第三讲检测指标。

### 7.3 数值/结论自检（本文已核对）

- 3 m、25 m/s：t_f≈0.12 s，下坠 ½·9.81·0.12²≈7.1–7.2 cm（与讲5 一致）。
- 2 rad/s×0.03 s=0.06 rad=3.44°，3 m 处≈18 cm（第二讲思考题的【推断】答案）。
- 2 rad/s 旋转靶 90° 一块板 → 0.785 s 换板；水平平射 command.pitch=25°（讲2 §6.3、讲5 §二、lesson05_aiming.cpp:258 三处一致）。
- 讲义小装甲板 0.135 m×0.056 m 与当前模型 0.1258 m×0.0596 m 不同，属“MARKER 口径 vs 灯条中心线模型”差异，见 §8。

## 8. 数据冲突、历史结论与已否决说法（答辩红线）

> 规则：以下说法**不要当结论引用**；若必须提，先加“历史/已否决”，并给出当前口径。数据以 S8 和当前代码为准。

| # | 说法（旧/讲义） | 状态 | 当前口径与证据 |
|---|---|---|---|
| C1 | 小装甲板 0.135 m×0.056 m（讲5 §一） | 口径冲突 | MARKER 板约 133.77×53.89 mm；PnP 模型（灯条中心线）0.1258×0.0596 m（configs/lesson04.yaml:19-31；S8 §6.3）。答辩两种口径都说明 |
| C2 | 连续 3 帧确认进入 TRACKING（S4/讲义、configs/lesson04.yaml:10） | 已演进 | 当前主配置 confirm_frames=2（configs/lesson05_tracking.yaml:13；S8 §6.4 亦为 2）；3 是旧教学基线 |
| C3 | 速度窗约 0.2 s（docs/lesson04_algorithm_notes.md:31） | 已演进 | 当前主配置 velocity_window_s=0.08（configs/lesson05_tracking.yaml:12）；0.2 s 是第四讲验收口径 |
| C4 | 处理延迟 8 ms、仿真 delay=0（讲5 §一示例） | 教学示例 | 当前实测 image_age p50 35–40 ms、处理 p50 8.5–9.6 ms；真机 delay≈0.11 s；仿真发弹延时≈0，但图像年龄不是 8 ms（S8 §3.4/§6.6） |
| C5 | hybrid depth_sigma=600 | 【历史/已否决】 | 历史方案；曾未接线，11-27 接线后 A/B 无收益回退 350（docs/fix_status_20261127.md:165；README.md:91）；当前 σ=350 mm（configs/lesson05_tracking.yaml:143） |
| C6 | 旧 hybrid 专用 yaml 成绩（coast_static 250 等） | 【历史/不可引用】 | 默认入口与验收脚本使用主 YAML；hybrid 专用 yaml 未用于默认复现（S8 §6.8 #1）；旧 hybrid yaml 成绩不能当当前成绩 |
| C7 | 修复前 QueryFailure 下的旋转 DPS | 【历史/不可混表】 | 2026-11-27 命中判定修复后旋转面板整体上移；README.md:65-74 明确前后不可直接混表 |
| C8 | 灯条端点 50% 剖面亚像素精修“能提升角点精度”，可默认开 | 【已否决】 | 合成图 p50 0.359→0.058 px，但真实仿真闭环旋转 −6 点、平移 −13~−16 点；默认 false（docs/lightbar_subpixel.md §6.1；S8 §3.3） |
| C9 | PnP 联合支解/多帧投票“能把错支率 19–22% 压到 2–3%”，应默认开 | 【离线好/闭环坏】 | 默认关（configs/lesson05_tracking.yaml:223-226；S8 §6.3）：闭环旋转 DPS 42.8→40.3，属负结果 |
| C10 | 选板提前 30 ms 换板更好 | 【已否决】 | 实测旋转 59.7/60.9%→56.7/56.2%，打车身 5–8 发涨到 14–16 发；默认 aim_slot_lookahead_ms=0（configs/lesson05_tracking.yaml:219-222） |
| C11 | 开火朝向门控 fire_min_facing=0.85 能提升 | 【已否决】 | 历史 −22 DPS；当前 fire_min_facing=0.5 在数学上不生效（最正对板恒有 facing≥0.707），真正限制是火控容差与云台到位（S8 §6.5；README.md:61-63） |
| C12 | opencv 加权 88.59 是正式成绩 | 口径误用 | 88.59 是 12-01 sprint **跨会话上界**（非官方口径）；官方口径当前估计 87.6–88.6（S8 §3.6/§9.2）；hybrid 88.90 同样是跨会话上界，官方口径 86.9–87.0（S8 执行摘要） |
| C13 | “hybrid 检测更强，所以实战更强” | 已否决 | 网络本体强但闭环 DPS 未转化，且引入 CUDA/权重/同步依赖；正式计分推荐 A 线（S8 §4.7/§7.4） |
| C14 | 仿真无空气阻力=实车也无/可忽略 | 口径错 | 本地仿真 aerodynamics.enabled=false，弹丸只受重力；实车必须考虑阻力、弹速波动与散布（S8 §6.6；S5 §二） |
| C15 | 用“最近 IMU 反馈”代替图像时刻姿态是允许的近似（S4 教学基线） | 已演进 | 当前代码用 poses_ 队列按图像 timestamp slerp 插值；旧 docs/lesson04_engineering_baseline.md:28 记录的是历史实现 |

> 答辩建议：主动说“我们区分教学基线/当前实现/最新实测”；被问到旧数字时说“那是 QF 修复前/不同口径，不能混表，当前以 12-02 复测为准”。这比背一个漂亮但错误的数字更稳。