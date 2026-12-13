# 八项相关工作与 XYθ 导航的创新边界

**窄谷里，车头朝北和朝南都放得下，车辆却可能无法从一个朝向转到另一个。** 这个反例把问题缩小到三步。先判断同一位置哪些航向可以通过实际转向互达，再核算经该点换挡的费用，最后判断车辆从候选前沿能否回到可调头处。现有实验支持在特定场景中研究这三步的组合，八篇论文的覆盖范围不足以判定首创。

核验日期为 2026-12-13。本仓实现以 [9e841fb](https://github.com/CQULzz/nav_goal/tree/9e841fb159428061f868b7e1d3f7b821558d599d) 为准。核查对象来自 [X1 任务卡](../tasks/TASK_BREAKDOWN.md)和[课题需求摘编](../tasks/ORIGINAL_TASK_SPEC.md)。仓内只保存了报告摘编，简称对应的版本根据原文、作者页或代码仓库确定。

## 五个维度的比较

“单任务”列记录一次起终查询、采图或探索任务的组织方式。“在线更新”列区分重新规划、补充观测和撤销旧边。表中页码依据见下方同名条目。

| 工作 | 转向 | 代价 | 运动学 | 单任务 | 在线更新 |
|---|---|---|---|---|---|
| SE(2) NavMesh | 相邻航向层同点转向 | 纵向、横向和旋转用时 | 全向平移及偏航 | 实机先采图，支持多次查询 | 点云变化后局部重建 |
| dRVG | 层间同点旋转 | 平移长度和累计转角 | 全向多边形机器人 | 空图到指定终姿 | 新扫描并入旧图，静态障碍下保留旧边 |
| DGT-Map | 直行、左转、右转 | 按位移查后继格方向代价 | 有最小半径的 Hybrid A*，Ackermann 跟踪 | 给定起终点全局选路 | 预先生成方向图，跟踪时运行 MPPI |
| SPARTA | 接近角决定风险分布 | 任务代价和尾部风险 | 仿真 Ackermann，硬件规划用独轮车模型 | 多次到目标试验 | 预建点云上滚动优化 |
| SPARS2 | 构型间局部连接 | 路径长度及绕行约束 | SE(2)、SE(3) 刚体算例 | 复用路网回答多次查询 | 采样增图，感知改图未核实 |
| Bridge Test | 保留自由中点，转向另验 | 评估采样与判碰开销 | 点及关节机器人 | 多查询 PRM，实验逐查询首解即停 | 构图采样，传感更新未核实 |
| FAR Planner | 全局折线交给局部跟踪 | 可见图最短路 | 局部规划器生成可跟踪轨迹 | 逐目标清图和复用图均有试验 | 局部与全局关联，增删可见边 |
| GBPlanner | 惩罚偏离探索方向 | 体积增益、距离、方向和续航 | 飞行器，位置加航向 | 探索、重定位及返航 | 每轮局部建图并扩展全局图 |

## 可以由本仓数据回答的问题

### 合并同一点的航向会丢失什么

SE(2) NavMesh 和 dRVG 已在层间表达转向，dRVG 还覆盖了从未知静态环境到给定目标的在线规划。本仓的具体选择是按转向扫掠得到有向弧，以双向可达性划分强连通分量，保留分量内的入向、出向、动作和费用。窄谷 C 的南北站姿分成两个分量，湾内则可经四次 45° 转向互达。T18 的 12 个固定观测查询中，完整组通过 11 个，只留首个分量时通过 9 个。增加的两次通过集中在 D 的种子 41、43。该对照改变了保留的状态数，不能单独证明这种压缩优于保留所有航向。[旋转图](../src/rotation.cpp) · [T4 旋转记录](../progress/runs/T4/scc.csv) · [T18 逐次数据](../progress/runs/T18/ablation.csv)

### 方向分数能否直接证明可以倒车

DGT-Map 的方向层和 SPARTA 的接近角风险都已有实证。接入本仓时需要明确分数的意义、车头朝向、位移方向与挡位。DGT-Map 的高值代表难行，本仓高分代表易行。直线倒车时车头与位移相反，弧段还涉及弦与切向的差别。T3 的单向坡中，车头朝东前进 2 m 通过，同姿倒车触发向西禁行，关闭该独立约束后倒车通过。这只检验合成规则，真实坡面上的同姿倒车能力仍需测量。[动作实现](../src/motion.cpp) · [T3 逐动作记录](../progress/runs/T3/actions.csv)

### 桥接和捷径各检验哪一步

Bridge Test 用几何判碰定位候选点。本仓 T7 中的桥接检查有序前驱到后继之间是否已有可行通路。旧图只有反向路径时仍接纳桥接。若有路，比较经候选的换挡、转向和行驶总价与旧图绕行费用。在 T7 人工图中，新路费用为 10、倍率为 1.3，旧路费用 13 时拒绝，14 时接纳。SPARS2 定理 3 的渐近路径长度界含加性项 4Δ，有向扩展另列为开放问题。这里的 1.3 是局部准入阈值。[候选准入](../src/sparsify.cpp) · [T7 人工对照](../progress/runs/T7/admission.csv)

稀疏化也会漏路。T18 全收候选组通过 12/12，完整组在 D 的种子 42 缺路。两组累计边数分别为 2,275 和 1,317。去掉门户角色后通过数仍为 11/12。该实验给出了路径保留和图规模的取舍，对门户的独立收益仍缺乏支持。[T18 消融回执](../progress/runs/T18/SUMMARY.md)

### 在前沿选择时给退路计价有什么作用

FAR Planner 已在未知环境里试探给定目标并维护可见图，GBPlanner 也积累全局路径支持返航。本仓从允许实际调头的状态出发，沿有效道路反查每个到达航向和挡位的返回费用。T14 给两条岔路设置了相同的去程费用。把缺少退路的罚值由 25 降到 0 后，规划器从有退路的分支改选了无已知退路的分支。T18 取消这一惩罚后，B 的三个种子都选择了无已知退路的前沿。这测量了决策变化，实际被困率仍待独立闭环验证。[退路搜索](../src/frontier.cpp) · [T14 岔路明细](../progress/runs/T14/frontiers.csv) · [T18 原表](../progress/runs/T18/ablation.csv)

### 一次任务能否收回构图成本

T19 在 200 m 廊道里测得稠密组与增量格点组的全程 CPU 耗时比，近湾为 0.647，远湾为 1.627，取三个配对种子的中位数。湾位置改变会使时间优势反转。T19 的稀疏组和窄谷 C 的 XYθ 闭环都采用观测格点图。修复后向探测后，C 的离线复跑中 dense、max2d、xytheta 都在 14 步到达，mean2d 仍在起点停止。CMU AEDE 只复验了 XYθ。要把这些结果归功于 T6/T7 的候选和稀疏化规则，还缺少同一在线任务下的直接对照。[T19 计时报告](performance.md) · [C 修复后的基线](valley_c/offline/baselines.csv) · [AEDE 复验](valley_c/README.md)

## 原文、定位与待验证假设

页码从所链 PDF 第一页起算，含首页。下列书目链接指向 DOI 或正式出版目录，证据链接携带 PDF 起始页码，阅读器也可按标注的章节或图式定位。FAR Planner 记录 IROS 2022 的出版年，页码取 arXiv v3。GBPlanner 依照 [gbplanner1 的引用说明](https://github.com/ntnu-arl/gbplanner_ros/blob/b0c77d04eaeb969cea364e796b47ca30e095d951/README.md)选用 IROS 2019 论文，采用[作者上传的八页稿](https://www.researchgate.net/publication/333916528_Graph-based_Path_Planning_for_Autonomous_Robotic_Exploration_in_Subterranean_Environments)。SPARTA 按地形接近角这一主题和原文展开式确定。

已定位的代码链接固定到查阅时的提交。作者仓库快照用于定位实现，OMPL 1.6.0 用于查看参考实现。八篇论文的实验二进制与源码提交对应关系均未核实。证据表保存了七份可直接下载的 PDF 的 SHA-256。GBPlanner 的作者稿通过网页逐页核对，直接下载返回 HTTP 403，未取得原始字节。[证据表](../progress/runs/X1/sources.csv)

<!-- X1 sources -->

### SE(2) NavMesh

Shuyang Shi, Kaixian Qu, Changan Chen, Ines Kast, Yuntao Ma, Marco Hutter（2026）。[SE(2) Navigation Mesh](https://doi.org/10.48550/arXiv.2607.01454)。arXiv 2607.01454v1。[原文共 20 页](https://arxiv.org/pdf/2607.01454v1)

**原文证据**　全向地面机器人在同一航向层平移，在同一位置的相邻可行层间旋转。连续偏航足迹掩码覆盖层内角区间。平移时间取纵横位移绝对值分别除以对应速度再求和，转向时间按转角和角速度计算。 [第 4 页 §III](https://arxiv.org/pdf/2607.01454v1#page=4)、[第 6–7 页 §V-A 图5、式(15)、(22)–(23)](https://arxiv.org/pdf/2607.01454v1#page=6)、[第 8 页 §V-C 式(27)–(28)](https://arxiv.org/pdf/2607.01454v1#page=8)

**适用边界**　点云变化触发局部重建，已有区域可供多次查询。实机测试先遥操作采图，再利用所得网格导航。文末把自主探索集成列为后续方向。 [第 4 页 §II 末段](https://arxiv.org/pdf/2607.01454v1#page=4)、[第 9–10 页 §V-D 图8](https://arxiv.org/pdf/2607.01454v1#page=9)、[第 16 页 §VI-C 图16](https://arxiv.org/pdf/2607.01454v1#page=16)、[第 18 页 §VII](https://arxiv.org/pdf/2607.01454v1#page=18)

**本仓待检验假设**　在相同足迹和观测下，把同点航向按实际可互达性分组，能否保留更多带挡位的可执行路线？

**代码版本**　[未核实 · 项目页标注 Code (soon)](https://se2-navmesh.github.io/)

### dRVG

Duo Zhang, Hechen Zhang, Junshan Huang, Jingjin Yu（2026）。[dRVG: Quadtree-Guided, Resolution-Complete Online Motion Planning for Polygonal Robots in Unknown Environments](https://doi.org/10.48550/arXiv.2609.31412)。arXiv 2609.31412v1。[原文共 8 页](https://arxiv.org/pdf/2609.31412v1)

**原文证据**　全向多边形机器人从空图出发，目标位姿已给定。层内平移、层间同点转向，执行代价加权累计路径长度和绝对转角。每次扫描合并局部可见图，目标暂不可达时由四叉树选择可达的未扫描位置。 [第 2 页 §III 式(1)–(5)](https://arxiv.org/pdf/2609.31412v1#page=2)、[第 3 页 §IV-A、B 式(6)](https://arxiv.org/pdf/2609.31412v1#page=3)、[第 4 页 算法1–2](https://arxiv.org/pdf/2609.31412v1#page=4)

**适用边界**　定理在无时限条件下比较同角分辨率的全图 RVG，要求静态环境、精确中心扫描与几何运算、机器人及层包络满足星形条件。超时没有不可达证明。实验使用足迹扫描，须区分证明与实测的观测模型。 [第 1 页 摘要](https://arxiv.org/pdf/2609.31412v1#page=1)、[第 4 页 假设V.1、图4](https://arxiv.org/pdf/2609.31412v1#page=4)、[第 5 页 定理V.1](https://arxiv.org/pdf/2609.31412v1#page=5)

**本仓待检验假设**　有限量程、方向通行约束和可撤销道路同时存在时，按到达挡位核算调头退路，能否减少无退路的前沿选择？

**代码版本**　[未核实 · 第一作者主页未定位论文实现提交](https://duozhangrobotics.github.io/)

### DGT-Map

Jaskrit Singh, Kashif K. Noori, Jing Xiao, Constantinos Chamzas（2026）。[DGT-Map: Directional Global Traversability Mapping Utilizing Multi-Task Learning for Heterogeneous Vehicles](https://doi.org/10.48550/arXiv.2609.30461)。arXiv 2609.30461v2。[原文共 8 页](https://arxiv.org/pdf/2609.30461v2)

**原文证据**　按位置、方向、车型预测代价，实验用八层，C = 1 − L，值越大越难通行。Hybrid A* 在直行与左右转弧上逐段查占用，未知按占用处理。软代价在后继格按位移角选层，边费为 s(1+C′)。 [第 3 页 §III 式(1)](https://arxiv.org/pdf/2609.30461v2#page=3)、[第 4 页 §IV-C 式(4)–(5)](https://arxiv.org/pdf/2609.30461v2#page=4)、[第 5 页 §IV-D 图3、式(6)–(11)](https://arxiv.org/pdf/2609.30461v2#page=5)

**适用边界**　预测面向前向行驶，路径由 Nav2 MPPI 跟踪并转换为 Ackermann 控制。CARLA 每次给起终点，方向图在规划前离线生成。式(7)使用格间位移角。据此推算，理想直线倒车时位移方向与车头相差 π，弧段还须区分弦方向和瞬时切向。 [第 4 页 §IV-C](https://arxiv.org/pdf/2609.30461v2#page=4)、[第 5 页 §IV-D.2–4](https://arxiv.org/pdf/2609.30461v2#page=5)、[第 6 页 §V 图4](https://arxiv.org/pdf/2609.30461v2#page=6)、[第 8 页 §VII](https://arxiv.org/pdf/2609.30461v2#page=8)

**本仓待检验假设**　在保持车头朝向的倒车实验中，独立的位移许可与地形代价能否预测同一坡面上的真实通过结果？

**代码版本**　[未核实 · 论文及实验室发表目录未定位实现提交](https://elpislab.org/publications/)

### SPARTA

Zihao Dong, Alan Papalia, Leonard Jung, Alenna Spiro, Philip R. Osteen, Christa S. Robison, Michael Everett（2025）。[Learning Smooth State-Dependent Traversability from Dense Point Clouds](https://proceedings.mlr.press/v305/dong25a.html)。CoRL · PMLR 305, 1654–1671。[原文共 18 页](https://raw.githubusercontent.com/mlresearch/v305/main/assets/dong25a/dong25a.pdf)

**原文证据**　SPARTA 指 Smooth Point-cloud Approach-angle Reasoning for Terrain Assessment。模型由点云预测傅里叶系数，按接近角计算风险分布参数。仿真以 Ackermann 运动学做 MPPI 优化，综合目标距离、超速和速度加权的尾部风险 CVaR。 [第 2 页 §1 方法全称](https://raw.githubusercontent.com/mlresearch/v305/main/assets/dong25a/dong25a.pdf#page=2)、[第 4 页 §3.2 式(3)](https://raw.githubusercontent.com/mlresearch/v305/main/assets/dong25a/dong25a.pdf#page=4)、[第 6–7 页 §3.4、§4.3 式(5)–(7)](https://raw.githubusercontent.com/mlresearch/v305/main/assets/dong25a/dong25a.pdf#page=6)

**适用边界**　光滑性结论针对分布参数，离散分布的 CVaR 仍可能不连续。硬件规划采用独轮车模型，另一条路线的危险障碍由虚拟放置生成。规划假设可访问预建的完整点云。 [第 5–6 页 §3.3–3.4 定理1](https://raw.githubusercontent.com/mlresearch/v305/main/assets/dong25a/dong25a.pdf#page=5)、[第 8 页 §4.4 图8](https://raw.githubusercontent.com/mlresearch/v305/main/assets/dong25a/dong25a.pdf#page=8)、[第 9 页 §6](https://raw.githubusercontent.com/mlresearch/v305/main/assets/dong25a/dong25a.pdf#page=9)

**本仓待检验假设**　在观测缺失和角度插值下，连续风险估计能否减少误选，同时保持旋转扫掠与换挡可行性的独立检查？

**代码版本**　[作者仓库快照 · neu-autonomy/SPARTA · 747a05f40b](https://github.com/neu-autonomy/SPARTA/tree/747a05f40bc34d367a23f1dd95db366f9376b967)

### SPARS2

Andrew Dobson, Kostas E. Bekris（2013）。[Improving Sparse Roadmap Spanners](https://doi.org/10.1109/ICRA.2013.6631156)。ICRA, 4106–4111 · 作者稿。[原文共 6 页](https://people.cs.rutgers.edu/~kb572/pubs/spars2.pdf)

**原文证据**　通过覆盖、连通、界面和质量捷径准入样本。构型间调用局部连接器，以路径长度衡量质量。图6使用 100 个查询，建图过程持续采样，文中缺少随新感知撤销旧边的实验。 [第 2 页 §III 图2、定义1–3](https://people.cs.rutgers.edu/~kb572/pubs/spars2.pdf#page=2)、[第 3–4 页 §IV 算法1、4](https://people.cs.rutgers.edu/~kb572/pubs/spars2.pdf#page=3)、[第 5 页 §VI 图6](https://people.cs.rutgers.edu/~kb572/pubs/spars2.pdf#page=5)

**适用边界**　共同邻域中的可见交集若非空须有正测度，样本和节点满足净空条件。停止参数 M 趋于无穷时，路径长度界含乘性项 t 和加性项 4Δ。论文把有向边推广列为开放问题，本仓局部比较不能沿用该全局界。 [第 4 页 §V 假设1–2](https://people.cs.rutgers.edu/~kb572/pubs/spars2.pdf#page=4)、[第 5 页 定理3](https://people.cs.rutgers.edu/~kb572/pubs/spars2.pdf#page=5)、[第 6 页 §VII](https://people.cs.rutgers.edu/~kb572/pubs/spars2.pdf#page=6)

**本仓待检验假设**　相同构图预算下，将候选内部转向和换挡计入有序绕行比较，能否在降低图规模时保留关键通路？

**代码版本**　[参考实现 · OMPL 1.6.0 SPARStwo，论文实验版本未核实 · e2994e580f](https://github.com/ompl/ompl/blob/e2994e580fcba0eb117e38bd1dc7439c4beb35ef/src/ompl/geometric/planners/prm/SPARStwo.h#L63-L77)

### Bridge Test

David Hsu, Tingting Jiang, John Reif, Zheng Sun（2003）。[The Bridge Test for Sampling Narrow Passages with Probabilistic Roadmap Planners](https://doi.org/10.1109/ROBOT.2003.1242285)。ICRA, 4420–4426 · 作者录用稿。[原文共 7 页](https://adacomp.org/wp-content/uploads/2016/01/icra03.pdf)

**原文证据**　多查询 PRM 构图时，在构型空间抽取两个相近且碰撞的端点，若中点自由就将中点作为样本。混入均匀采样改善开阔区域覆盖。局部连边另做无碰检查。 [第 2 页 §II](https://adacomp.org/wp-content/uploads/2016/01/icra03.pdf#page=2)、[第 3 页 §III 算法1](https://adacomp.org/wp-content/uploads/2016/01/icra03.pdf#page=3)、[第 4 页 §IV 式(3)](https://adacomp.org/wp-content/uploads/2016/01/icra03.pdf#page=4)

**适用边界**　尖角附近也会生成无用样本。实验涉及点机器人和关节机器人，找到首条路径即停，记录判碰与耗时。自由中点仅能证实该构型无碰，车辆可否调头及通过仍需校验。 [第 4 页 图3(b)](https://adacomp.org/wp-content/uploads/2016/01/icra03.pdf#page=4)、[第 5 页 §V 图6、表I](https://adacomp.org/wp-content/uploads/2016/01/icra03.pdf#page=5)、[第 6 页 §VI](https://adacomp.org/wp-content/uploads/2016/01/icra03.pdf#page=6)

**本仓待检验假设**　在几何宽度足够、仅某些方向能通过的坡面上，按可行角域和动作出度选点能否补足几何采样的遗漏？

**代码版本**　[参考实现 · OMPL 1.6.0 C++ 采样器，论文 Java 实验版本未核实 · e2994e580f](https://github.com/ompl/ompl/blob/e2994e580fcba0eb117e38bd1dc7439c4beb35ef/src/ompl/base/samplers/src/BridgeTestValidStateSampler.cpp#L15-L38)

### FAR Planner

Fan Yang, Chao Cao, Hongbiao Zhu, Jean Oh, Ji Zhang（2022）。[FAR Planner: Fast, Attemptable Route Planner using Dynamic Visibility Update](https://doi.org/10.1109/IROS47612.2022.9981574)。IROS, 9–16 · arXiv 2110.09460v3。[原文共 8 页](https://arxiv.org/pdf/2110.09460v3)

**原文证据**　将局部障碍多边形关联到全局可见图，增加可见边并移除受阻边。连接当前位置与目标并搜索最短路。允许尝试未知空间和仅搜索自由空间是两种选项，图1展示盲端改道。 [第 1 页 图1](https://arxiv.org/pdf/2110.09460v3#page=1)、[第 3 页 §III-B、C](https://arxiv.org/pdf/2110.09460v3#page=3)、[第 4 页 算法2、§III-C](https://arxiv.org/pdf/2110.09460v3#page=4)

**适用边界**　局部规划器为跟踪航点生成满足运动学与动力学约束的轨迹。地面仿真对未知环境逐目标重置规划器，另测部分已知地图。全局可见边本身缺少按车头、到达挡位计价的调头证明。 [第 4 页 §IV、§IV-A](https://arxiv.org/pdf/2110.09460v3#page=4)、[第 5 页 §IV-A 图6](https://arxiv.org/pdf/2110.09460v3#page=5)

**本仓待检验假设**　在同样从空图出发的任务里，把可验证退路代价加入前沿排序，能否抵消额外的更新和查询时间？

**代码版本**　[作者仓库快照 · MichaelFYang/far_planner · 3776b83bd4](https://github.com/MichaelFYang/far_planner/tree/3776b83bd4c4e41e4296bdc9579e4f7e510b8162)

### GBPlanner

Tung Dang, Frank Mascarich, Shehryar Khattak, Christos Papachristos, Kostas Alexis（2019）。[Graph-based Path Planning for Autonomous Robotic Exploration in Subterranean Environments](https://doi.org/10.1109/IROS40897.2019.8968151)。IROS, 3105–3112 · 作者公开稿，稿件编号 1749。[原文共 8 页](https://www.researchgate.net/profile/Shehryar-Khattak/publication/333916528_Graph-based_Path_Planning_for_Autonomous_Robotic_Exploration_in_Subterranean_Environments/links/6016e5f0299bf1b33e3d27c7/Graph-based-Path-Planning-for-Autonomous-Robotic-Exploration-in-Subterranean-Environments.pdf)

**原文证据**　局部无向随机图以直线尝试无碰连接。对 Dijkstra 路径评估可见体积、路径长度和相对探索方向的偏离。每轮向全局图加入最佳路径及高增益分支，局部探索耗尽时重定位，结合剩余续航规划返航。 [第 2 页 §III 问题1–2](https://www.researchgate.net/profile/Shehryar-Khattak/publication/333916528_Graph-based_Path_Planning_for_Autonomous_Robotic_Exploration_in_Subterranean_Environments/links/6016e5f0299bf1b33e3d27c7/Graph-based-Path-Planning-for-Autonomous-Robotic-Exploration-in-Subterranean-Environments.pdf#page=2)、[第 3 页 §IV-B 式(1)](https://www.researchgate.net/profile/Shehryar-Khattak/publication/333916528_Graph-based_Path_Planning_for_Autonomous_Robotic_Exploration_in_Subterranean_Environments/links/6016e5f0299bf1b33e3d27c7/Graph-based-Path-Planning-for-Autonomous-Robotic-Exploration-in-Subterranean-Environments.pdf#page=3)、[第 4 页 算法1–2、§IV-C](https://www.researchgate.net/profile/Shehryar-Khattak/publication/333916528_Graph-based_Path_Planning_for_Autonomous_Robotic_Exploration_in_Subterranean_Environments/links/6016e5f0299bf1b33e3d27c7/Graph-based-Path-Planning-for-Autonomous-Robotic-Exploration-in-Subterranean-Environments.pdf#page=4)

**适用边界**　任务目标是探索未知体积并返航，状态包含三维位置和航向，实验平台是飞行器。对探索方向突变的惩罚无法直接给出地面车辆倒挡入湾的可行性或费用。 [第 2 页 §III](https://www.researchgate.net/profile/Shehryar-Khattak/publication/333916528_Graph-based_Path_Planning_for_Autonomous_Robotic_Exploration_in_Subterranean_Environments/links/6016e5f0299bf1b33e3d27c7/Graph-based-Path-Planning-for-Autonomous-Robotic-Exploration-in-Subterranean-Environments.pdf#page=2)、[第 4 页 §IV-C](https://www.researchgate.net/profile/Shehryar-Khattak/publication/333916528_Graph-based_Path_Planning_for_Autonomous_Robotic_Exploration_in_Subterranean_Environments/links/6016e5f0299bf1b33e3d27c7/Graph-based-Path-Planning-for-Autonomous-Robotic-Exploration-in-Subterranean-Environments.pdf#page=4)、[第 5 页 §VI 图4](https://www.researchgate.net/profile/Shehryar-Khattak/publication/333916528_Graph-based_Path_Planning_for_Autonomous_Robotic_Exploration_in_Subterranean_Environments/links/6016e5f0299bf1b33e3d27c7/Graph-based-Path-Planning-for-Autonomous-Robotic-Exploration-in-Subterranean-Environments.pdf#page=5)

**本仓待检验假设**　给定目标的地面导航中，以返回费用最低的可达调头位为锚点，能否比仅按探索收益选路更少陷入死路？

**代码版本**　[作者仓库快照 · ntnu-arl/gbplanner_ros 的 gbplanner1 分支 · b0c77d04ea](https://github.com/ntnu-arl/gbplanner_ros/tree/b0c77d04eaeb969cea364e796b47ca30e095d951)

<!-- end X1 sources -->

## 复查方式

在仓库根目录运行 `python3 scripts/literature.py` 检查原文定位及报告与表格的一致性，运行 `python3 tests/X1_literature.py` 复测覆盖范围及损坏样例。两条命令均离线运行。页码处的原意、数学假设和版本归属由人工对照所链原文核实。[X1 回执](../progress/runs/X1/SUMMARY.md)
