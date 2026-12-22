# dsa-logistics-graph

《数据结构与算法》讨论课项目：邻接数组实现的加权无向图 `arrayWGraph<T>` + 判环 `cycle()` + 物流配送路径优化（精确/启发式 TSP、精确/启发式 CVRP）。本版本完成了数据结构、路由算法、启发式与性能实验的系统性优化。

## 核心特性与优化一栏

**图结构 `src/arrayWGraph.h`**

- 邻接数组采用紧凑 CSR 思路：`edges[]` 每边一份；`arcs[]` 每无向边存两条 `{to, edgeIndex}`，按顶点连续分组；`start/count` 定位。
- `Arc` 不再重复保存权值，只存两个 `int`；权值唯一来源是 `edges[edgeIndex].weight`。double权下理论总内存由162.5KB降至112.5KB（n=1600,m=3200）。
- `unordered_map<uint64_t,int>` 哈希索引边，`findEdge/insert/erase/existsEdge` 平均 O(1)；批量建图由最坏 O(cnt²) 降为平均 O(cnt)。
- 纯改权已有边只写 `edges[idx].weight`，不重建、不扫描邻接段、不使迭代器失效；已有迭代器立即读到新权值。
- 重建策略 `RebuildPolicy::{Lazy,Eager,Adaptive}`：Lazy默认；Eager每次拓扑写后立即重建；Adaptive检测“读触发重建→马上拓扑写”的交替模式，两次后自动切Eager，避免反复意外承担重建延迟。
- State由`shared_ptr`管理：迭代器持共享State，图对象析构/赋值后仍可安全读完自己的快照；同一State上拓扑修改会递增version，旧迭代器抛`std::logic_error`而非读悬空内存。深拷贝/赋值采用独立新State，赋值用copy-and-swap提供强异常安全。
- 官方`insertEdge(edge<T>*)`保留且不接管所有权；新代码用零堆分配重载`insertEdge(v1,v2,w)`或栈对象。测试/基准已无`new weightedEdge`。

**判环 `src/sahni/graph.h`**

- 规定公有方法 **`graph<T>::cycle()` 为显式帧栈迭代DFS**，不再递归，极长链无栈溢出；`cycleIterative()`为同一实现；`cycleRecursive()`仅作教学对照。
- 随机图与并查集对拍；规定`cycle()`与`cycleIterative()`在n=100000长链上实测。
- 修补官方`connected()`：reach数组清零、空图`n<=0`直接返回true，避免越界。

**精确TSP/CVRP `src/logistics.h`**

- 所有TSP/VRP入口先`requireComplete`：缺边手造图抛明确异常，不让∞进入DP或最近邻越界。
- Held–Karp TSP与精确CVRP的parent数组由`int`压缩为`signed char`（m≤18/16足够），降低DP内存。
- `solveTSPNN2Opt`升级为**确定性多起点NN/最便宜插入+2-opt+Or-opt**：n≤65尝试每个客户作NN第一个客户（更大n前64个），另加最近仓库客户、最远仓库客户作种子的最便宜插入构造；每条路线2-opt与链长1..5 Or-opt（含反向）交替下降至局部最优。
- `solveVRP`（m≤16）用**集划分DP**替代标号枚举：先对客户子集做Held–Karp得满足容量的`routeCost[S]`，再固定最低位客户锚点做无标号划分DP，消除K!重复；按容量下界`ceil(totalDemand/Q)`筛选最终k。时间`O(m²2^m+K·3^m)`，空间`O((K+m)2^m)`。同机m14,K4约15ms；m15,K4约41ms；m16,K4约109ms、m16,K16约242ms，因此上限由14提高到16。
- `solveVRPSavings`升级为**多起点参数化节约法/最便宜插入+VND+ILS迭代局部搜索**：
  - λ∈{0.4,0.6,0.8,1.0,1.2,1.5,2.0}，节约值`d0i+d0j−λ·dij`；λ=1即经典节约法。
  - 另加3个确定性顺序最便宜插入起点：新路线分别以“离仓库最远客户、最近客户、最大需求客户”为种子；总共尝试10个起点。
  - 所有正节约持续合并到不能合并，不在路线数刚降到K时停；更少车辆合法且可继续降费。
  - 每个可行起点做路线内2-opt、Or-opt（链长1..5两种方向）、跨路线广义relocate（链长1..5）、swap(1,1)、**2-opt\***尾部交换，直至各邻域均无改进。swap和relocate的候选成本用对称边差**O(1)增量计算**，不再复制路线整条重算；通过200组随机路线与完整重算结果的单调下降/容量/访问合法性校验。
  - 对当前最好解做**ILS迭代局部搜索**：固定随机种子，每轮随机做2～3次容量合法的swap扰动（含路线内顺序扰动），再完整VND；32轮中严格降费才接受，记录`ilsRounds/ilsImprovements`。
  - `VRPResult`显式`status/note/lowerBound/startsTried/startsFeasible/hasSolution()/isExact()`。总需求>KQ或单车>Q返回`Infeasible`（证明）；所有起点未压到K辆返回`HeuristicFailed`且注明“不证明不可行”；可行启发解为`HeuristicFeasible`，精确为`ExactOptimal`。
  - 质量指标：`lowerBound`取度数弛豫界与MST界的较大值，二者对对称CVRP均有效但较松；`vrpGapToLowerBoundPercent(cost,lb)`为到该下界的相对差距，是真实最优gap的上界，不能当成精确gap。

## 目录

```
src/
  arrayWGraph.h          # 本项目的邻接数组加权无向图（详见上）
  logistics.h            # TSP精确/多起点启发式；CVRP精确集划分DP/多起点增强节约法；状态与下界
  sahni/                 # 教材官方头文件27个（GCC兼容/官方bug最小修补；graph.h新增判环）
tests/
  test_arrayWGraph.cpp   # 59项：接口、迭代器、异常、拷贝、空图connected、继承算法
  test_lazy.cpp          # 64项：懒重建、纯改权零重建、失效保护、eager、Adaptive自动切换、迭代器跨析构/赋值存活
  test_cycle.cpp         # 16项：规定cycle()的边界/树/环/非连通图
  test_cycle_iter.cpp    # 310项：cycle()/cycleIterative()/cycleRecursive()随机对拍并查集、n=100000长链
  test_logistics.cpp     # 200项：TSP对拍/多起点局部最优；精确CVRP独立暴力oracle、m=16规模护卫；多起点节约/插入/ILS/状态/下界回归
bench/
  bench_compare.cpp      # 三表示对比：数组懒/即时重建、矩阵、链表（建图/判边/求度/遍历/理论内存）
  bench_micro.cpp        # 微基准：20万次纯改权；交替拓扑写下Lazy/Eager/Adaptive中位数耗时与重建次数
app/
  main.cpp               # 固定演示：TSP n=6/11/16；CVRP n=10（精确对比启发式）、n=31
docs/                    # 项目文件讲解.md、复杂度分析、报告第一/二/三版Word、讨论课汇报PPT、项目大纲、旧草稿与结果数据
build/                   # 编译产物（.gitignore忽略）
```

自动测试合计：**649项全部通过**（59 + 64 + 16 + 310 + 200）。仓库当前版本只保留**第六版 Word 报告** `docs/数据结构与算法讨论课报告_第六版.docx`，此前所有版本的Word已由第六版取代、不再保留在仓库中。第六版把时间与空间复杂度分析压缩为1.4节下的**1.4.6小节**（不再单列1.5章，也不再设1.5.1—1.5.6多级标题）：用5段精炼文字与1张汇总表保留分析口径、rebuild/接口摊还账、cycleIterative的Θ(n+e)计数、Held-Karp转移数m(m−1)2^(m−2)、CVRP的(3^m−1)/2枚举量及启发式参数化上界；表5为复杂度总览，工作量表顺延为表6。封面、摘要、目录不显示页码，目录仍只列到1.4等章节、不列1.4.6那一行，正文从目录下一章起按第1页计数。参考文献已按正文首次引用顺序整理为13条，补齐Sahni官网引用日期、中文译本译者与2015年出版信息，补充DOI以及最近邻/最便宜插入、2-opt、Or-opt、VND、2-opt*、ILS的原始出处，全部文献均在正文引用；同时仅将封面、摘要两部分恢复为此前较紧凑的上一版样式；1.3.5增补一段“物流层通过weightMatrix读取自研图、精确与启发式共用权重/tourCost口径、分别承担基准与扩展”的衔接说明；1.4.6再由1613字符压到1348字符，保留口径、图结构与判环计数、精确DP和启发式参数化上界五段及表5；结论扩写为三段，明确标出主要发现、心得感受与下一步工作；第六版以桌面中已填写工作量及贡献表的第四版为基础，仅在前言末尾新增“项目组分工”文段，按表6写明五位成员职责及贡献比例（23%、23%、18%、18%、18%，合计100%），其他正文、表格、封面、摘要、文献与格式均未改动；仅刷新因分页变化的目录页码。第六版沿用第五版的全部内容、分工与排版，未改文档内容，仅将文件名更新为第六版并上传；Word统计9155字、20页。`docs/物流配送路径优化系统-讨论课汇报PPT.pptx`为20页16:9深蓝主题的**8分钟直接汇报版**：从31页深化版中选取举证最有力的20页，覆盖实际问题、数据结构选择、算法设计、代码实现、复杂度/实测性能与649项测试数据；逐页备注重新计时，建议合计7分36秒，留约24秒缓冲；封面不设空白汇报人，分工与下一步已同步第六版。31页深化版留存本地作答辩备查。实测数据统一采用最终版本。

初次阅读源码建议先看[docs/项目文件讲解.md](docs/项目文件讲解.md)：它逐文件说明作用、源码阅读顺序、全部官方头文件、测试与基准的分工。

## 编译与运行（MSYS2 UCRT64 g++ 15.2实测，全部零警告）

```bash
cd "/e/DeepSeek本地/Logistics-Route-Optimization-System"
mkdir -p build
GXX="${GXX:-g++}"       # 本机为 /c/msys64/ucrt64/bin/g++.exe

"$GXX" -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni app/main.cpp -o build/logistics_demo.exe
for t in arrayWGraph lazy cycle cycle_iter logistics; do
    "$GXX" -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni "tests/test_$t.cpp" -o "build/test_$t.exe"
done
"$GXX" -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni bench/bench_compare.cpp -o build/bench_compare.exe
"$GXX" -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni bench/bench_micro.cpp -o build/bench_micro.exe

./build/logistics_demo.exe
for t in arrayWGraph lazy cycle cycle_iter logistics; do ./build/test_$t.exe; done
./build/bench_compare.exe > build/my_benchmark.csv 2> build/my_benchmark_verify.txt
./build/bench_micro.exe | tee build/my_micro.csv
```

预期测试汇总：

```text
checks: 59, failures: 0
lazy checks: 64, failures: 0
cycle checks: 16, failures: 0
cycle extended checks: 310, failures: 0
logistics checks: 200, failures: 0
```

## arrayWGraph<T> 使用契约摘要

- 顶点1..n；构造函数`arrayWGraph<T> g(n);`默认Lazy；`g(n,false)`=Eager；也可传`RebuildPolicy::{Lazy,Eager,Adaptive}`。
- `setRebuildPolicy(p)`切换并重置自适应计数；切Eager或`flush()`会立即处理待重建数据；`rebuildPolicy()/lazyRebuildEnabled()/rebuildsDone()`查询。
- `insertEdge(edge<T>*)`：官方非拥有型接口；重复点对仅更新边表权值；新边写边表/哈希并`dirty=true`、`version++`，按策略懒/即时重建。
- `insertEdge(v1,v2,w)`：便捷零堆分配重载。
- `eraseEdge(i,j)`：不存在/非法静默返回；存在则末尾边填补、更新哈希索引并失效旧迭代器。
- `existsEdge/degree/iterator/output`：读前`ensureBuilt()`，Lazy下首次读触发一次O(n+e)重建；哈希判边重建后平均O(1)。
- `buildFromEdges(cnt,u,v,w)`：一次批量写边表，哈希查重平均O(cnt)，最后只失效/重建一次；采用新State构建后swap提交，批量失败时原图与旧迭代器快照不受影响（强异常安全）；`clear()`清空。
- `myIterator`：调用方仍按官方约定`delete`；拓扑修改令同一State旧迭代器抛`std::exception`派生`logic_error`；图析构或赋值后旧迭代器持有旧State，可安全读完旧快照。
- 理论内存：`adjacencyMemoryBytes(n,e)=2e·sizeof(Arc)+(n+2)·2·sizeof(int)`，`Arc`为两个int；`edgeListMemoryBytes(e)=e·sizeof(UndirectedEdge)`。不含哈希桶、分配器和对齐额外开销。
- 残余复杂度：交替拓扑写/读在Lazy/Eager下每次约O(n+e)重建（实测两者吞吐同量级，Adaptive只自动选Eager稳定延迟）；`unordered_map`最坏理论O(e)但平均O(1)；重复调用`eraseEdge`不存在边查哈希平均O(1)。深度范围：本表是简单无向图，自环非法、重复边改权。

## 时间与空间复杂度（教材式分析摘要）

完整逐段推导见 [`docs/复杂度分析.md`](docs/复杂度分析.md)。记顶点数 n、无向边数 e、邻接项 2e、客户数 m=n−1、车辆上限 K、容量 Q；哈希查找按平均 O(1) 计（最坏 O(e)）。

| 模块/操作 | 时间 | 空间 |
|---|---|---|
| `arrayWGraph` 构造 | Θ(n) | 总结构 O(n+e) |
| `rebuild()` | Θ(n+e)：计数 n+2e、前缀和 n、游标 n、填入 2e | 结构 O(n+e)，临时 `cur` O(n) |
| 已有边 `insertEdge` 纯改权 | 平均 Θ(1) | 额外 O(1) |
| 新边 `insertEdge` / `eraseEdge` | Lazy 摊还期望 O(1)；Eager 每次另加 Θ(n+e) 重建；哈希最坏 O(e) | O(n+e) |
| 连续 t 次新边写入后首次读（Lazy） | O(t+n+e)；若每次 Eager 重建则上界 O(t(n+e)) | O(n+e) |
| `existsEdge` / `degree` / `next` | 补缓存后平均 O(1) / O(1) / O(1) | O(1) |
| 全图邻接遍历 | Θ(n+e) | O(n+e) |
| `buildFromEdges(cnt)` | 期望 O(cnt)；首次读或 Eager 另加 O(n+e) | 临时 State O(n+cnt) |
| `cycle()` = `cycleIterative()` | **Θ(n+e)**：每点入栈/出栈一次，每邻接项扫描一次 | 额外 O(n)：visited 与三个帧数组 |
| Held-Karp TSP | **Θ(m²2^m)**，转移数 m(m−1)2^(m−2) | O(m2^m)（dp+parent） |
| 暴力 TSP | O(n·(n−1)!) | O(n²)（权重矩阵） |
| TSP 多起点启发式 | 构造 O(n³)；打磨 O(s[(I₂+1)n²+(I_o+1)n³])，s=min(n−1,64)+2，I为接受改进次数 | O(n²) |
| 精确 CVRP | **O(m²2^m+K·3^m)**；第二层规范划分子集枚举约 (3^m−1)/2 每次k | O((K+m)2^m) |
| CVRP 启发式 | O(m³+m²logm+(A+1)K²n³)：构造/ILS轮数为常数，A为VND接受改进总次数 | O(n²) |

说明：首次改进局部搜索每次接受都严格降费、必然终止，但接受次数无实用多项式最坏上界，因此启发式用参数化复杂度如实给出；哈希平均 O(1) 不当作最坏保证。TSP/CVRP 精确算法分别以 m≤18/16 为硬上限。

## 实测数据（本机g++15.2 Release，绝对时间随负载波动）

**三表示对比（bench_compare，n=1600,m=3200）**

| 指标 | 数组(懒) | 数组(即时) | 邻接矩阵 | 邻接链表 |
|---|---:|---:|---:|---:|
| 逐条插入建图 ms | 0.184 | 12.000 | 0.077 | 0.378 |
| 全图带权遍历 ms | 0.068 | 0.068 | 1.588 | 0.060 |
| 全部求度 ms | 0.0026 | 0.0026 | 1.806 | 0.0025 |
| 理论内存 KB | **112.5** | 112.5 | 20037.5 | 187.5 |

解读：哈希索引使数组建图比旧版约1ms再快约6倍；紧凑Arc使内存由162.5降到112.5KB（-31%）；带权遍历因多一次边表索引间接访问略慢于旧版约0.06ms，但仍显著快于矩阵，与链表接近。verify五行全部OK（度数和=2m、三种表示权值和一致）。

**微基准（bench_micro，预热后3次中位数）**

- n=1000,m=999基础图，200000次已有边纯改权并穿插迭代器读取：约**1.9ms/轮，9.4ns/次，更新期间重建次数0**。
- 基础999边后交替执行800次“插入新边→立即读degree”：Lazy 2.2ms/800次重建；Eager 2.2ms/800次重建；Adaptive 2.3ms/800次重建且最终策略自动变为Eager。结论：交替拓扑读写无法靠延迟重建减少重建次数，Adaptive只消除“读时突然重建”的延迟不可预测；纯改权已完全避免重建。

**物流算法（app/main与tests）**

- TSP small n=6：DP=Brute=多起点启发式=25.521；medium n=11：DP=启发式=342.330；large n=16：DP=启发式=381.402，DP约12ms，多起点启发式约2.2ms；启发式解通过2-opt与Or-opt局部最优断言。样例上恰命中同一最优值不构成一般最优保证。
- CVRP n=10,K=3,Q=50：精确435.679（约0.20ms，EXACT_OPTIMAL）；多起点启发式435.679（约0.7ms，HEURISTIC_FEASIBLE，7/10起点可行，ILS 0/32改进，对精确gap=0%）。
- CVRP n=31,K=4,Q=100：最终启发式**787.094**（约16ms，7/10起点可行，ILS在32轮中有1轮严格改进；四车装载94/99/89/100，总需求382），较上一版792.555再降5.461（约0.69%），较最初纯节约法798.186累计降低11.092（约1.39%）；启发式下界405.033，gapToLB≈94.33%（界较松，仅作质量指标）。
- 小规模CVRP精确性：除已知算例外，8组m=5/6随机实例与测试内独立暴力oracle（枚举K^m分配+各组全排列）逐个一致；最大规模护卫测试已提升到m=16,K=4约109ms。
- 启发式边界测试：一个实例λ=1经典节约法失败但多起点成功；另一个更难的实例10个起点全部`HeuristicFailed`而精确解43.8866存在，状态明确不冒充不可行。

## 官方头文件最小修补与本项目新增

1. GCC兼容/官方缺陷：静态成员`template<>`与初值、`this->`依赖名、`vertexIterator<T>`笔误、`#endif;`修正、`connected()` reach清零与空图守卫、`minHeap.h`补`<iterator>`、重复`template`行、未用参数`(void)theVertex`。
2. 本项目新增（非官方修补）：`graph::cycle()`（规定方法迭代委托）、`cycleIterative()`、`cycleRecursive()`、`rCycle()`；`arrayWGraph.h`整体自研；`logistics.h`全部自研。

## 进度与后续文档

| 项 | 状态 |
|---|---|
| 图结构、哈希索引、紧凑Arc、shared State、自适应策略 | ✅ 代码+测试59/64项 |
| 判环迭代化、递归对照、深链/随机对拍 | ✅ 代码+测试16/310项 |
| TSP精确/多起点NN＋最便宜插入+2opt+Or-opt(1..5)、parent压缩 | ✅ 测试含局部最优与对拍 |
| CVRP精确集划分DP/MST+度数下界/暴力oracle/规模护卫 | ✅ 测试通过 |
| CVRP多起点节约/插入+VND+ILS、O(1)增量delta、精确上限m=16 | ✅ n31改进至787.094，状态语义完整 |
| 微基准与三表示基准 | ✅ 零警告运行核验 |
| 报告Word第六版（仓库唯一版本） | ✅ `docs/数据结构与算法讨论课报告_第六版.docx`：取代初稿、修订初稿、第一版、第二版；复杂度分析由独立1.5节缩减为1.4.6小节并再次精炼为1348字符，5段文字浓缩教材式计数与参数化上界，保留表5复杂度总览；1.3.5物流算法设计扩写一段与自研图结构及精确/启发式分工的衔接；13条GB/T 7714风格参考文献全部被正文引用、按首次出现编号；封面/摘要/目录无页码，目录中摘要、目录不带页码且已删除复杂度小节条目；封面与摘要仅这两部分回退到上一状态；正文从第1页起；20页、Word统计9155字 |
| 讨论课汇报PPT | ✅ `docs/物流配送路径优化系统-讨论课汇报PPT.pptx`：20页“8分钟直接汇报版”、16:9、深蓝主题；覆盖六项要求、关键代码与复杂度、实测、649项测试、分工总结；逐页有备注，建议合计7分36秒（31页深化版备份备查） |
| 文字讲稿/旧Word手册同步 | ⏳ 新PPT已配演讲者备注；旧Markdown讲稿与旧Word手册仍是旧版 |

## 来源

- 官方程序包：https://www.cise.ufl.edu/~sahni/dsaac/public/codes/progs.zip （Sahni教材第2版，仅限本课程教学使用）。
- 邻接数组图类、物流算法及全部优化为本项目自研。
