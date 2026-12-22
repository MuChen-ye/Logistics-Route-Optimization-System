# dsa-logistics-graph

《数据结构与算法》讨论课项目：邻接数组实现的加权无向图 `arrayWGraph<T>`（**懒重建 + 增量权值刷新 + eager 策略 + 迭代器失效保护**）+ 判环 `cycle()`（**规定方法已改为显式帧栈迭代版**）/`cycleRecursive()`（教学对照）+ 物流配送路径优化（Held–Karp TSP / **集合划分DP精确CVRP** / **增强型 Clarke–Wright + 2-opt + relocate/swap**）。

## 目录

```
src/
  arrayWGraph.h          # 邻接数组加权无向图：边表 + 扁平邻接项 + start/count；
                         # dirty懒重建、纯改权就地刷新、eager/lazy策略、迭代器版本保护
  logistics.h            # 坐标建图、Held-Karp TSP、NN+2opt、精确CVRP（子集DP+划分数DP）、增强节约法
  sahni/                 # 教材官方头文件 27 个（GCC兼容修补；graph.h增加判环方法）
tests/
  test_arrayWGraph.cpp   # 59 项：基础接口、迭代器、异常、拷贝、继承算法
  test_lazy.cpp          # 45 项：懒重建、纯改权不重建、活迭代器读新权值、失效检测、eager策略、策略切换
  test_cycle.cpp         # 16 项：规定cycle()的边界、树/环/非连通图
  test_cycle_iter.cpp    # 310 项：规定cycle()/cycleIterative()/cycleRecursive()随机对拍并查集、n=100000长链
  test_logistics.cpp     # 162 项：TSP对拍、精确CVRP、状态语义、局部最优性、m=14规模护卫、n=31质量回归
bench/
  bench_compare.cpp      # 三表示对比：数组懒/即时重建、矩阵、链表
app/
  main.cpp               # 物流演示（TSP small/medium/large、VRP 10点、VRP 31点）
docs/
  A_报告章节.md           # A的报告章节草稿（部分数值为优化前记录）
  A_PPT与讲稿.md          # A的3页PPT与180秒讲稿草稿
  B_cycle实现与证明.md    # 判环证明草稿（需按cycle/cycleRecursive新分工同步）
  D_应用章节.md           # 应用章节草稿（部分算法与数值为优化前版本）
  benchmark_results.csv / benchmark_results.md / app_results.txt
build/                   # 编译产物（不入库）
```

合计自动测试断言：**592 项全部通过**（59 + 45 + 16 + 310 + 162）。`docs/` 下的Markdown与报告初稿保留为优化前草稿，定稿时须与本文及实际源码同步。

## 编译与运行（当前机器已实测）

编译器：MSYS2 UCRT64 `g++ 15.2.0`，标准 `-std=c++11`，开启 `-Wall -Wextra` 全部零警告。**先创建 build 目录**；在项目根目录用相对输出路径，避免 g++/ld 对中文绝对 `-o` 路径的编码问题。

```bash
cd "/e/DeepSeek本地/Logistics-Route-Optimization-System"
mkdir -p build
GXX="${GXX:-g++}"          # 本机即 /c/msys64/ucrt64/bin/g++.exe

"$GXX" -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni app/main.cpp -o build/logistics_demo.exe
for t in arrayWGraph lazy cycle cycle_iter logistics; do
    "$GXX" -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni "tests/test_$t.cpp" -o "build/test_$t.exe"
done
"$GXX" -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni bench/bench_compare.cpp -o build/bench_compare.exe

./build/logistics_demo.exe
for t in arrayWGraph lazy cycle cycle_iter logistics; do ./build/test_$t.exe; done
./build/bench_compare.exe > build/my_benchmark.csv 2> build/my_benchmark_verify.txt
```

预期测试汇总行：

```text
checks: 59, failures: 0
lazy checks: 45, failures: 0
cycle checks: 16, failures: 0
cycle extended checks: 310, failures: 0
logistics checks: 162, failures: 0
```

## arrayWGraph<T> 接口与本次优化

- 顶点编号 1..n；`iterator(v)` 返回 `vertexIterator<T>*`，`next()` / `next(T&)` 末尾返回0，调用方 `delete`。
- `directed()==false`，`weighted()==true`；`degree==inDegree==outDegree==count[v]`。
- `insertEdge(edge<T>*)` 为官方虚接口：**图只读取参数，不接管指针所有权**。使用 `new weightedEdge` 的调用者须自行释放。项目代码统一改用零堆分配的便捷重载 `insertEdge(v1,v2,w)` 或栈对象 `weightedEdge<T> e(...); g.insertEdge(&e);`。
- **拓扑修改**（新增边/删除存在的边/clear/buildFromEdges）：逻辑边数 e 正确更新，置 `dirty=true`，递增 `structureVersion`；默认懒策略在首次读取时重建一次，`setLazyRebuild(false)` 时立即 `rebuild()`。
- **纯改权**（对已有边再次 insert）：`edges[idx].weight=w`；若缓存干净，同步就地刷新 `arcs` 中对应的两条 Arc 权值，`O(deg(u)+deg(v))`，**不重建、不置脏、不使现有迭代器失效**。若当前已脏，只更新边表，下一次重建读取最终权值。
- **迭代器保护**：`myIterator` 持有图引用与 `structureVersion`。拓扑改变后继续调用旧迭代器会抛 `std::logic_error("arrayWGraph iterator invalidated by a topology change")`，不会静默读取已释放/旧快照。迭代器生命周期仍不得长于图对象本身。
- 构造 `arrayWGraph<T> g(n);` 默认懒重建；`arrayWGraph<T> g(n,false);` 为 eager 模式。`setLazyRebuild(bool)` 可运行时切换：关闭 eager 会先 flush 待处理修改；`lazyRebuildEnabled()` 查询当前策略。
- `flush()` 强制重建；`rebuildsDone()` 返回实际重建次数；`buildFromEdges(cnt,u,v,w)` 一次批量写边表（线性查重，最坏 O(cnt²)）；`clear()` 清空并遵守当前重建策略。
- 三表示基准（n=1600,m=3200典型实测）：懒数组逐条建图约1.08ms、即时重建约17.4ms、矩阵约0.09ms、链表约0.33ms；全图遍历数组约0.060ms、链表0.059ms、矩阵1.44ms；求度数组/链表约0.0025ms、矩阵约1.85ms；理论内存约162.5KB / 187.5KB / 20037.5KB。结论与旧版一致；绝对时间随机器负载波动。
- **边界**：拓扑插入/删除与读取严格交替时，懒模式每次读仍要 O(n+e) 重建（总量与eager相当，只是延迟到读时）；需要对每次写后延迟可预测，用eager模式或在批处理末尾调用flush/buildFromEdges。纯改权已不再有此问题。`findEdge` 线性 O(e)；这是保留简单边表的代价。

## 判环：规定方法 cycle() 现为迭代版

- **`graph<T>::cycle()`（课程规定公有方法）**：现在直接调用显式帧栈迭代版 `cycleIterative()`，不再递归，因此极长链不会栈溢出。时间 O(n+e)，额外空间 O(n)。
- `cycleIterative()`：用 `visited[]` 与 `(顶点,父结点,迭代器)` 帧栈，逐邻接项扫描；非连通图外循环覆盖全部顶点；有向图抛 `undefinedMethod`。
- `cycleRecursive()`：原递归版保留为教学对照/证明辅助（内部 `rCycle`），逻辑与迭代版一致，但最坏递归深度 O(n)，不应作为深链求解入口。
- 测试：16项基础用例 + 310项扩展用例；随机图与并查集对拍，三种入口结果一致；**规定方法 `cycle()` 与 `cycleIterative()` 在 n=100000 的长链上实测通过**（先无环返回false，再加闭合边返回true）。

## VRPResult 状态与精确/启发式 CVRP

```cpp
enum class VRPStatus {
    ExactOptimal,       // solveVRP 已证明最优
    Infeasible,         // 已证明不可行：总需求>K*Q、单车需求>Q、或精确划分搜索无解
    HeuristicFeasible,  // 启发式找到合法解；不保证最优
    HeuristicFailed     // 启发式未能找到<=K辆的可行方案；绝不等于证明实例不可行
};
```

`VRPResult` 提供 `status`、`note`、`hasSolution()`、`isExact()`；`totalCost` 仅在有解时有限。

### solveVRP：精确小规模CVRP（m≤14，K≥1，容量Q，实数需求非负）

1. **子集路径费用**：对客户掩码做一次 Held–Karp DP，`routeCost[S]` 为仓库出发恰好访问S回到仓库的最短回路费用；只保留总需求≤Q的S，其余为∞。
2. **集合划分DP（不再枚举K^m标号分配）**：车辆同型，路线无标号。令 `anchor` 为 mask 中最低编号客户位，枚举包含 anchor 的组 `sub`，`best[k][mask]=min(routeCost[sub]+best[k-1][mask\sub])`。每个无序划分恰好计算一次，无 K! 对称重复；取 `min_{1≤k≤min(K,m)} best[k][全集]`，回溯得到各组并重建具体顺序。空余车辆允许。
3. 复杂度：时间 `O(m²2^m + K·3^m)`，空间 `O((K+m)2^m)`；m=14时最坏实测约15ms（旧标号枚举同算例约1320ms，约86倍加速），结果同最优值381.028。m>14仍拒绝，保证边界可控。

### solveVRPSavings：增强型并行Clarke–Wright局部搜索启发式

1. 初始每客户单独成线；计算所有正节约 `s(i,j)=d(1,i)+d(1,j)-d(i,j)` 降序排序（同值按i,j定序）。
2. 按序合并不同路线端点，容量不超；**不再在路线数首次降到K时停止**，而是继续合入所有正节约（更少车辆仍合法且正节约降低总路程），直到没有可合并。
3. 若全部正节约合并后路线数仍>K：返回 `HeuristicFailed`、∞、明确note。这**不是不可行证明**；若总需求>KQ或单车需求>Q则直接返回 `Infeasible`（这些是数学下界证书）。
4. 对每条非空路线做2-opt局部最优精修；再反复执行首次改进的跨路线单客户搬迁 relocate、跨路线客户交换 swap（均检查容量），直到2-opt、relocate、swap均无改进。
5. 结果标 `HeuristicFeasible`，不保证全局最优。测试含：容量允许时继续合并到少于K辆（3客户Q=12到2条路线费用8；Q=20继续合成1条路线费用6）；局部最优性断言；一个可行但启发式失败的实例（精确最优存在，启发式明确返回 `HeuristicFailed` 而非 `INFEASIBLE`）；n=31大算例总费用由旧798.186改进为797.048，仍为4辆装载100/92/94/96。

## 物流应用函数（src/logistics.h）

- 所有TSP/VRP求解器入口通过`requireComplete`验证完全图前提；手造缺边图会抛`illegalParameterValue`，不会让∞进入DP或让最近邻选中−1。
- `buildGraphFromPoints(g, pts)`：n 个坐标 → n(n-1)/2 条边的完全加权无向图（一次 buildFromEdges）。
- `weightMatrix(g)`：经图迭代器读出稠密权阵（缺边INF），O(n²)。
- `solveTSP(g)`：Held–Karp DP，O(m²2^m)，m=n−1≤18；`solveTSPBrute` 小规模对拍；`solveTSPNN2Opt` 最近邻+2-opt。
- `solveVRP(g,demand,K,Q)`：精确集合划分DP，m≤14。
- `solveVRPSavings(g,demand,K,Q)`：增强节约法+2-opt+relocate/swap，可到30+客户。

当前机器演示费用：TSP n=6/11/16 的 DP 最优值 25.521 / 342.330 / 381.402（耗时约0.006 / 0.25 / 12.3ms，NN+2opt费用相同且更快）；CVRP n=10,K=3,Q=50 精确435.679（约0.22ms，EXACT_OPTIMAL），增强节约法435.679（约0.015ms，HEURISTIC_FEASIBLE，gap=0%）；n=31,K=4,Q=100 增强节约法797.048（约0.05ms，四车装载100/92/94/96）。

## 官方头文件的最小修补

1. `graph.h` 等模板类末尾静态成员定义补 `template<>` 并加初值；模板基类成员访问补 `this->`；`linkedWDigraph.h` 内嵌迭代器基类 `vertexIterator<int>` → `vertexIterator<T>`；`unionFindNode.h` 多余 `#endif;` 修正。
2. `graph.h::connected()` 的 `reach = new int[n+1]` 未清零，补清零并释放。
3. `minHeap.h` 缺 `<iterator>`，由 `arrayWGraph.h` 提前包含；`adjacencyWDigraph.h` 多余 `template <class T>` 删除；两处 `degree` 未用参数补 `(void)theVertex` 以通过 `-Wall -Wextra`。
4. 项目新增功能（不属于修补）：`graph::cycle()`（规定方法，迭代委托）、`cycleIterative()`、`cycleRecursive()`、`rCycle()`。

## 进度与后续

| 项目 | 状态 |
|---|---|
| arrayWGraph + 懒重建/权值就地刷新/eager/迭代器保护 | ✅ 已实现并测试（59+45项） |
| 判环规定方法迭代化、递归对照、证明/复杂度 | ✅ 代码与测试310+16项；docs/B文字需同步新命名 |
| TSP精确/暴力/NN+2opt | ✅ 162项物流测试含TSP |
| 精确CVRP集合划分DP、增强节约法、状态语义 | ✅ 已实现、测试并实测 |
| README、源码注释、真实输出数据 | ✅ 本文已同步；docs中的Markdown草稿/报告初稿/此前Word手册仍为优化前版本，需按新版本重生成 |
| 汇报PPT/讲稿/视频 | ⏳ 未完成（需先统一最终代码、报告口径） |

## 来源

- 官方程序包：https://www.cise.ufl.edu/~sahni/dsaac/public/codes/progs.zip （Sahni 教材第 2 版，仅限本课程教学使用）。
- 邻接数组图类官方包内没有，`src/arrayWGraph.h` 为本项目自实现；物流算法与本次优化均为项目自研。
