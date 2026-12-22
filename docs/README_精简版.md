# dsa-logistics-graph · README精简版

> 《数据结构与算法》讨论课项目：用邻接数组实现加权无向图 `arrayWGraph<T>`，完成判环 `cycle()` 与证明，并应用于物流配送 TSP / CVRP。

## 做了什么

- **图结构**：继承 `graph<T>` 并实现其 12 个纯虚接口；边表 `edges` 每边只存一份权值，扁平 `arcs` 每项仅存 `{to, edgeIndex}`，`start/count` 定位连续邻接段。
- **性能优化**：`unordered_map` 哈希边索引使查重、判边、删边定位平均 O(1)；`Arc` 不复制权值；纯改权零重建。
- **重建策略**：`Lazy`（默认，读时重建）、`Eager`（写后立即重建）、`Adaptive`（检测读写交替，两次后自动转 Eager）。
- **安全机制**：`shared_ptr<State>` 实现拷贝隔离与迭代器快照延寿；拓扑修改递增 `version`，旧迭代器再访问抛 `std::logic_error`；批量构建与赋值提供强异常安全。
- **判环**：规定 `graph::cycle()` 委托显式帧栈 `cycleIterative()`，递归版仅教学对照；时间 O(n+e)、额外空间 O(n)，n=100000 长链不爆栈。
- **TSP**：Held-Karp 精确 DP（m≤18，O(m²2^m)）；多起点最近邻/最便宜插入 + 2-opt/Or-opt 启发式。
- **CVRP**：先对客户子集做 Held-Karp，再以最低位客户 `anchor` 做无标号集合划分 DP（m≤16，O(m²2^m+K·3^m)）；启发式为 7 组 λ 节约法 + 3 种最便宜插入 → VND → 32 轮 ILS。

## 目录速览

| 路径 | 内容 |
|---|---|
| `src/arrayWGraph.h` | 自研邻接数组加权无向图：State/Arc、哈希、重建策略、迭代器、批量建图 |
| `src/logistics.h` | 坐标构图、TSP 精确/启发式、CVRP 精确/启发式、状态与下界 |
| `src/sahni/` | 教材官方 27 个头文件；仅做兼容/缺陷修补，`graph.h` 新增判环 |
| `app/main.cpp` | 固定演示：TSP n=6/11/16；CVRP n=10 精确/启发式对比、n=31 启发式 |
| `tests/` | 五套自动测试，共 **649 项全部通过** |
| `bench/` | 三表示对比、纯改权与重建策略微基准 |
| `docs/` | Word 报告、28页汇报PPT、项目大纲、项目文件讲解、最终结果数据 |
| `build/` | 本地编译产物，不入库 |

## 快速编译运行

环境：C++11，MSYS2 UCRT64 g++ 15.2；`-Wall -Wextra` 零警告。以下在项目根目录执行：

```bash
mkdir -p build
GXX="${GXX:-g++}"   # 本机可用 /c/msys64/ucrt64/bin/g++.exe
INC="-I src -I src/sahni"; FLAGS="-std=c++11 -O2 -Wall -Wextra"

# 演示
"$GXX" $FLAGS $INC app/main.cpp -o build/logistics_demo.exe && ./build/logistics_demo.exe

# 五套测试
for t in arrayWGraph lazy cycle cycle_iter logistics; do
    "$GXX" $FLAGS $INC "tests/test_$t.cpp" -o "build/test_$t.exe" && "./build/test_$t.exe" || exit 1
done

# 基准
"$GXX" $FLAGS $INC bench/bench_compare.cpp -o build/bench_compare.exe && ./build/bench_compare.exe > build/last_bench.csv
"$GXX" $FLAGS $INC bench/bench_micro.cpp -o build/bench_micro.exe && ./build/bench_micro.exe
```

## 关键结果

- **自动测试**：59 + 64 + 16 + 310 + 200 = **649 项全部通过**。
- **三表示对比**（n=1600，m=3200；耗时 ms，内存 KB）：

| 指标 | 数组 Lazy | 数组 Eager | 邻接矩阵 | 邻接链表 |
|---|---:|---:|---:|---:|
| 逐条建图 | **0.184** | 12.000 | 0.077 | 0.378 |
| 全图带权遍历 | 0.068 | 0.068 | 1.588 | 0.060 |
| 全部求度 | 0.0026 | 0.0026 | 1.806 | 0.0025 |
| 理论内存 | **112.5** | 112.5 | 20037.5 | 187.5 |

- **微基准**：已有边纯改权约 **9.4 ns/次、重建 0 次**；交替 800 次拓扑写，Lazy/Eager/Adaptive 均重建 800 次、约 2.2～2.3 ms，Adaptive 最终自动转 Eager。
- **TSP**：n=6 → 25.521（DP、暴力、启发式一致）；n=11 → 342.330；n=16 → 381.402（DP 约 11.96 ms，启发式约 2.09 ms）。
- **CVRP n=10，K=3，Q=50**：精确最优 **435.679**（约 0.206 ms）；三车路线 `1→10→2→9→6→1`、`1→8→3→4→1`、`1→7→5→1`，装载 46/49/34。启发式也命中 435.679（约 0.739 ms，gap 0%）。
- **CVRP n=31，K=4，Q=100**：最终启发式 **787.094**（约 16.2 ms），四车装载 94/99/89/100；较早期纯节约法 798.186 累计降低 11.092（约 1.39%）。

## 使用约定与边界

- 顶点编号 `1..n`，0 为迭代器结束哨兵；自环、越界抛异常；删除不存在的边静默返回。
- `arrayWGraph<T> g(n)` 默认 Lazy；`g(n,false)` 为 Eager；也可显式传 `RebuildPolicy::Adaptive`。
- `insertEdge(v1,v2,w)` 为零堆分配便捷重载；官方 `insertEdge(edge<T>*)` 只读、不接管所有权。
- 迭代器仍按教材约定由调用方 `delete`；纯改权后活迭代器可立即读到新权值。
- **结果状态**：`EXACT_OPTIMAL` 精确最优；`INFEASIBLE` 精确搜索证明不可行；`HEURISTIC_FEASIBLE` 找到合法可行解但不保证最优；`HEURISTIC_FAILED` 仅表示构造/搜索未找到，不等于不可行。
- 启发式下界为 `max(度数弛豫, MST)`，合法但较松；基于它的 gap 不是精确最优 gap。
- 官方头文件仅做 GCC 兼容与缺陷最小修补，如模板特化、`this->` 依赖名、`connected()` 的 reach 清零与空图守卫等。

## 文档导航

- 核心源码：`src/arrayWGraph.h`、`src/logistics.h`、`src/sahni/graph.h`
- 最终演示输出：`docs/app_results.txt`
- 精简文件导读：`项目文件讲解_精简版.md`
- 一页方案速览：`项目大纲_精简版.md`
- 完整材料仍在仓库 `docs/`：第六版 Word（9155字、20页，1.3.5已小幅扩写，时间/空间复杂度分析进一步压缩为1.4.6小节且不列入目录，封面/摘要已单独回退上一状态，含13条规范引文）、20页8分钟直接汇报版PPT（逐页备注建议合计7分36秒）、完整README与项目文件讲解。
