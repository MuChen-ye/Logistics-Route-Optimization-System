# dsa-logistics-graph

《数据结构与算法》讨论课项目：邻接数组实现的加权无向图（`arrayWGraph<T>`，含**懒重建**）+ 判环 `cycle()` / `cycleIterative()` + 物流配送路径优化（Held-Karp TSP / 小规模 CVRP / Clarke-Wright 节约法）。

## 目录

```
src/
  arrayWGraph.h          # 邻接数组加权无向图（懒重建 dirty flag、rebuildsDone、flush）
  logistics.h            # 坐标建图、Held-Karp TSP、NN+2opt、精确 CVRP、Clarke-Wright 启发式
  sahni/                 # 教材官方头文件 27 个（GCC 兼容修补；graph.h 另加 cycle()/cycleIterative()）
tests/
  test_arrayWGraph.cpp   # 58 项：基础接口与迭代器
  test_lazy.cpp          # 27 项：懒重建语义、重建次数、flush、批量建图
  test_cycle.cpp         # 16 项：递归 cycle() 判环
  test_cycle_iter.cpp    # 208 项：迭代 cycleIterative()、随机三方对拍、n=5000 长链
  test_logistics.cpp     # 116 项：TSP 对拍、CVRP 精确/不可行/退化、节约法、n=31 大算例
bench/
  bench_compare.cpp      # 三表示对比（含数组懒重建 vs 即时重建）
app/
  main.cpp               # 物流配送演示（TSP small/medium/large、VRP 10 点、VRP 31 点）
docs/
  A_报告章节.md           # A 报告章节草稿（已更新懒重建与数据）
  A_PPT与讲稿.md          # A 的 3 张 PPT + 约 610 字 / 180 秒讲稿
  B_cycle实现与证明.md    # 判环算法（递归+迭代）、双向证明、复杂度
  D_应用章节.md           # 应用章节草稿（含节约法）
  benchmark_results.csv  # 三表示对比原始数据
  benchmark_results.md   # 对比实验整理（表 + 结论）
  app_results.txt        # 物流演示输出
build/                   # 编译产物（不入库）
```

## 编译与运行

```bash
GXX="C:/Program Files (x86)/Dev-Cpp/MinGW64/bin/g++.exe"

$GXX -std=c++11 -Wall -Wextra -I src -I src/sahni tests/test_arrayWGraph.cpp -o build/test_arrayWGraph.exe && ./build/test_arrayWGraph.exe   # checks: 58, failures: 0
$GXX -std=c++11 -Wall -Wextra -I src -I src/sahni tests/test_lazy.cpp       -o build/test_lazy.exe        && ./build/test_lazy.exe        # lazy checks: 27, failures: 0
$GXX -std=c++11 -Wall -Wextra -I src -I src/sahni tests/test_cycle.cpp      -o build/test_cycle.exe       && ./build/test_cycle.exe       # cycle checks: 16, failures: 0
$GXX -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni tests/test_cycle_iter.cpp -o build/test_cycle_iter.exe && ./build/test_cycle_iter.exe # cycleIterative checks: 208, failures: 0
$GXX -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni tests/test_logistics.cpp -o build/test_logistics.exe && ./build/test_logistics.exe # logistics checks: 116, failures: 0

$GXX -std=c++11 -O2 -I src -I src/sahni bench/bench_compare.cpp -o build/bench_compare.exe
./build/bench_compare.exe > docs/benchmark_results.csv 2> build/bench_verify.txt

$GXX -std=c++11 -O2 -I src -I src/sahni app/main.cpp -o build/logistics_demo.exe
./build/logistics_demo.exe > docs/app_results.txt
```

合计单元测试断言：**425 项全部通过**（58 + 27 + 16 + 208 + 116）。

## 接口与约定（与官方 graph.h 对齐）

- 顶点编号 1..n；`iterator(v)` 返回 `vertexIterator<T>*`，`next()` / `next(T&)` 到末尾返回 0，调用方 `delete`。
- `directed() == false`，`weighted() == true`；`degree == inDegree == outDegree == count[v]`。
- `insertEdge(edge<T>*)`：非法顶点/自环抛 `illegalParameterValue`；已存在则只改权值（`e` 不变）；新边 `e++`。**只置 dirty=true，不立即重建**。
- `eraseEdge(i,j)`：越界或不存在静默返回；存在则 `e--` 并置 dirty。
- `existsEdge`：越界返回 false；先 `ensureBuilt()` 再 O(deg i) 扫描。
- `flush()` 强制重建；`rebuildsDone()` 返回实际重建次数；`buildFromEdges(cnt,u,v,w)` 一次性设置边表（含线性查重，最坏 O(cnt²)），首次查询时重建一次；`clear()` 置空并标记 dirty。
- `graph<T>::cycle()`：递归 DFS（visited + parent）判环，O(n+e) 时间、O(n) 额外空间。
- `graph<T>::cycleIterative()`：同一判定的显式帧栈迭代版，不依赖递归深度（n=5000 长链已验证）。
- 基类自带 `connected()` / `labelComponents()` / `dfs()` / `bfs()` / `topologicalOrder()` / `kruskal()` / `bellmanFord()` 等可直接用（`graph.h::connected()` 的未清零 bug 已修）。

## 物流应用函数（`src/logistics.h`）

- `buildGraphFromPoints(g, pts)`：n 个坐标 → n(n-1)/2 条边的完全加权无向图
- `solveTSP(g)`：Held-Karp DP，O(m²2^m)，m=n-1 ≤ 18；`solveTSPBrute` 暴力对拍；`solveTSPNN2Opt` 最近邻 + 2-opt
- `solveVRP(g, demand, K, Q)`：精确（子集 DP + 分配枚举，m ≤ 14）
- `solveVRPSavings(g, demand, K, Q)`：Clarke-Wright 节约法启发式（可到 30+ 客户）

## 关键实测数据（n=1600, m=3200, m=2n）

| 指标 | 数组(懒) | 数组(即时) | 矩阵 | 链表 |
|---|---:|---:|---:|---:|
| 逐条建图 ms | 1.63 | 46.91 | 0.37 | 0.73 |
| 全图遍历 ms | 0.098 | 0.098 | 2.77 | 0.116 |
| 全部求度 ms | 0.0017 | 0.0017 | 2.99 | 0.0015 |
| 内存 KB | 162.5 | 162.5 | 20037.5 | 187.5 |

TSP：n=6/11/16 的 DP 最优值 25.521 / 342.330 / 381.402，耗时 0.013 / 0.470 / 23.642 ms；NN+2opt 同值，0.006 / 0.007 / 0.011 ms。
CVRP：n=10,K=3,Q=50 精确 435.679（0.280ms）、节约法 435.679（0.008ms）；n=31,K=4,Q=100 节约法 798.186（0.092ms，四车装载 100/92/94/96）。

## 官方头文件的最小修补（GCC 兼容 + 官方 bug）

1. `graph.h` 等模板类末尾静态成员定义补 `template<>` 并加初值。
2. `graph.h::connected()` 的 `reach = new int[n+1]` 未清零（注释误称默认 0），补清零 + `delete[]`。
3. `unionFindNode.h` 末尾 `#endif;` 改为 `#endif`。
4. `adjacencyWDigraph.h` 静态成员补 `template<>` 并加初值；删多余重复的 `template <class T>` 行。
5. `adjacencyWGraph.h`、`linkedWGraph.h`、`graphChain.h`：模板基类成员访问补 `this->`。
6. `linkedWDigraph.h` 内嵌迭代器基类 `vertexIterator<int>` → `vertexIterator<T>`。
7. `minHeap.h` 的 `ostream_iterator` 缺 `<iterator>`，由 `arrayWGraph.h` 提前包含。

另在 `graph.h` 新增项目功能 `cycle()` / `cycleIterative()`（不属于修补）。

## 进度一览

| 角色 | 内容 | 状态 |
|---|---|---|
| A | `arrayWGraph<T>`（含懒重建）、单测 58+27 项、三表示对比、报告章节、PPT+讲稿 | ✅ |
| B | `graph::cycle()` 递归+迭代两版、单测 16+208 项 | ✅ |
| C | 正确性证明 + 复杂度分析 | 草稿见 `docs/B_cycle实现与证明.md`（待定稿） |
| D | 物流 TSP/CVRP/节约法应用 + 测试 116 项 + 演示结果 | ✅（草稿 `docs/D_应用章节.md`） |
| E | 报告统稿、PPT、两段视频 | 报告初稿已生成到桌面（`数据结构与算法讨论课报告_初稿.docx`）；PPT/视频待做 |

## 来源

- 官方程序包：https://www.cise.ufl.edu/~sahni/dsaac/public/codes/progs.zip （Sahni 教材第 2 版，仅限本课程教学使用）
- 邻接数组 4 个类官方包内没有，`arrayWGraph.h` 为项目自实现。
