# dsa-logistics-graph

《数据结构与算法》讨论课项目：邻接数组实现的加权无向图（`arrayWGraph<T>`）+ 判环 `cycle()` + 物流配送路径优化（TSP / 小规模 CVRP）。

## 目录

```
src/
  arrayWGraph.h          # A：邻接数组加权无向图（12 个纯虚 + 迭代器 + rebuild）
  logistics.h            # D：建图（坐标→距离）、Held-Karp TSP、NN+2opt、小规模 CVRP
  sahni/                 # 教材官方头文件 27 个（含 GCC 兼容修补；graph.h 另加 cycle()）
tests/
  test_arrayWGraph.cpp   # A：arrayWGraph 单元测试（58 项）
  test_cycle.cpp         # B：cycle() 单元测试（16 项）
  test_logistics.cpp     # D：TSP/VRP 测试（53 项，含 DP vs 暴力对拍）
bench/
  bench_compare.cpp      # A：三表示对比（array / matrix / linked）
app/
  main.cpp               # D：物流配送演示（small / medium / large / VRP）
docs/
  A_报告章节.md           # A 报告章节草稿
  A_PPT与讲稿.md          # A：3 张 PPT + 约 610 字 / 180 秒讲稿
  B_cycle实现与证明.md    # B/C：cycle() 实现、双向证明、复杂度
  D_应用章节.md           # D：应用章节草稿
  benchmark_results.csv  # 三表示对比原始数据
  benchmark_results.md   # 对比实验整理（表 + 结论）
  app_results.txt        # 物流演示输出
build/                   # 编译产物（不入库）
```

## 编译与运行

```bash
GXX="C:/Program Files (x86)/Dev-Cpp/MinGW64/bin/g++.exe"

# 单元测试
$GXX -std=c++11 -Wall -Wextra -I src -I src/sahni tests/test_arrayWGraph.cpp -o build/test_arrayWGraph.exe
./build/test_arrayWGraph.exe        # checks: 58, failures: 0
$GXX -std=c++11 -Wall -Wextra -I src -I src/sahni tests/test_cycle.cpp -o build/test_cycle.exe
./build/test_cycle.exe              # cycle checks: 16, failures: 0
$GXX -std=c++11 -O2 -I src -I src/sahni tests/test_logistics.cpp -o build/test_logistics.exe
./build/test_logistics.exe          # logistics checks: 53, failures: 0

# 三表示对比实验
$GXX -std=c++11 -O2 -I src -I src/sahni bench/bench_compare.cpp -o build/bench_compare.exe
./build/bench_compare.exe > docs/benchmark_results.csv

# 物流配送演示
$GXX -std=c++11 -O2 -I src -I src/sahni app/main.cpp -o build/logistics_demo.exe
./build/logistics_demo.exe > docs/app_results.txt
```

## 接口与约定（与官方 graph.h 对齐）

- 顶点编号 1..n；`iterator(v)` 返回 `vertexIterator<T>*`，`next()` / `next(T&)` 到末尾返回 0，调用方 `delete`。
- `directed() == false`，`weighted() == true`；`degree == inDegree == outDegree == count[v]`。
- `insertEdge(edge<T>*)`：非法顶点/自环抛 `illegalParameterValue`；已存在则只改权值（`e` 不变）；新边 `e++`。
- `eraseEdge(i,j)`：越界或不存在静默返回；存在则 `e--`。
- `existsEdge`：越界返回 false。
- `output(ostream&)`：每行 `Vertex v =  to(w)  to(w) ...`；配 `operator<<`。
- 无向图每条边在 `arcs[]` 存两个邻接项，`arcs` 长度 `2e`，`start[1..n]` / `count[1..n]` 定位；`insertEdge` / `eraseEdge` 每次 `rebuild()`，O(n+e)。
- 额外辅助（非虚）：`clear()`、`buildFromEdges(cnt, u, v, w)` 一次性建图。
- `graph<T>::cycle()`（项目新增公有方法，非虚）：无向图 DFS（visited + parent）判环，O(n+e) 时间、O(n) 额外空间；有向图调用抛 `undefinedMethod`。
- 基类 `graph.h` 自带的 `connected()` / `labelComponents()` / `dfs()` / `bfs()` / `topologicalOrder()` / `kruskal()` / `bellmanFord()` 等可直接用。

## 官方头文件的最小修补（GCC 兼容 + 官方 bug）

1. `graph.h` 末尾静态成员定义补 `template<>` 并加初值（GCC 要求显式特化定义）。
2. `graph.h::connected()` 原来 `new int[n+1]` 后未清零（注释说 default 0，实际不是），补清零 + `delete[]`，否则结果随机错误。
3. `unionFindNode.h` 末尾 `#endif;` 改为 `#endif`。
4. `adjacencyWDigraph.h` 末尾静态成员同样补 `template<>` 并加初值；删掉 `allPairs` 前多余的重复 `template <class T>`。
5. `adjacencyWGraph.h`、`linkedWGraph.h`、`graphChain.h`：模板派生类访问基类成员补 `this->`。
6. `linkedWDigraph.h` 内嵌迭代器基类错写为 `vertexIterator<int>`，改为 `vertexIterator<T>`。
7. `minHeap.h` 使用 `ostream_iterator` 缺 `<iterator>`；由 `arrayWGraph.h` 提前 `#include <iterator>` 解决。
8. `graph.h` 新增公有 `bool cycle()` 与 protected `bool rCycle(...)`（项目功能，不属于修补）。

## 进度一览

| 角色 | 内容 | 状态 |
|---|---|---|
| A | `arrayWGraph<T>`、单测 58 项、三表示对比实验、报告章节、PPT+讲稿 | ✅ |
| B | `graph::cycle()` 判环 + 单测 16 项 | ✅（代码在 `graph.h`，测试 `test_cycle.cpp`） |
| C | 正确性证明 + 复杂度分析 | 草稿见 `docs/B_cycle实现与证明.md`（待 C 定稿） |
| D | 物流 TSP / CVRP 应用 + 测试 53 项 + 演示结果 | ✅（草稿报告 `docs/D_应用章节.md`，待 D 定稿） |
| E | 报告统稿、PPT、两段视频 | ⬜ 待做 |

## 交付说明

- 最终组级交付：代码 + 报告（≥3000 字）+ PPT + 视频①讨论过程 + 视频②汇报（总长 ≤15 分钟，每人 ≤200 秒）。
- 代码目录：`src/`、`tests/`、`bench/`、`app/`；文档与数据：`docs/`。

## 来源

- 官方程序包：https://www.cise.ufl.edu/~sahni/dsaac/public/codes/progs.zip （Sahni 教材第 2 版，仅限本课程教学使用）
- 邻接数组 4 个类官方包内没有，`arrayWGraph.h` 为项目自实现。
