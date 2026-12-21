# dsa-logistics-graph

《数据结构与算法》讨论课项目：邻接数组实现的加权无向图（`arrayWGraph<T>`）+ 判环 + 物流配送路径优化（TSP / 小规模 VRP）。

## 目录

```
src/
  arrayWGraph.h          # A 的实现（新增代码）
  sahni/                 # 教材官方头文件（27 个，来源见下；含 GCC 兼容修补）
tests/
  test_arrayWGraph.cpp   # A 的单元测试（58 项检查）
bench/
  bench_compare.cpp      # A 的三表示对比实验（array / matrix / linked）
docs/
  A_报告章节.md           # A 负责的报告章节草稿
  A_PPT与讲稿.md          # A 的 3 张 PPT + 约 610 字 / 180 秒讲稿
  benchmark_results.csv  # 对比实验原始数据
  benchmark_results.md   # 对比实验整理（表 + 结论）
build/                   # 编译产物（不入库）
```

## 编译与运行

```bash
# 单元测试（Dev-C++ 自带 MinGW64 g++ 4.9.2）
"C:/Program Files (x86)/Dev-Cpp/MinGW64/bin/g++.exe" -std=c++11 -Wall -Wextra \
  -I src -I src/sahni tests/test_arrayWGraph.cpp -o build/test_arrayWGraph.exe
./build/test_arrayWGraph.exe        # checks: 58, failures: 0

# 三表示对比实验
"C:/Program Files (x86)/Dev-Cpp/MinGW64/bin/g++.exe" -std=c++11 -O2 \
  -I src -I src/sahni bench/bench_compare.cpp -o build/bench_compare.exe
./build/bench_compare.exe > docs/benchmark_results.csv
```

## 接口与约定（与官方 graph.h 对齐）

- 顶点编号 1..n；`iterator(v)` 返回 `vertexIterator<T>*`，`next()` / `next(T&)` 到末尾返回 0，调用方 `delete`。
- `directed() == false`，`weighted() == true`；`degree == inDegree == outDegree == count[v]`。
- `insertEdge(edge<T>*)`：非法顶点/自环抛 `illegalParameterValue`；已存在则只改权值（`e` 不变）；新边 `e++`。
- `eraseEdge(i,j)`：越界或不存在静默返回；存在则 `e--`。
- `existsEdge`：越界返回 false。
- `output(ostream&)`：每行 `Vertex v =  to(w)  to(w) ...`；配 `operator<<`。
- 无向图每条边在 `arcs[]` 存两个邻接项，`arcs` 长度 `2e`，`start[1..n]` / `count[1..n]` 定位；`insertEdge` / `eraseEdge` 每次 `rebuild()`，O(n+e)。
- 额外辅助（非虚）：`clear()`、`buildFromEdges(cnt, u, v, w)` 一次性建图（供 D 的物流算例使用）。
- 基类 `graph.h` 自带的 `connected()` / `labelComponents()` / `dfs()` / `bfs()` / `topologicalOrder()` / `kruskal()` / `bellmanFord()` 等可直接用。

## 官方头文件的最小修补（GCC 兼容 + 官方 bug，共 7 处）

1. `graph.h` 末尾静态成员定义补 `template<>` 并加初值（GCC 要求显式特化定义）。
2. `graph.h::connected()` 原来 `new int[n+1]` 后未清零（注释说 default 0，实际不是），补清零 + `delete[]`，否则结果随机错误。
3. `unionFindNode.h` 末尾 `#endif;` 改为 `#endif`。
4. `adjacencyWDigraph.h` 末尾静态成员同样补 `template<>` 并加初值；重写 `allPairs` 前多余的重复 `template <class T>` 删掉。
5. `adjacencyWGraph.h`、`linkedWGraph.h`、`graphChain.h`：模板派生类/派生类访问基类成员补 `this->`（`n/e/a/noEdge/aList/firstNode/listSize/checkVertex`）。
6. `linkedWDigraph.h` 内嵌迭代器基类错写为 `vertexIterator<int>`，改为 `vertexIterator<T>`。
7. `minHeap.h` 使用 `ostream_iterator` 缺 `<iterator>`；由 `arrayWGraph.h` 提前 `#include <iterator>` 解决。

未改任何算法逻辑与接口签名。

## A 的交付物清单

| 交付物 | 文件 | 状态 |
|---|---|---|
| 接口头文件（官方原件 + 依赖） | `src/sahni/*.h`（27 个） | ✅ |
| 核心类 `arrayWGraph<T>` | `src/arrayWGraph.h` | ✅ |
| 单元测试（58 项） | `tests/test_arrayWGraph.cpp` | ✅ 58/58 通过 |
| 三表示对比实验程序 | `bench/bench_compare.cpp` | ✅ |
| 对比实验数据 | `docs/benchmark_results.csv` / `.md` | ✅ 5 组规模，verify 全 OK |
| 报告章节草稿 | `docs/A_报告章节.md` | ✅ |
| PPT 3 页 + 180 秒讲稿 | `docs/A_PPT与讲稿.md` | ✅ |
| 提交物登记（组内归档） | 本 README | ✅ |

> 最终组级交付为：代码 + 报告（≥3000 字）+ PPT + 视频①讨论过程 + 视频②汇报（总长 ≤15 分钟，每人 ≤200 秒）。A 向 E 交：`src/`、`tests/`、`bench/`、`docs/` 四个目录 + 本清单。

## 来源

- 官方程序包：https://www.cise.ufl.edu/~sahni/dsaac/public/codes/progs.zip （Sahni 教材第 2 版，仅限本课程教学使用）
- 邻接数组 4 个类官方包内没有，`arrayWGraph.h` 为本人实现。
