# 邻接数组表示加权无向图的实现与对比实验

（A 负责部分 · 报告章节草稿，可直接并入总报告“正文 · 方案设计 / 研究结果并讨论”）

## 1. 设计目标与接口一致性

本部分实现加权无向图的邻接数组表示类 `arrayWGraph<T>`，继承教材程序 16-1 的抽象基类 `graph<T>`，实现其全部 12 个纯虚函数，并与教材已有的 `adjacencyWGraph<T>`（邻接矩阵）和 `linkedWGraph<T>`（邻接链表）保持完全一致的调用语义：

- 顶点编号 1..n，无自环，边数以无向边计（一条边 `e` 计 1 次，邻接项存 2 条）。
- `directed() == false`，`weighted() == true`；`degree == inDegree == outDegree == count[v]`。
- `insertEdge(edge<T>*)`：非法顶点或自环抛 `illegalParameterValue`；边已存在时只更新权值（`e` 不变），新边才 `e++`。
- `eraseEdge(i, j)`：越界或不存在时静默返回；存在则 `e--`。
- `existsEdge(i, j)`：越界返回 `false`。
- `iterator(v)`：返回堆上的 `vertexIterator<T>*`（调用方 `delete`），`next()` / `next(T&)` 返回下一个邻接顶点，无更多邻接点时返回 0。
- `output(ostream&)`：每个顶点输出一行 `Vertex v =  to(w)  to(w) ...`，并重载 `operator<<`。

由于基类 `graph<T>` 已给出只依赖 `iterator()` 的 `bfs / dfs / findPath / connected / labelComponents / topologicalOrder / kruskal / bellmanFord` 等方法，`arrayWGraph<T>` 只要正确实现上述 12 个纯虚函数，这些算法即自动可用。单元测试中已验证 `connected()`、`labelComponents()`、`dfs()` 在 `arrayWGraph` 上运行正确。

## 2. 存储结构

`arrayWGraph<T>` 采用“邻接项集中存放”的邻接数组布局（与稀疏矩阵 CSR 同思路）：

| 成员 | 类型 | 含义 |
|---|---|---|
| `n`, `e` | `int` | 顶点数；无向边数 |
| `edges` | `UndirectedEdge*`（`{u, v, weight}`，`u < v`） | 去重后的无向边表，长度 `e`，用于重建邻接数组与改/删边定位 |
| `arcs` | `Arc*`（`{to, weight}`） | 全部邻接项，长度 `2e`，按源顶点分段连续存放 |
| `start` | `int*` | `start[v]` 为顶点 v 的邻接段在 `arcs` 中的起始下标（大小 n+2） |
| `count` | `int*` | `count[v]` 为顶点 v 的邻接项个数，即顶点度数（大小 n+2） |

不变式：

1. 对 1 ≤ v ≤ n，有 `start[v+1] = start[v] + count[v]`，`start[1] = 0`，`start[n+1] = 2e`；
2. `arcs[start[v] .. start[v]+count[v]-1]` 恰好是 v 的所有邻接项；
3. 每条无向边 `(u,v)` 在 `edges` 中只出现一次，在 `arcs` 中出现两次（u→v 与 v→u）；
4. `count[v]` 等于 v 的度，故 `degree/inDegree/outDegree` 均为 O(1)。

保留 `edges` 边表的原因：`insertEdge` 判断边是否已存在（重复插入时只改权值）、`eraseEdge` 定位待删边、以及每次修改后的整体重建都需要它。

## 3. 关键操作

### 3.1 重建 `rebuild()`（两遍扫描 + 前缀和）

1. 清零 `count[1..n]`，扫描 `edges`：对每条 `(u,v)` 执行 `count[u]++`、`count[v]++`；（O(n+e)）
2. 前缀和：`start[1]=0`，`start[v+1]=start[v]+count[v]`，v=1..n；（O(n)）
3. 游标 `cur[v]=start[v]`；再扫一遍 `edges`，把 `(v,w)` 写入 `arcs[cur[u]++]`，把 `(u,w)` 写入 `arcs[cur[v]++]`。（O(e)）

总时间 O(n+e)，空间只需一个临时游标数组 O(n)；`arcs` 容量不足时按 2 倍扩容。插入/删除一条边调用一次 `rebuild()`，故 `insertEdge`、`eraseEdge` 单次代价均为 O(n+e)——这是邻接数组“静态紧凑”换取“增删边需重建”的代价。

### 3.2 各操作实现要点

- `insertEdge`：校验端点 → 规范化 `a=min(v1,v2), b=max(v1,v2)` → 在 `edges` 中查找（O(e)）：找到则改权值，否则追加并 `e++` → `rebuild()`。整体 O(n+e)。
- `eraseEdge`：越界或 `i==j` 直接返回；找到边后用 `edges` 末尾元素覆盖并 `e--`，再 `rebuild()`。整体 O(n+e)。
- `existsEdge`：越界返回 false；线性扫描 `arcs[start[i]..start[i]+count[i])`，时间 O(deg i)。
- `degree/inDegree/outDegree`：先 `checkVertex`（越界抛 `illegalParameterValue`），返回 `count[v]`，O(1)。
- `iterator(v)`：内嵌类 `myIterator` 保存 `arcs` 基址与区间 `[start[v], start[v]+count[v])`；`next()` 返回下一个 `to`，`next(T& w)` 同时回填边权；到区间末尾返回 0，单步 O(1)。
- `output`：逐顶点输出 `arcs` 段，O(n+e)。
- 内存管理：提供析构、拷贝构造、赋值运算符（深拷贝，规则三）；构造时数组按需倍增扩容。
- 供应用层使用的辅助（非虚）：`buildFromEdges(cnt,u,v,w)` 一次性批量建图，O(n+e)；`clear()` 清空所有边。

### 3.3 复杂度汇总

| 操作 | 时间复杂度 | 空间 |
|---|---|---|
| 构造空图 `arrayWGraph(n)` | O(n) | O(n) |
| `insertEdge` / `eraseEdge` | O(n+e)（含 `rebuild`） | O(n+e) |
| `buildFromEdges` 批量建图 | O(n+e) | O(n+e) |
| `existsEdge(i,j)` | O(deg i) | O(1) |
| `degree / inDegree / outDegree` | O(1) | O(1) |
| `iterator` 单步 / 遍历 v 的邻接 / 全图遍历 | O(1) / O(deg v) / O(n+e) | O(1) / — / — |
| `output` | O(n+e) | O(1) |
| 整体存储 | — | O(n+e)：`arcs` 2e 项 + `edges` e 项 + `start/count` 2(n+2) 项 |

## 4. 与教材两种表示的对比实验

实验程序 `bench/bench_compare.cpp` 在同一台机器（Windows，Dev-C++ MinGW64 g++ 4.9.2，`-O2`）上，对同一批随机连通稀疏图（m = 2n，seed 固定）分别用 `arrayWGraph<double>`、`adjacencyWGraph<double>`、`linkedWGraph<double>` 建图，并测得：

- 建图：逐条调用 `insertEdge` 的耗时；
- 判边：20000 次随机 `existsEdge(i,j)` 查询，重复 10 次取平均；
- 求度：对全部顶点调用 `degree`，重复 10 次取平均；
- 遍历：用 `iterator` 遍历所有顶点的邻接表，重复 5 次取平均；
- 内存：按数据结构实际成员 `sizeof` 理论估算。

正确性交叉校验：三种实现的度数和均等于 2m，且遍历累加的边权和完全一致，说明同一批数据在三套结构上的语义一致。

**n = 1600, m = 3200 时的实测结果：**

| 操作 | arrayWGraph（邻接数组） | adjacencyWGraph（邻接矩阵） | linkedWGraph（邻接链表） |
|---|---:|---:|---:|
| 建图（逐条 insertEdge） | 45.66 ms | 0.34 ms | 0.69 ms |
| 判边 2 万次（平均） | 0.311 ms | < 0.0001 ms | 0.024 ms |
| 全部顶点求度 | 0.0011 ms | 2.804 ms | 0.0015 ms |
| 全图遍历邻接项 | 0.095 ms | 2.577 ms | 0.118 ms |
| 内存估算 | 162.5 KB | 20037.5 KB | 187.5 KB |

（完整 5 组规模 n=100..1600 的数据见 `docs/benchmark_results.csv` / `benchmark_results.md`。）

分析：

1. **建图**：邻接数组最慢，因为每次 `insertEdge` 都触发 O(n+e) 重建，连续 e 次插入累计 O(e(n+e))；矩阵和链表增边只需局部修改。邻接数组若一次性批量建图（`buildFromEdges`）则只需 O(n+e)，耗时与内存分配同量级。
2. **判边**：矩阵 O(1) 碾压；邻接数组与链表同为 O(deg v)，实测数量级相当。
3. **求度**：数组 O(1) 最好；链表 O(1)；矩阵要扫整行，n=1600 时慢 3 个数量级。
4. **遍历**：在稀疏图（m=2n）上邻接数组最快、链表接近，矩阵因 O(n²) 明显落后；邻接数组的邻接项连续存放，缓存局部性好，是它相对链表的主要优势。
5. **空间**：数组（含重建用边表）略小于链表，远小于矩阵；稀疏图下优势明显。

结论（选型建议）：一次建图、以遍历/判环/MST/路径计算为主的场景适合邻接数组；需要频繁动态增删边适合邻接链表；稠密图且频繁判边适合邻接矩阵。

局限：单机单次测量、随机稀疏图（m=2n）；内存为理论估算；数据只代表趋势，不代表绝对性能。

## 5. 工程实现说明（官方头文件的可移植性问题）

官方 `progs.zip` 的教材代码按旧版 MSVC 书写，在 Dev-C++ 的 MinGW64 g++ 4.9.2 上不能直接编译或存在缺陷，重构为 GCC 可用版本时做了以下最小修补（均只改兼容性/明显 bug，不改接口）：

1. `graph.h` 等模板类末尾静态成员定义补 `template<>` 与初值（GCC 要求显式特化语法）。
2. `graph.h::connected()` 中 `new int[n+1]` 后未清零（注释误称默认 0），GCC 下结果随机错误；补 `reach[i]=0` 初始化与 `delete[]`。
3. `linkedWDigraph.h` 内嵌迭代器基类错写为 `vertexIterator<int>`，对模板 `T` 不成立，改为 `vertexIterator<T>`。
4. 模板派生类中访问依赖基类成员（`adjacencyWGraph`、`linkedWGraph` 的 `n/e/a/noEdge/aList/checkVertex`）补 `this->`；`graphChain.h` 同样补 `this->`；删除 `adjacencyWDigraph.h::allPairs` 上多余的重复 `template <class T>`。

这些修补写在 `README.md` 中，全组共用 `src/sahni/` 这一份即可。
