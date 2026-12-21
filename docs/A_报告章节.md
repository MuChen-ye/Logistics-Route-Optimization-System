# 邻接数组表示加权无向图的实现与对比实验

（A 负责部分 · 报告章节草稿；已加入懒重建优化并更新实验数据）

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
| `dirty` | `bool` | 懒重建标记：改边后置 true，首次查询/遍历/显式 `flush()` 时才真正重建 |
| `rebuildCount` | `int` | `rebuild()` 实际执行次数（供实验统计，测试用） |

不变式：

1. 对 1 ≤ v ≤ n，有 `start[v+1] = start[v] + count[v]`，`start[1] = 0`，`start[n+1] = 2e`；
2. `arcs[start[v] .. start[v]+count[v]-1]` 恰好是 v 的所有邻接项；
3. 每条无向边 `(u,v)` 在 `edges` 中只出现一次，在 `arcs` 中出现两次（u→v 与 v→u）；
4. `count[v]` 等于 v 的度，故 `degree/inDegree/outDegree` 均为 O(1)；
5. 当 `dirty == false` 时，1~4 全部成立；`dirty == true` 表示 `edges/e` 已更新而 `arcs/start/count` 待重建。

保留 `edges` 边表的原因：`insertEdge` 判断边是否已存在（重复插入时只改权值）、`eraseEdge` 定位待删边、以及重建邻接数组都需要它。

## 3. 关键操作

### 3.1 重建 `rebuild()`（两遍扫描 + 前缀和）

1. 清零 `count[1..n]`，扫描 `edges`：对每条 `(u,v)` 执行 `count[u]++`、`count[v]++`；（O(n+e)）
2. 前缀和：`start[1]=0`，`start[v+1]=start[v]+count[v]`，v=1..n；（O(n)）
3. 游标 `cur[v]=start[v]`；再扫一遍 `edges`，把 `(v,w)` 写入 `arcs[cur[u]++]`，把 `(u,w)` 写入 `arcs[cur[v]++]`。（O(e)）

总时间 O(n+e)，空间只需临时游标数组 O(n)；`arcs` 容量不足时按 2 倍扩容。重建结束后 `dirty=false`、`rebuildCount++`。

### 3.2 懒重建（dirty flag）

初版设计在每次 `insertEdge/eraseEdge` 末尾立即调用 `rebuild()`，连续插入 e 条边要付出 O(e(n+e)) 的代价。优化版把重建推迟：改边只更新 `edges` 与 `e` 并置 `dirty=true`；`existsEdge`、`degree`、`iterator`、`output` 四个入口在访问数组前调用私有 `ensureBuilt()`（`dirty` 为真才重建，因修饰符关系使用 `const_cast` 调用非 const 的 `rebuild()`），另提供公有 `flush()` 供显式强制重建、`rebuildsDone()` 返回重建次数。效果：连续 e 次插入只在首次查询时重建一次，把 e 次重建合并为 1 次。

### 3.3 各操作实现要点

- `insertEdge`：校验端点 → 规范化 `a=min(v1,v2), b=max(v1,v2)` → 在 `edges` 中查找（O(e)）：找到则改权值，否则追加并 `e++` → 置 `dirty=true`。查重 O(e)，实际重建推迟到首次查询。
- `eraseEdge`：越界或 `i==j` 直接返回；找到边后用 `edges` 末尾元素覆盖并 `e--`，置 `dirty=true`。
- `existsEdge`：越界返回 false；先 `ensureBuilt()`，再线性扫描 `arcs[start[i]..start[i]+count[i])`，时间 O(deg i)。
- `degree/inDegree/outDegree`：先 `checkVertex`（越界抛 `illegalParameterValue`）与 `ensureBuilt()`，返回 `count[v]`，O(1)。
- `iterator(v)`：校验并 `ensureBuilt()` 后 `new myIterator(arcs, start[v], start[v]+count[v])`；`myIterator` 保存区间游标，`next()` 返回下一个 `to`，`next(T& w)` 同时回填边权，末尾返回 0，单步 O(1)。
- `output`：`ensureBuilt()` 后逐顶点输出 `arcs` 段，O(n+e)。
- 内存管理：析构、拷贝构造、赋值运算符（深拷贝，规则三）；数组按需倍增扩容。
- 辅助接口（非虚）：`clear()` 置 e=0 与 `dirty=true`；`buildFromEdges(cnt,u,v,w)` 一次性设置边表后置 `dirty=true`（内部含查重，最坏 O(cnt²)；对无重复输入可近似看作 O(cnt)+O(n+e) 重建）。

### 3.4 复杂度汇总

| 操作 | 时间复杂度 | 空间 |
|---|---|---|
| 构造空图 `arrayWGraph(n)` | O(n) | O(n) |
| `insertEdge` | O(e) 查重 + O(1) 置脏；首次查询时 O(n+e) 重建 | O(n+e) |
| `eraseEdge` | O(e) 查找 + O(1) 置脏；首次查询时 O(n+e) 重建 | O(n+e) |
| 连续 k 次改边后一次查询（懒重建） | O(k·e + n + e)（重建只做一次） | O(n+e) |
| `existsEdge(i,j)` | 首次可能含 O(n+e) 重建；平时 O(deg i) | O(1) |
| `degree / inDegree / outDegree` | 首次可能含 O(n+e) 重建；平时 O(1) | O(1) |
| `iterator` 单步 / 遍历 v 的邻接 / 全图遍历 | O(1) / O(deg v) / O(n+e) | O(1) / — / — |
| `output` | O(n+e) | O(1) |
| 整体存储 | — | O(n+e)：`arcs` 2e 项 + `edges` e 项 + `start/count` 2(n+2) 项 |

## 4. 与教材两种表示的对比实验

`bench/bench_compare.cpp` 在同一台机器（Windows，Dev-C++ MinGW64 g++ 4.9.2，`-O2`）上，对同一批随机连通稀疏图（m = 2n，seed 固定）分别用 `arrayWGraph<double>`、`adjacencyWGraph<double>`、`linkedWGraph<double>` 建图，测得：逐条 `insertEdge` 的建图耗时（数组分“懒重建”和“每次插入后立刻 flush 的即时重建”两列）、20000 次随机 `existsEdge` 重复 10 次的平均耗时、全部顶点 `degree` 重复 10 次的平均耗时、`iterator` 全图遍历重复 5 次的平均耗时，以及理论内存估算。

正确性交叉校验：三种实现的度数和均等于 2m，遍历累加的边权和完全一致。

**n = 1600, m = 3200 时的实测结果：**

| 操作 | arrayWGraph（懒重建） | arrayWGraph（即时重建） | adjacencyWGraph（邻接矩阵） | linkedWGraph（邻接链表） |
|---|---:|---:|---:|---:|
| 逐条建图（insertEdge） | **1.63 ms** | 46.91 ms | 0.37 ms | 0.73 ms |
| 判边 2 万次（平均） | 0.375 ms | 0.375 ms | < 0.0001 ms | 0.025 ms |
| 全部顶点求度 | 0.0017 ms | 0.0017 ms | 2.994 ms | 0.0015 ms |
| 全图遍历邻接项 | **0.098 ms** | 0.098 ms | 2.767 ms | 0.116 ms |
| 内存估算 | 162.5 KB | 162.5 KB | 20037.5 KB | 187.5 KB |

（完整 n=100..1600 五组数据见 `docs/benchmark_results.csv` / `benchmark_results.md`。）

分析：

1. **建图**：即时重建的数组最慢（46.91ms，每次插入都 O(n+e) 重建）；改成懒重建后降到 1.63ms（约快 28.7 倍），与矩阵 0.37ms、链表 0.73ms 同量级。余下耗时主要来自 `insertEdge` 的线性查重 `findEdge`；更大规模可换哈希表去重。
2. **判边**：矩阵 O(1) 最快；数组与链表同为 O(deg v)，实测链表更快（0.025ms vs 0.375ms，可能因为链表中查询提前命中/缓存效应），两者同阶。
3. **求度**：数组与链表 O(1) 最优；矩阵扫整行 O(n²)，n=1600 时慢 3 个数量级。
4. **遍历**：稀疏图（m=2n）上数组最快（0.098ms），链表接近（0.116ms），矩阵 O(n²) 明显落后；数组邻接项连续存放、缓存局部性好。
5. **空间**：数组（含边表）162.5KB ≈ 链表 187.5KB ≪ 矩阵 20MB。

结论（选型建议）：一次建图、以遍历/判环/MST/路径计算为主的场景适合邻接数组（懒重建后建图也快）；需要频繁动态增删边且每次改后立即查询适合邻接链表；稠密图且频繁判边适合邻接矩阵。

局限：单机单次测量、随机稀疏图（m=2n）；内存为理论估算；数据只代表趋势。

## 5. 官方头文件的可移植性修补

官方 `progs.zip` 的教材代码按旧版 MSVC 书写，在 Dev-C++ 的 MinGW64 g++ 4.9.2 上不能直接编译或存在缺陷，重构为 GCC 可用版本时做了以下最小修补（均只改兼容性/明显 bug，不改接口）：

1. `graph.h` 等模板类末尾静态成员定义补 `template<>` 与初值（GCC 要求显式特化语法）。
2. `graph.h::connected()` 中 `new int[n+1]` 后未清零（注释误称默认 0），GCC 下结果随机错误；补 `reach[i]=0` 初始化与 `delete[]`。
3. `unionFindNode.h` 末尾 `#endif;` 多分号，删除。
4. `adjacencyWDigraph.h` 静态成员补 `template<>` 与初值、删除 `allPairs` 前多余的重复 `template <class T>`。
5. `adjacencyWGraph.h`、`linkedWGraph.h`、`graphChain.h` 模板派生类访问依赖基类成员补 `this->`。
6. `linkedWDigraph.h` 内嵌迭代器基类错写为 `vertexIterator<int>`，改为 `vertexIterator<T>`。
7. `minHeap.h` 使用 `ostream_iterator` 缺 `<iterator>`；在 `arrayWGraph.h` 中提前包含。

以上修补见 `README.md`，全组共用 `src/sahni/` 这一份。
