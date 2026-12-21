# 邻接数组图 · 物流配送路径优化系统（routeopt）

《数据结构与算法》三级项目（讨论课）· **无向分支**  
教材：Sartaj Sahni《数据结构、算法与应用——C++ 语言描述（原书第 2 版）》第 16 章

> 任务：教材给出 8 个邻接矩阵 / 邻接链表的图类，**邻接数组**的 4 个类留给学生设计。
> 本轮按抽签只做 **无向分支**：
> 1. 用邻接数组实现 `arrayGraph`（无权无向）与 `arrayWGraph`（加权无向），继承教材程序 16-1 的抽象类 `graph<T>`；
> 2. 在 `graph<T>` 上实现公有方法 `cycle()`（判定无向图有无环路），给出正确性证明与时空复杂度；
> 3. 应用实例：**物流配送路径优化**（TSP / 小规模 CVRP，对称距离，精确算法 + 启发式对比）。
>
> 按你的选择：只做无向分支；有向的 `arrayDigraph` / `arrayWDigraph` 与定制 DFS **未做**（见 §5）。

---

## 0. 要求对照

| 指导书要求 | 本仓库 |
|---|---|
| 设计 `arrayGraph`、`arrayWGraph`，继承程序 16-1 的 `graph<T>`，把纯虚函数全部实现 | `include/arrayGraph.h`、`include/arrayWGraph.h`、`include/graph.h` |
| 无向图公有方法 `graph::cycle()` | `include/graph.h` 的 `graph<T>::cycle()`（只依赖 `iterator()`） |
| 证明代码的正确性 | §2.3（两方向证明） |
| 时间 / 空间复杂性 | §2.4，复杂度表 §1.3 |
| 设计所构建类的应用实例 | §3 物流配送路径优化（`include/route/*`，`src/main.cpp`） |
| 讨论课报告 | `deliverables/物流配送路径优化系统-讨论课报告.docx` / `.pdf`（26 页，含摘要、目录、正文、结论、参考文献、分工自查表、复现命令与核心图类完整源码附录） |
| 8 分钟 PPT | 未写（下一步） |

---

## 1. 数据结构设计

### 1.1 抽象类 `graph<T>`（教材程序 16-1）

`include/graph.h` 里保持与教材相同的 12 个纯虚函数：

```cpp
virtual int  numberOfVertices() const = 0;
virtual int  numberOfEdges() const = 0;
virtual bool existsEdge(int, int) const = 0;
virtual void insertEdge(edge<T>*) = 0;
virtual void eraseEdge(int, int) = 0;
virtual int  degree(int) const = 0;
virtual int  inDegree(int) const = 0;
virtual int  outDegree(int) const = 0;
virtual bool directed() const = 0;
virtual bool weighted() const = 0;
virtual vertexIterator<T>* iterator(int) = 0;
virtual void output(std::ostream&) const = 0;
```

并保留了表示无关的算法：`bfs`、`dfs`、`connected`（全部只用 public 的 `iterator()`）。
新增的 `cycle()` 也写在这个基类里（§2）。

辅助类 `edge<T>` / `weightedEdge<T>` / `unweightedEdge<T>` / `vertexIterator<T>` 的接口与教材一致。
异常用标准库 `std::invalid_argument` / `std::logic_error` / `std::out_of_range` 替代教材的 `myExceptions`。

### 1.2 「邻接数组」的选型

每个顶点一条**有序动态数组**：

```
adj[v] = std::vector<Arc>，Arc = { int to; T w; }，按 to 升序排列
```

- 只有真实存在的边才占存储 ⇒ **空间 O(n + e)**（而邻接矩阵是 O(n²)）；
- 每个顶点的邻接表是一段连续内存 ⇒ 遍历就是一次数组走（cache 友好），顺序**确定**（升序，测试可复现）；
- 有序 → `existsEdge/getWeight` 可二分。

**为什么不是 CSR / 链式前向星**（当初的两个备选）：
CSR（`start[n+2]+arcs[m]`）遍历更快，但教材的 `insertEdge / eraseEdge` 接口要求图能动态增删边，CSR 要么 O(n+e) 搬移，要么留空洞；
链式前向星（`head/to/nxt` 数组模拟链表）插入 O(1)，但它在分类上更像"邻接链表"，而且遍历是跳指针而不是连续数组。
**有序行数组**在"动态插删 + 遍历 + 查找"三个需求上最均衡，也是"邻接数组"最直白的形态。

### 1.3 原语操作的复杂度（deg = 该顶点的度）

| 操作 | 做法 | 时间 |
|---|---|---|
| `existsEdge(i,j)` | `lower_bound` 二分 | O(log deg) |
| `getWeight(i,j,w)` | 同上（应用层用） | O(log deg) |
| `insertEdge` | 两方向 lower_bound + `vector::insert` | O(deg(i)+deg(j)) |
| `eraseEdge` | 两方向 lower_bound + `vector::erase` | O(deg(i)+deg(j)) |
| `degree(v)` / `inDegree` / `outDegree` | `adj[v].size()` | O(1) |
| `iterator(v)`；`next()` 一步 | 游标 | O(1) / O(1) |
| 扫完 v 的全部邻接 | 数组顺序走 | O(deg(v)) |
| 空间 | n 个 vector + 2e 个 Arc | O(n+e) |

语义与教材 `adjacencyWGraph<T>` 对齐：

- 顶点编号 **1..n**；`noEdge` 表示"无边"（默认 `T()`；应用里用 `-1`，因为距离可以是 0）；
- **重复 `insertEdge` 只更新权值**，不重复计数；
- 自环（`v1 == v2`）抛 `std::invalid_argument`，所以图始终是**简单图**（无自环、无重边）；
- `eraseEdge` 删不存在的边是 no-op；
- `directed()==false`，`arrayWGraph::weighted()==true`。

### 1.4 `arrayGraph` 与教材同款层次

教材的 `adjacencyGraph` 继承 `adjacencyWGraph<bool>`（布尔权 = 边是否存在）。我们照做：

```
graph<bool> ── arrayWGraph<bool> ── arrayGraph     （arrayGraph 把 enable 置 true，weighted()=false）
graph<long long> ── arrayWGraph<long long>          （应用层：距离图）
```

`arrayGraph` 只覆盖 `insertEdge()`（强制 `true`）与 `weighted()`；其余 10 个纯虚函数由 `arrayWGraph<bool>` 实现（`arrayWGraph` 自己也实现了全部 12 个）。

---

## 2. `graph::cycle()` — 无向图的环判定

### 2.1 算法（迭代 DFS）

`graph<T>::cycle()` 是公有方法，只调用 `iterator()`，因此 `arrayGraph` 与 `arrayWGraph<T>` 自动继承。

```
bool graph<T>::cycle():
    if directed() -> throw logic_error
    visited[1..n] = false;  parent[1..n] = 0
    for s = 1 .. n:                          // 每个连通分量都要查
        if visited[s]: continue
        visited[s] = true; parent[s] = 0
        stack.push(s)
        while stack not empty:
            u = stack.pop()
            for each v in iterator(u):       // 只走存在的邻接边
                if not visited[v]:
                    visited[v] = true
                    parent[v] = u
                    stack.push(v)            // 发现边 (u,v) 进“生成森林”
                else if v != parent[u]:
                    return true              // 回边 / 横边 -> 有环
    return false
```

要点：
- 显式栈，**不递归** ⇒ n 很大也不会爆栈；
- 发现（`visited[v]=true`）时入栈并记 `parent`；
- 遇到**已访问且不是父节点**的邻点，立即判定有环；
- 外层 `for s` 覆盖所有连通分量（非连通图同样正确）；
- 前提是简单图（无自环、无重边）——`insertEdge` 已保证。

### 2.2 正确性证明

记发现时产生的边 `(parent[v], v)` 为**树边**；它们组成一个生成森林 F（每个顶点恰有一个父节点，父节点的发现时间更早，不可能成环；遍历完所有顶点）。

**定理** `cycle()` 返回 `true` ⇔ G 中存在简单环。

**（⇒）返回 true ⇒ 有环。**  
返回 true 时正在扫描 u 的邻接表，遇到已访问的邻点 v 且 `v ≠ parent[u]`。
这个 v 不可能是 u 的"子节点"（若是，则它是在本次扫描中被 u 置为已访问的，走的是 `if (!visited[v])` 分支而不会走 else 分支）。
所以 `(u,v)` 不是树边。在树 F 中取 u 到 v 的唯一简单路径 P，再加上边 `(u,v)`：P 长度为 ≥2，且 P 不包含 `(u,v)`，于是 P + (u,v) 是一条**简单环**。∎

**（⇐）有环 ⇒ 返回 true。**  
反证：设 G 有环而算法返回 false。算法的外层循环让每个顶点恰好被访问一次，因此每条无向边都会在某一端被扫描到。算法没有返回 true ⇒ 每次扫描 (u,v) 时只可能是两种情况：v 尚未访问（把 v 作为 u 的子节点，`(u,v)` 是树边），或 `v == parent[u]`（`(u,v)` 也是树边，即那条父边）。
所以 **G 的每条边都是树边** ⇒ G ⊆ F，而 F 是森林，无环。矛盾。∎

**引理（生成森林）**：每个顶点至多被压栈一次（`visited` 在压栈时置 true），除根外每个顶点恰好获得一个 parent；沿 parent 指针走发现时间严格递减，所以不可能出现环。∎

> 另一条等价的判定：无向简单图有环 ⇔ e > n − c（c 为连通分量数）。项目里用它（并查集）作为随机对拍的标准答案 —— 见 §2.4。

### 2.3 复杂度

- **时间 O(n + e)**：每个顶点入栈/出栈各一次；出栈时 `iterator(u)` 扫完 u 的全部邻接（O(deg(u))）。总扫描量 = Σdeg(u) = 2e；`iterator` 创建 O(1)。
- **额外空间 O(n)**：`visited`（n+1 byte）、`parent`（n+1 int）、栈（≤ n）。
- 图本身的存储是 O(n+e)（邻接数组）。对 `arrayWGraph<long long>` 的某个 v，`next()` 每步 O(1)。

### 2.4 测试

- 手工用例：路径 / 树 / 星 → `false`；三角形、四边形、四边+对角线 → `true`；非连通（一条路径 + 一个三角形）→ `true`；森林多分量 → `false`；只有 0 / 1 个顶点 → `false`；带权图同样有效；`eraseEdge` 后环消失 → `false`。
- **随机对拍**（`tests/test_graph.cpp`）：300 个随机简单图（n≤9，边数随机，含非连通），
  用并查集逐条加边：若某条边连接了已连通的两点即有环 —— `cycle()` 与期望 **300/300 一致**（无权 `arrayGraph` 与带权 `arrayWGraph` 各一遍）。

---

## 3. 应用实例：物流配送路径优化（`routeopt`）

上一轮选定的 **⑤ 高阶挑战：物流配送路径优化系统（TSP / 小规模 VRP）**。
题目：配送中心（顶点 1）+ 若干客户点，已知两两距离（对称、整数、TSPLIB `EUC_2D` 四舍五入）；
求总路程最小的配送方案。建模：**完全加权无向图** —— 顶点 1..n，任意 i<j 一条边，权为距离 —— 用我们实现的 `arrayWGraph<long long>` 存（`noEdge = -1`，`n(n-1)/2` 条边）。

### 3.1 模式一：TSP（一辆车，访问所有客户后回到仓库）

| 算法 | 性质 | 复杂度 |
|---|---|---|
| **Held–Karp 状态压缩 DP** | 精确（n ≤ 20） | 时间 O(n²·2ⁿ)，空间 O(n·2ⁿ) |
| 全排列枚举 | 精确（仅 n ≤ 10，用于对拍） | O(n!) |
| 最近邻 NN | 可行解，不保证最优 | O(n²) |
| NN + **2-opt** 局部搜索 | 可行解，不保证最优；每次翻转严格降长 | 单轮 O(n²)，反复至无改进 |

DP 状态：`dp[mask][j]` = 从顶点 1 出发、恰好访问客户集合 `mask`、最后停在客户 j 的最短路；
转移见 `include/route/tsp.hpp`；结束时取 `min_j dp[全][j] + w(j,1)`，用 `parent` 表回溯路线。

2-opt 的交换：对 i<j，当前边 `(a,b)=(t[i-1],t[i])`、`(c,e)=(t[j],t[j+1])`，
若 `w(a,c)+w(b,e) − w(a,b) − w(c,e) < 0` 就把 `t[i..j]` 反转（对称距离下合法）。只接受严格下降的交换。

### 3.2 模式二：小规模 CVRP（多车、容量约束）

一台车容量 Q，客户 c 有需求 demand[c]，车队 VEHICLES 辆；每个客户恰好访问一次，每条路线从仓库出、回仓库，总距离最小。

**Clarke–Wright 节约法**：初始每个客户单独一条路线。
对每对客户 `s(i,j)=d(1,i)+d(1,j)−d(i,j)` 按降序尝试合并：i、j 必须分别是两条路线的端点，且合并后载重 ≤ Q。
合并后对每条路线再做一次 2-opt（仓库固定在首尾）。结果用独立的 `validate_vrp()` 校验（每个客户恰一次、每条路线从 1 出发回到 1、载重 ≤ Q、总距离一致）。

### 3.3 实测结果（本机 g++ 15.2, `-O2`/-Release）

`ctest`：**3/3 通过**（graph / tsp / vrp）。

| 实例 | 结果 |
|---|---|
| `tsp_square4.tsp`（4 点正方形） | DP = **40**（与全排列一致；边长 10 的正方形） |
| `tsp_demo8.tsp`（8 点） | **DP 最优 74**；NN 81；NN+2-opt 75 |
| `vrp_demo6.vrp`（6 点, 容量 10, 3 车） | 3 条路线 `1-2-5-1`(34)、`1-3-6-1`(52)、`1-4-1`(20)，**总 106**，可行 |
| 随机 4..8 点 TSP × 40 组 | Held–Karp == 全排列（40/40） |
| 随机环判定 × 300 组 | cycle() == 并查集（300/300） |

**Held–Karp 状态空间增长实测**（随机欧氏 TSP，`--algo dp`）：

| n | 10 | 12 | 14 | 16 | 18 | 20 |
|---|---|---|---|---|---|---|
| 最优值 | 2183 | 2747 | 2933 | 3265 | 3436 | 3773 |
| 耗时 ms | 0.18 | 0.87 | 4.29 | 22.43 | 106.15 | 523.56 |

（每 +2 个顶点约 ×4.5 — 符合 O(n²2ⁿ) 的指数增长；n>20 时程序明确报错让人改用启发式。）

### 3.4 输入格式（TSPLIB 风格，见 `instances/`）

```
NAME: demo8
TYPE: TSP
DIMENSION: 8
EDGE_WEIGHT_TYPE: EUC_2D
NODE_COORD_SECTION
1 0 0
2 12 0
...
EOF
```

CVRP 另加 `VEHICLES: k`、`CAPACITY: Q`、`DEMAND_SECTION`（`id demand`）、`DEPOT_SECTION`（`1` 与 `-1`）。
距离用 TSPLIB `EUC_2D`：`round(sqrt(dx²+dy²))`。顶点编号 1..n，1 为配送中心。

### 3.5 命令行

```text
routeopt info  --input instances/tsp_demo8.tsp
routeopt tsp   --input instances/tsp_demo8.tsp --algo dp|brute|nn|2opt
routeopt vrp   --input instances/vrp_demo6.vrp
routeopt cycle --input instances/cycle_example.txt      # 无向图边表 "u v"，调用 graph::cycle()
```

示例输出（`tsp_demo8`）：

```
实例   : demo8  (TSP, 8 个顶点)
算法   : Held-Karp DP  [精确]
路线   : 1 -> 7 -> 6 -> 5 -> 4 -> 8 -> 3 -> 2 -> 1
总里程 : 74   (独立重算 = 74)
耗时   : 0.0265 ms
```

---

## 4. 构建、运行、测试

要求：C++17 编译器（g++ ≥ 11 即可，实测 g++ 15.2）、CMake ≥ 3.16、Ninja（可选）。
**无第三方依赖**（纯标准库）。

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
# 或手动：
./build/routeopt info --input instances/tsp_demo8.tsp
./build/routeopt tsp  --input instances/tsp_demo8.tsp --algo dp
./build/routeopt tsp  --input instances/tsp_demo8.tsp --algo 2opt
./build/routeopt vrp  --input instances/vrp_demo6.vrp
./build/routeopt cycle --input instances/cycle_example.txt
```

> Windows 中文路径注意：本机的路径含中文，代码里已用 UTF-16（`MultiByteToWideChar` + `std::filesystem::path`）
> 打开文件，命令行参数也从 `GetCommandLineW()` 取，所以 `--input "E:/…/DeepSeek本地/…"` 可正常使用。

### 目录

```
Logistics-Route-Optimization-System/
├── CMakeLists.txt
├── README.md                    ← 本文件（介绍 / 设计 / 证明 / 复杂度 / 实测）
├── include/
│   ├── edge.h                   edge<T> / weightedEdge<T> / unweightedEdge<T>
│   ├── vertexIterator.h         vertexIterator<T>
│   ├── graph.h                  16-1 抽象类 graph<T> + bfs/dfs/connected + cycle()
│   ├── arrayWGraph.h            加权无向图（邻接数组）★
│   ├── arrayGraph.h             无权无向图（邻接数组，继承 arrayWGraph<bool>）★
│   └── route/
│       ├── instance.hpp         TSP/CVRP 读取 + 距离矩阵 + build_graph()
│       ├── tsp.hpp              Held–Karp / 全排列 / 最近邻 / 2-opt
│       └── vrp.hpp              Clarke–Wright 节约法 + validate_vrp
├── src/main.cpp                 CLI: info | tsp | vrp | cycle
├── tests/
│   ├── test_graph.cpp           基础操作 + 手工环 + 300 组随机对拍
│   ├── test_tsp.cpp             解析 + DP vs 全排列 + 2-opt
│   └── test_vrp.cpp             CVRP 可行性与随机用例
└── instances/
    ├── tsp_square4.tsp
    ├── tsp_demo8.tsp
    ├── vrp_demo6.vrp
    └── cycle_example.txt
```

---

## 5. 边界与下一步

- 按你的选择，本仓库**只做了无向分支**：`arrayGraph`、`arrayWGraph`、`graph::cycle()`、证明、复杂度、应用。
- **未做**：`arrayDigraph` / `arrayWDigraph` 和"有向图的定制 DFS"。若老师要求 4 个类都交，在 `graph<T>` 同一接口下直接补（邻接数组结构可复用；定制 DFS 计划：迭代 + 颜色/时间戳/边分类/判环/拓扑序）。
- 已补：讨论课报告（见 `deliverables/`，含正文与源代码附录共约 3.0 万字符）；未写：8 分钟 PPT / 讲稿。
- 可选的下一步：`--with`-style 的多规模实验脚本（CSV + 图）、更大规模启发式（多起点 2-opt / Or-opt）、把 TSP/VRP 结果跑公开算例（TSPLIB `berlin52` 等）。

## 6. 参考

- Sartaj Sahni. *Data Structures, Algorithms, and Applications in C++* (2nd ed.). McGraw-Hill / 机械工业出版社（王立柱、刘志红 译）. 第 16 章「图」：程序 16-1 抽象类 `graph`，16.5–16.6 邻接矩阵 / 邻接链表。
- Held, M., Karp, R. M. (1962). *A dynamic programming approach to sequencing problems.*
- Clarke, G., Wright, J. W. (1964). *Scheduling of vehicles from a central depot to a number of delivery points.*
- TSPLIB / `EUC_2D` 距离定义（Reinelt, 1991）.
