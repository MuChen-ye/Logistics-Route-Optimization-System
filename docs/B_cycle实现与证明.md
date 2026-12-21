# `graph<T>::cycle()` 判环：实现、正确性证明与复杂度

（B / C 负责部分 · 草稿，可直接并入报告）

## 1. 算法

在抽象基类 `graph<T>` 中增加公有方法 `bool cycle()`（指导书写“编写公有方法 graph::cycle()”），对无向图返回是否存在环；有向图调用时抛 `undefinedMethod`：

1. `visited[1..n]` 初始化为 `false`；
2. 对每个 `s = 1..n`，若 `!visited[s]`，从 `s` 出发做 DFS（`parent = 0`）；只要某次 DFS 返回 `true`，整体即为 `true`（处理非连通图：逐个连通分量）。
3. DFS 递归函数 `rCycle(u, parent, visited)`：
   - `visited[u] = true`；用 `iterator(u)` 枚举 `u` 的邻接点 `v`；
   - 若 `!visited[v]` 且 `rCycle(v, u, visited)` 为真 → 返回 `true`；
   - 若 `visited[v]` 且 `v != parent` → 返回 `true`（找到一条**回边**）；
   - 枚举结束返回 `false`。
4. 先 `delete` 掉每一步创建的迭代器 `iu` 再返回。

> 无向图的每条无向边在邻接数组里存两个方向，所以 DFS 在 `u` 处一定会扫到它的父节点 `parent`——必须跳过 `v == parent`，否则每条树边都会被误判成环。

## 2. 正确性证明

**定理**：对任意无向图 G，`cycle()` 返回 `true` 当且仅当 G 中存在环。

**证明（⇐：有环 ⇒ 返回 true）**
设 G 中存在一个简单环 C。考虑 DFS 过程中 C 上**最后一个被首次访问**的顶点 v，其环上的两个邻点 x、y 在 v 被访问前都已访问（`visited[x]=visited[y]=true`）。当 DFS 扫描 v 的邻接点（或在 v 的递归帧中）时：v 的 DFS 父节点至多只有一个，故 x、y 中至少有一个不是 parent。于是必出现一次“`visited[v'] && v' != parent`”，算法返回 `true`。

**证明（⇒：返回 true ⇒ 有环）**
算法返回 `true` 的唯一情形是：在访问 u 时遇到邻接点 v，`visited[v]` 为真且 `v != parent(u)`。在无向图的 DFS 中，每条非树边都连接一个顶点与其祖先（或已完成的子孙）；不论 v 是 u 的祖先还是后代，树上从 v 到 u 的路径加上边 (u,v) 至少含 3 条边，且构成一个环（树边不重复、不经过重复顶点）。故 G 中有环。

**推论（特殊情况）**：树、森林、不连通且每个连通分量均为树时返回 `false`（DFS 外循环保证每个分量都被检查）；自环与平行边在本项目的 `arrayWGraph::insertEdge` 中被禁止（`v1 == v2` 抛异常、重复边只更新权值），故只需考虑简单环的情况。

## 3. 复杂度分析

- **时间**：每个顶点恰好被访问一次；每个顶点的邻接表只被其 `iterator` 扫描一次，扫描项数总和为 2e（无向图），故 O(n + e)。
- **额外空间**：`visited` 数组 O(n)；递归调用栈最坏深度 O(n)（路径图）；总计 O(n)。
- （若迭代参数 e=0，不计图本身存储；`arrayWGraph` 本身的邻接数组存储为 O(n+e)。）

## 4. 迭代版 cycleIterative()

递归版 `rCycle` 的最坏递归深度为 O(n)，在长链图上可能栈溢出。为此在 `graph<T>` 中增加公有方法 `cycleIterative()`：用一个显式帧栈（`stV`、`stParent`、`stIt` 各 n+1 项）模拟 DFS——栈顶帧 `(u, parent, it)` 每次从 `it->next()` 取一个邻接点 v：若 v==0 则弹栈；若 !visited[v] 则压入 `(v, u, iterator(v))`；若 visited[v] 且 v!=parent 则判为有环。所有分量同样用外循环覆盖。时间 O(n+e)、额外空间 O(n)，与递归版结论一致但不依赖调用栈深度。

`tests/test_cycle_iter.cpp` 共 208 项检查全部通过：固定用例中与递归版一致；100 个随机图（n=2..10）上递归版、迭代版与并查集参考三者的结果全部相同；n=5000 的长路径图返回 false，加一条闭合边 (1,5000) 返回 true。

## 5. 测试

`tests/test_cycle.cpp`（16 项，全部通过）：

| 用例 | 期望 |
|---|---|
| 空图 / 单顶点 | false |
| 路径 1-2-3-4（树） | false |
| 树 + 边 (1,4) | true |
| 三角形 | true（删一边后 false） |
| 星形 | false；加 2-3 后 true |
| 非连通：树 + 树 + 分量内三角形 | false → true |
| 某分量无环、另一分量有环 | true |
| 完全图 K4 | true |
| `double` 权值图 | 与无权结论一致 |

```
cycle checks: 16, failures: 0
```
