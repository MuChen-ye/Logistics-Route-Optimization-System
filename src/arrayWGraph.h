/**
 * @file arrayWGraph.h
 * @brief 基于邻接数组（CSR 思想）的加权无向图 arrayWGraph<T>
 *
 * ============================ 设计总体思路 ============================
 * 教材只给出了邻接矩阵和邻接链表的实现。本项目自行补全“邻接数组”这一表示：
 * 它的目标是在稀疏图上同时获得较小的空间和良好的遍历局部性，同时满足 graph<T>
 * 的抽象接口，使教材中只依赖 iterator 的算法（连通性、DFS/BFS、Kruskal 等）能够直接复用。
 *
 * 1. 三层数据的关系（核心不变式）
 *    edges[0..e-1]       每条无向边只保存一次，约定 u < v，weight 是权值的唯一权威副本。
 *    arcs[0..2e-1]       每条无向边展开为两个方向的有向邻接项 Arc{to, edgeIndex}；
 *                        Arc 不复制权值，只记录“通往哪个点”和“权值在 edges 的哪一项”。
 *    start[]/count[]     start[v] 是顶点 v 的邻接段首下标，count[v] 是 v 的度；
 *                        v 的全部邻接项恰好是 arcs[start[v] .. start[v]+count[v])。
 *    把权值只存一份可避免两份权值不同步，也使 sizeof(Arc) 从两个 int+一个 double
 *    降为两个 int（本机 8 字节），n=1600,m=3200 时理论内存由 162.5KB 降到 112.5KB。
 *
 * 2. 为什么还需要哈希表 edgePos
 *    单纯数组便于遍历，但按点对 (u,v) 找边需要线性扫描 edges，插入每条边都查重会退化为 O(e^2)。
 *    因此用 unordered_map 把规范化点对 (min,max) 映射到边表下标：
 *      - 查重、改权、删边定位、existsEdge 平均 O(1)；
 *      - buildFromEdges 由最坏 O(cnt^2) 降为平均 O(cnt)；
 *      - 代价是额外的桶/节点空间，以及哈希表理论最坏 O(e)（工程上平均 O(1)）。
 *
 * 3. 懒重建 dirty 与三种策略 RebuildPolicy
 *    arcs/start/count 是由 edges 派生出来的缓存。拓扑变化（新增、删除、清空、批量替换）
 *    不必当场重算整个缓存：只置 dirty=true，等读操作调用 ensureBuilt() 时再重建一次。
 *    连续写入很多边只付一次 O(n+e) 的重建代价。
 *    纯改权（已存在的边再次 insertEdge）不是拓扑变化：因为 Arc 只存索引，直接改
 *    edges[idx].weight 后所有遍历者立刻看到新权值，完全不重建、不失效迭代器。
 *    三种策略：
 *      Lazy（默认）——拓扑写只置脏，首次读取时重建；
 *      Eager       ——拓扑写返回前立即重建，单次写延迟可预测；
 *      Adaptive    ——检测“读时重建后紧接着又拓扑写”的交替访问，连续两次后自动转 Eager。
 *    注意：对“拓扑写后立即读”的交替负载，Lazy 与 Eager 的总重建次数是相同的；
 *    Adaptive 优化的是延迟稳定性，而不是减少重建总次数；纯改权才真正零重建。
 *
 * 4. 迭代器生命周期与失效保护（为什么用 shared_ptr<State>）
 *    旧实现迭代器保存裸 arcs 指针，改图触发重建后极易悬空；若图对象先析构也会失效。
 *    现在图的全部数据放在 shared_ptr<State> 指向的 State 中，myIterator 共享该所有权：
 *      - 图析构或赋值后，旧迭代器仍持有旧 State，可安全读完旧快照；
 *      - 同一 State 上发生拓扑修改时 version 自增，旧迭代器 next() 先比较版本，
 *        不一致立即抛 std::logic_error，不会静默读旧缓存；
 *      - 纯改权不增加 version，活迭代器仍有效且读到最新权值（读 edges[idx].weight）。
 *    这是“共享快照所有权 + 版本代数”的轻量读者保护，不实现并发锁。
 *
 * 5. 异常安全
 *    - 拷贝赋值先完整拷贝临时图，再 swap 智能指针（copy-and-swap），强异常安全；
 *    - buildFromEdges 在新 State 中构建，全部成功后才交换；中途非法输入或分配失败不影响原图；
 *    - rebuild 扩容 arcs 时先 new 成功再 delete 旧数组；State 构造失败也先清理已分配数组；
 *    - 图只保存边的值拷贝，不拥有官方 insertEdge(edge<T>*) 传入的指针。
 *
 * 6. 复杂度速查（n 顶点、e 逻辑边）
 *    空间                   O(n+e)（另有哈希表平均 O(e) 辅助空间）
 *    纯改权                 平均 O(1)
 *    新增/删除/清空/批量替换 平均 O(1) 修改 + 按策略一次 O(n+e) 重建
 *    degree/inDegree/out   rebuild 后 O(1)
 *    existsEdge             平均 O(1)（若需重建另付 O(n+e)）
 *    iterator/next          构造 O(1)、单步 O(1)（首次可能触发重建）
 *    output                  O(n+e)
 *    哈希表最坏理论复杂度为 O(e)，表中“平均 O(1)”均指期望/均摊意义。
 *
 * 7. 使用约定
 *    - 顶点编号 1..n；0 是迭代器结束哨兵；禁止越界与自环；重复插入同一无向边只改权。
 *    - 迭代器由调用者 delete（教材约定）；官方 insertEdge(edge<T>*) 只读不接管所有权；
 *      项目内推荐使用零堆分配的 insertEdge(v1,v2,w) 或栈对象，避免 new 泄漏。
 */
#ifndef arrayWGraph_
#define arrayWGraph_

#include <iostream>
#include <sstream>
#include <iterator>
#include <algorithm>
#include <memory>
#include <unordered_map>
#include <cstdint>
#include <stdexcept>
#include <typeinfo>
#include "graph.h"
#include "weightedEdge.h"
#include "vertexIterator.h"
#include "myExceptions.h"

using namespace std;

template <class T>
class arrayWGraph : public graph<T>
{
public:
    // 邻接缓存的三种重建策略，详见文件头第 3 点。
    enum class RebuildPolicy
    {
        Lazy,       // 默认：拓扑写只置脏，首次读取时重建一次
        Eager,      // 拓扑写返回前立即重建
        Adaptive    // 检测到读写交替后自动升级为 Eager，稳定延迟
    };

protected:
    // 一个有向邻接项：只记录邻点 to 和无向边在 edges 中的下标 edgeIndex。
    // 不在这里保存权值！带权遍历时用 edges[edgeIndex].weight 取唯一权值。
    // 这样改权只改一处，Arc 也更小（两个 int）。
    struct Arc
    {
        int to;
        int edgeIndex;
    };

    // 一条逻辑无向边的唯一记录：端点规范化 u<v，weight 是权值的唯一权威副本。
    // 边表容量按 2 倍增长，删除时用末尾边填补以保持前 e 项紧凑。
    struct UndirectedEdge
    {
        int u, v;
        T weight;
    };

    // 图的实际存储体，由 shared_ptr<State> 管理生命周期。
    // 图拷贝时复制出一个全新的 State（深拷贝，互不影响）；
    // 迭代器共享旧 State，因此图析构/赋值后仍可安全读取旧快照。
    // 同一 State 上的拓扑修改靠 version 被旧迭代器检测到。
    struct State
    {
        int n;                       // 顶点数，顶点编号 1..n
        int e;                       // 当前逻辑边数（也是 edges 有效前缀长度）
        UndirectedEdge* edges;       // 边表：保存唯一权值与规范端点 u<v
        int edgeCap;                 // edges 已分配容量，按 2 倍增长
        Arc* arcs;                   // 扁平邻接项数组：2e 项，按顶点分段连续存放
        int arcCap;                  // arcs 已分配容量
        int* start;                  // 长 n+2：start[v] 为 v 邻接段首下标；start[n+1]=2e
        int* count;                  // 长 n+2：count[v] 为 v 的度（重建缓存）
        mutable bool dirty;          // true 表示 arcs/start/count 与 edges 不一致，读前需重建
        int rebuildCount;            // rebuild 实际执行次数（白盒测试/性能统计）
        RebuildPolicy policy;        // 当前重建策略
        bool lastRebuildWasRead;     // 最近一次重建是否由读入口触发（Adaptive 判断交替模式）
        int alternatingStrikes;      // Adaptive 已观察到的连续交替次数
        unsigned long long version;  // 拓扑版本号：每次增删/清空/批量替换递增，用于迭代器失效检测
        unordered_map<unsigned long long, int> edgePos; // (u,v) 规范键 -> edges 下标，平均 O(1) 定位

        // 构造一个只有顶点、尚未建边的空图；各原始数组在这里统一分配。
        // 若某个 new 失败，C++ 不会调用尚未完成对象的析构函数，
        // 因此必须在 catch 中手动释放此前已分配成功的数组后重抛。
        State(int vertices, RebuildPolicy p)
            : n(vertices), e(0), edges(NULL), edgeCap(4), arcs(NULL), arcCap(4),
              start(NULL), count(NULL), dirty(false), rebuildCount(0), policy(p),
              lastRebuildWasRead(false), alternatingStrikes(0), version(0)
        {
            // 初始容量 4 足够小图；空间按需倍增，避免每次插入都重新分配。
            try
            {
                edges = new UndirectedEdge[edgeCap];
                arcs = new Arc[arcCap];
                start = new int[n + 2];
                count = new int[n + 2];
            }
            catch (...)
            {
                delete[] edges; delete[] arcs; delete[] start; delete[] count;
                throw;                   // constructor failed: no destructor will run
            }
            // n+2 而非 n+1：下标 0 不用，start[n+1] 存总弧数作为末尾哨兵。
            for (int i = 0; i <= n + 1; ++i) { start[i] = 0; count[i] = 0; }
            edgePos.reserve(16);     // 少量预留桶，降低小图首次插入的 rehash
        }

        // State 是资源所有者，只允许由 arrayWGraph 显式 new 并交给 shared_ptr 管理。
        ~State()
        {
            delete[] edges; delete[] arcs; delete[] start; delete[] count;
        }

        // 禁止浅拷贝 State，防止两份对象共享同一组裸数组造成 double free；
        // 图的拷贝由 arrayWGraph::copyFrom 深拷贝到一个新 State。
        State(const State&) = delete;
        State& operator=(const State&) = delete;
    };

    // 图对象的唯一状态指针；所有成员操作通过它访问数据。
    // shared_ptr 的引用计数把图的生命周期与迭代器快照生命周期解耦。
    std::shared_ptr<State> s;

    // 把规范点对 (a,b), a<b<=n 打包为一个64位整数作为哈希键：
    // 高32位放 a，低32位放 b，无碰撞（在 int 范围内是一一对应）。
    static unsigned long long edgeKey(int a, int b)
    {
        // callers always pass normalized a < b, both positive int
        return (static_cast<unsigned long long>(static_cast<unsigned int>(a)) << 32)
             | static_cast<unsigned int>(b);
    }

    // 顶点合法性检查：编号必须在 1..n，非法时抛教材异常 illegalParameterValue。
    // 所有公开接口涉及顶点下标时都先做此检查，避免越界访问数组。
    void checkVertex(int v) const
    {
        if (v < 1 || v > s->n)
        {
            std::ostringstream out;
            out << "no vertex " << v;
            throw illegalParameterValue(out.str());
        }
    }

    // 无向简单图允许的边：两个端点都在 1..n 且不能自环。
    // 注意重复边是允许的，语义为“更新已有边的权值”，不在此处拒绝。
    void checkAllowedEdge(int v1, int v2) const
    {
        if (v1 < 1 || v2 < 1 || v1 > s->n || v2 > s->n || v1 == v2)
        {
            std::ostringstream out;
            out << "(" << v1 << "," << v2 << ") is not a permissible edge";
            throw illegalParameterValue(out.str());
        }
    }

    // 在哈希表中查规范点对 (a,b), a<b 的边表下标；不存在返回 -1。
    // 平均 O(1)，最坏理论 O(e)；调用方负责保证 a,b 已规范化。
    int findEdge(int a, int b) const
    {
        unordered_map<unsigned long long, int>::const_iterator it =
            s->edgePos.find(edgeKey(a, b));
        return it == s->edgePos.end() ? -1 : it->second;
    }

    // 边表容量不足时按 2 倍扩容（均摊 O(1)/次插入）。
    // 先分配新数组并复制前 e 项，成功后才释放旧数组；若 new 失败原 State 不变。
    // 扩容不改变已有边的下标，因此无需修改 edgePos 或 arcs。
    static void growEdges(State& st)
    {
        if (st.e < st.edgeCap) return;
        int newCap = st.edgeCap * 2;
        UndirectedEdge* ne = new UndirectedEdge[newCap];
        for (int i = 0; i < st.e; ++i) ne[i] = st.edges[i];
        delete[] st.edges;
        st.edges = ne;
        st.edgeCap = newCap;
    }

    // ============================ 核心重建算法 ============================
    // 由边表 edges[0..e-1] 重建派生缓存 arcs/start/count，时间 O(n+e)、额外空间 O(n)。
    // 思路与稀疏矩阵 CSR 构造相同：“计数 -> 前缀和 -> 游标填入”：
    //   第一步：清零 count，扫描每条无向边的两个端点各计数一次，得到每个顶点的度；
    //   第二步：对 count 做前缀和得到 start；start[n+1]=2e，即全部有向邻接项个数；
    //   第三步：cur[v] 指向该顶点下一个待填位置，扫描边 i 时把 Arc{v,i} 放到 u 的段内，
    //           把 Arc{u,i} 放到 v 的段内；Arc 只写邻点与边表下标，权值不复制。
    // 输出性质：每个顶点的邻接项连续存放；整个 arcs 恰好 2e 项；start/count 构成索引。
    // 异常安全：扩容先分配成功再替换旧 arcs；cur 是临时数组，最后统一释放。
    static void rebuild(State& st)
    {
        // 第一步：统计每个顶点度数。下标 0 永不使用，从 1 开始。
        for (int v = 1; v <= st.n; ++v) st.count[v] = 0;
        for (int i = 0; i < st.e; ++i)
        {
            ++st.count[st.edges[i].u];
            ++st.count[st.edges[i].v];
        }
        // 扩容 arcs：需要 2e 项；按倍增保证多次重建均摊线性。
        // 必须先 new 成功再 delete 旧数组，否则 bad_alloc 时 State 内指针悬空。
        int need = 2 * st.e;
        if (need > st.arcCap)
        {
            int newCap = st.arcCap * 2;
            while (newCap < need) newCap *= 2;
            Arc* grown = new Arc[newCap];     // allocate first: bad_alloc leaves old cache intact
            delete[] st.arcs;
            st.arcs = grown;
            st.arcCap = newCap;
        }
        // 第二步：前缀和。start[v] 是顶点 v 的起始下标，start[v+1] 是 v 段的结束位置。
        st.start[0] = 0;
        if (st.n >= 1) st.start[1] = 0;
        for (int v = 1; v <= st.n; ++v)
            st.start[v + 1] = st.start[v] + st.count[v];
        // 第三步：cur 为写游标，初始化为各段起点；依次把边 i 的两个方向填入。
        int* cur = new int[st.n + 2];
        for (int v = 1; v <= st.n; ++v) cur[v] = st.start[v];
        for (int i = 0; i < st.e; ++i)
        {
            int u = st.edges[i].u, v = st.edges[i].v;
            st.arcs[cur[u]++] = Arc{v, i};   // u -> v，权值通过 edges[i].weight 取
            st.arcs[cur[v]++] = Arc{u, i};   // v -> u，共享同一条无向边的下标 i
        }
        delete[] cur;
        st.dirty = false;                    // 缓存重新与边表一致
        ++st.rebuildCount;                   // 记录实际重建次数，便于白盒测试与基准
    }

    // 懒重建入口：所有依赖 arcs/start/count 的读操作先调用它。
    // 仅当 dirty==true 才重建；重建后标记“这次是由读触发的”，Adaptive 策略据此
    // 检测“读后马上又写”的交替模式。函数为 const 是因为逻辑上读取不改变图，
    // 只是补齐可变缓存 dirty/arcs，成员 State 通过 shared_ptr 访问。
    void ensureBuilt() const
    {
        if (s->dirty)
        {
            rebuild(*s);
            s->lastRebuildWasRead = true;
        }
    }

    // 所有拓扑变化（新边、删边、clear、buildFromEdges）统一走这里：
    //   1) dirty=true 表示派生缓存过期；
    //   2) version++ 使之前发放的迭代器失效（之后再 next() 将抛 logic_error）；
    //   3) 按策略决定：Eager 当场重建；Lazy 等读；Adaptive 统计读写交替并在命中两次后
    //      永久切到 Eager，之后写操作立即重建，避免运行时读延迟突然抖动。
    // 纯改权不调用本函数，因此不会置脏也不会失效迭代器。
    void invalidateStructure()
    {
        s->dirty = true;
        ++s->version;
        // Eager：拓扑写返回前立即把缓存补齐，使每次写延迟固定为 O(n+e)。
        if (s->policy == RebuildPolicy::Eager)
        {
            rebuild(*s);
            s->lastRebuildWasRead = false;
            return;
        }
        // Adaptive：若上一次重建正好由读触发，说明刚经历了“写->读重建”，
        // 现在又立刻来一次拓扑写，属于读写交替；累计两次后切换为 Eager 并处理本次写。
        if (s->policy == RebuildPolicy::Adaptive)
        {
            if (s->lastRebuildWasRead)
            {
                // Pattern: read rebuilt the cache, then a topology edit came
                // immediately.  After two such alternating cycles, switch to
                // eager rebuilds for predictable per-write latency.
                ++s->alternatingStrikes;
                s->lastRebuildWasRead = false;
                if (s->alternatingStrikes >= 2)
                {
                    s->policy = RebuildPolicy::Eager;
                    rebuild(*s);
                }
            }
        }
    }

    // 深拷贝：分配全新的 State，逐项复制边表并重建哈希与邻接缓存。
    // 不是浅拷贝指针：两个 arrayWGraph 对象之后各自增删边互不影响。
    // 拷贝过程中若分配/赋值抛异常，局部 shared_ptr<State> ns 自动析构清理；
    // 本函数在 s 尚未交换前不改当前对象，因此对拷贝构造也安全。
    // 新 State 的 rebuildCount 从 1 开始（它确实完成了一次初始重建）。
    void copyFrom(const arrayWGraph& other)
    {
        std::shared_ptr<State> ns(new State(other.s->n, other.s->policy));
        ns->edgePos.reserve(other.s->e * 2 + 8);  // 预留足够桶避免拷贝时多次 rehash
        // 按原边表顺序复制，重建 arc 下标时保持同样结构（邻接顺序确定、可重复）。
        for (int i = 0; i < other.s->e; ++i)
        {
            growEdges(*ns);
            const UndirectedEdge& ed = other.s->edges[i];
            ns->edges[ns->e] = ed;
            ns->edgePos[edgeKey(ed.u, ed.v)] = ns->e;
            ++ns->e;
        }
        ns->dirty = true;
        rebuild(*ns);
        s.swap(ns);                 // 提交新 State；旧 State 若被迭代器持有会继续存活
    }

public:
    // 构造函数：numberOfVertices 可为 0（空图合法），负数或非法顶点抛异常。
    // 默认 Lazy，与原实现的懒重建行为兼容；也可显式传 Eager/Adaptive。
    arrayWGraph(int numberOfVertices = 0, RebuildPolicy policy = RebuildPolicy::Lazy)
    {
        if (numberOfVertices < 0)
            throw illegalParameterValue("number of vertices must be >= 0");
        s.reset(new State(numberOfVertices, policy));
    }

    // 兼容旧接口的布尔构造：true=Lazy，false=Eager（不支持用bool表达Adaptive）。
    arrayWGraph(int numberOfVertices, bool useLazyRebuild)
    {
        if (numberOfVertices < 0)
            throw illegalParameterValue("number of vertices must be >= 0");
        s.reset(new State(numberOfVertices,
                          useLazyRebuild ? RebuildPolicy::Lazy : RebuildPolicy::Eager));
    }

    // 拷贝构造：规则三之一，深拷贝到独立 State。
    arrayWGraph(const arrayWGraph<T>& other) { copyFrom(other); }

    // 拷贝赋值：copy-and-swap。
    // 先构造完整临时图 tmp（可能抛异常，此时 *this 完全未改），成功后再交换 State 指针。
    // 交换后 tmp 析构释放旧 State；若旧迭代器仍持有旧 State，则靠 shared_ptr 延寿，
    // 所以“赋值”不会让旧迭代器悬空，它仍可读完旧图快照。
    arrayWGraph<T>& operator=(const arrayWGraph<T>& other)
    {
        if (this != &other)
        {
            arrayWGraph<T> tmp(other);     // build first; may throw safely
            s.swap(tmp.s);                 // old State lives on in tmp/iterators
        }
        return *this;
    }

    // 移动构造/移动赋值：仅转移 shared_ptr，O(1)、noexcept、不分配内存。
    // 被移走的 other 不再保证可查询；它持有的旧 State 若仍有迭代器则继续存活。
    arrayWGraph(arrayWGraph<T>&& other) noexcept : s(std::move(other.s)) {}
    arrayWGraph<T>& operator=(arrayWGraph<T>&& other) noexcept
    {
        if (this != &other) s = std::move(other.s);
        return *this;
    }

    // ============================ graph<T> 规定接口 ============================
    // 以下 12 个虚函数是教材抽象基类要求派生类必须实现的全部接口。
    // 顶点数、逻辑边数、是否有向/带权都是直接读 State 字段，O(1)。
    int numberOfVertices() const { return s->n; }
    int numberOfEdges() const { return s->e; }
    bool directed() const { return false; }
    bool weighted() const { return true; }

    // 判断无序点对 {i,j} 是否有边。
    // 越界/自环直接 false（查询语义不抛异常）；合法时先按当前策略补齐缓存，
    // 再以规范点对查哈希表。虽然哈希本身不依赖 arcs，但先 ensureBuilt 是为了保持
    // “读操作触发懒重建”的对外可观测语义（rebuildsDone/测试/基准）。
    bool existsEdge(int i, int j) const
    {
        if (i < 1 || j < 1 || i > s->n || j > s->n || i == j) return false;
        ensureBuilt();                      // keep lazy read semantics observable
        return findEdge(i < j ? i : j, i < j ? j : i) >= 0;
    }

    // 插入/更新一条无向加权边（官方虚接口）。
    // 所有权约定：只读取 *theEdge 的端点与权值，不保存该指针，也不 delete 它；
    // 调用者若用 new weightedEdge 创建，需自行释放（项目代码用便捷重载避免堆分配）。
    // 流程：
    //   1) 校验端点范围且非自环；
    //   2) 规范化 a<b 并查哈希：已存在 => 仅原地更新 edges[idx].weight，e 不变，
    //      不置 dirty、不递增 version（纯权值变化不是拓扑变化）；
    //   3) 新边 => 必要时扩容边表，写入规范端点和权值，登记哈希下标后 e++，
    //      最后调用 invalidateStructure 统一处理脏标记/版本/重建策略。
    void insertEdge(edge<T>* theEdge)
    {// Official interface: reads *theEdge, does NOT take ownership.
        int v1 = theEdge->vertex1();
        int v2 = theEdge->vertex2();
        checkAllowedEdge(v1, v2);
        T w = theEdge->weight();
        int a = v1 < v2 ? v1 : v2;
        int b = v1 < v2 ? v2 : v1;
        int idx = findEdge(a, b);
        if (idx >= 0)
        {
            // Weight-only update.  Arc stores edgeIndex, so every reader
            // (including already-live iterators) sees edges[idx].weight at once.
            s->edges[idx].weight = w;
            return;
        }
        growEdges(*s);                // 必要时 2 倍扩容；不改变既有 edgeIndex
        int ni = s->e;                // 新边在 edges 中的下标
        s->edges[ni].u = a;
        s->edges[ni].v = b;
        s->edges[ni].weight = w;
        s->edgePos[edgeKey(a, b)] = ni; // 平均 O(1) 登记；插入失败在此前不会改逻辑 e
        ++s->e;                       // 逻辑边数更新，拓扑确实改变
        invalidateStructure();        // version++，按策略置脏或立即重建
    }

    // 项目用零堆分配便捷重载：在栈上临时构造 weightedEdge，再复用官方指针接口。
    // weightedEdge 仅在调用期间存在，insertEdge 只读取它，不保存其地址，安全且无泄漏。
    void insertEdge(int v1, int v2, const T& w)
    {
        weightedEdge<T> e(v1, v2, w);
        insertEdge(&e);
    }

    // 删除无向边 {i,j}（官方虚接口）。
    // 约定：越界/自环/边不存在时静默无操作（不是异常）；成功删除是拓扑变化。
    // 技巧：用 edges 的末尾元素填补被删位置，使有效边表保持前 e 项连续，O(1) 删除；
    // 因为被移动边的下标变了，必须先把它在 edgePos 中的映射改到 idx，再删旧键。
    // 最后递增 version，使所有旧迭代器失效，并按策略处理缓存重建。
    void eraseEdge(int i, int j)
    {
        if (i < 1 || j < 1 || i > s->n || j > s->n || i == j) return;
        int a = i < j ? i : j;
        int b = i < j ? j : i;
        int idx = findEdge(a, b);
        if (idx < 0) return;
        int last = --s->e;
        if (idx != last)
        {
            s->edges[idx] = s->edges[last];
            s->edgePos[edgeKey(s->edges[idx].u, s->edges[idx].v)] = idx;
        }
        s->edgePos.erase(edgeKey(a, b));
        invalidateStructure();
    }

    // 求顶点的度：无向图中入度=出度=度=count[v]。
    // 越界抛 illegalParameterValue；读取前 ensureBuilt 保证 count 与边表一致。
    // 重建后 O(1)，这正是用额外 count 数组缓存度数、而链表需遍历邻接的原因。
    int degree(int theVertex) const
    {
        checkVertex(theVertex);
        ensureBuilt();
        return s->count[theVertex];
    }
    // 无向图：所有边对入度、出度的贡献都是1，故二者都等于度。
    int outDegree(int theVertex) const { return degree(theVertex); }
    int inDegree(int theVertex) const { return degree(theVertex); }

    // ============================ 邻接迭代器 ============================
    // 继承教材 vertexIterator<T>，next() 返回下一个邻点，next(T&) 同时返回权值，
    // 无更多邻接点时返回 0（顶点编号从1开始，0可作哨兵）。调用者按教材约定 delete。
    //
    // 与旧版只存裸 Arc* 不同，这里持有 shared_ptr<State> + 创建时版本号 version：
    //   - 图析构/拷贝赋值后，State 因引用计数仍存活，迭代器可安全读完旧图；
    //   - 同一张图走了拓扑修改，State::version 已增加，checkValid 抛 logic_error，
    //     不会继续访问可能已经重建/重排的旧邻接区间；
    //   - 对已有边纯改权不改 version，next(T&) 每次实时从 edges[edgeIndex] 取值，
    //     所以活迭代器也能读到新权值。
    class myIterator : public vertexIterator<T>
    {
    public:
        // 创建时记录区间 [theCur,theEnd) 与当时的 State 版本号。
        // 这里按值复制 shared_ptr，使迭代器持有一份 State 所有权。
        myIterator(const std::shared_ptr<State>& theState, int theCur, int theEnd)
            : state(theState), version(theState->version), cur(theCur), end(theEnd) {}

        ~myIterator() {}                 // shared_ptr 自动释放对 State 的引用

        // 只返回邻点编号，不带权值；每步 O(1)。
        int next()
        {
            checkValid();
            if (cur >= end) return 0;
            return state->arcs[cur++].to;
        }

        // 返回下一个邻点，同时通过引用参数输出边权（按 Arc 的 edgeIndex 回边表读取）。
        // 注意先取 arcs[cur] 的引用再自增 cur；返回的 to 是结构体拷贝出来的值。
        int next(T& theWeight)
        {
            checkValid();
            if (cur >= end) return 0;
            const Arc& a = state->arcs[cur++];
            theWeight = state->edges[a.edgeIndex].weight;
            return a.to;
        }

    protected:
        std::shared_ptr<State> state;   // 延长 State 生命周期，保证旧快照可读
        unsigned long long version;     // 创建时的拓扑版本，用于检测失效
        int cur;                        // 当前 arcs 位置
        int end;                        // 当前顶点邻接段结束位置（不含）

        // 每次取值前检查版本；拓扑修改后的旧迭代器立即失败（fail-fast）。
        void checkValid() const
        {
            if (version != state->version)
                throw std::logic_error("arrayWGraph iterator invalidated by a topology change");
        }
    };

    // 返回顶点 theVertex 的邻接迭代器（官方接口，调用者负责 delete）。
    // 步骤：顶点校验 -> ensureBuilt 保证 arcs/start/count 是最新的 ->
    // new myIterator，共享当前 State 和版本号，游标覆盖 v 对应弧段。
    // 若遍历期间图发生拓扑修改，旧迭代器下一次 next() 会抛 logic_error。
    vertexIterator<T>* iterator(int theVertex)
    {
        checkVertex(theVertex);
        ensureBuilt();
        return new myIterator(s, s->start[theVertex],
                              s->start[theVertex] + s->count[theVertex]);
    }

    // 按顶点逐行输出邻接表，格式与原教材邻接数组示例兼容：
    //   Vertex v =  to1(w1)  to2(w2) ...
    // 读取前 ensureBuilt；输出顺序由 edges 插入/交换顺序经 rebuild 填入 arcs 后决定。
    void output(ostream& out) const
    {
        ensureBuilt();
        for (int v = 1; v <= s->n; ++v)
        {
            out << "Vertex " << v << " =";
            for (int k = s->start[v]; k < s->start[v] + s->count[v]; ++k)
                out << "  " << s->arcs[k].to
                    << "(" << s->edges[s->arcs[k].edgeIndex].weight << ")";
            out << endl;
        }
    }

    // 理论邻接结构内存估算（字节）：2e 个 Arc（两个 int）+ (n+2) 个 start/count int。
    // 注意：这是结构数组本身的大小，不包含边表 edges、哈希桶/节点、分配器头部等。
    // double 权值下 sizeof(Arc)=8，n=1600,m=3200 得 64016 字节（另有边表 51200 字节）。
    static double adjacencyMemoryBytes(int vertices, int edges)
    {
        return 2.0 * edges * sizeof(Arc) + (vertices + 2) * 2.0 * sizeof(int);
    }

    // 边表理论内存（字节）：e 条 UndirectedEdge{u,v,weight}。
    // 与 adjacencyMemoryBytes 相加得到基准表中的“数组总理论内存”。
    static double edgeListMemoryBytes(int edges)
    {
        return 1.0 * edges * sizeof(UndirectedEdge);
    }

    // ============================ 策略与维护辅助接口（非虚） ============================
    // 显式强制处理待重建缓存：若 dirty 则立即 rebuild；否则什么也不做。
    // 无论是否实际重建，都把 lastRebuildWasRead 清零，因为这是用户显式 flush，
    // 不应被 Adaptive 误判为“读操作触发的重建”。返回值无；用 rebuildsDone 可观察次数。
    void flush()
    {
        if (s->dirty) rebuild(*s);
        s->lastRebuildWasRead = false;     // explicit flush is not a read-triggered rebuild
    }

    // 状态查询（均 O(1)）：实际重建次数 / 当前策略 / 当前是否仍非 Eager。
    int rebuildsDone() const { return s->rebuildCount; }
    RebuildPolicy rebuildPolicy() const { return s->policy; }
    bool lazyRebuildEnabled() const { return s->policy != RebuildPolicy::Eager; }

    // 运行时切换策略：重置 Adaptive 的观察计数与读触发标记；
    // 若切到 Eager 且当前有脏缓存，立即重建一次，使返回后状态与 Eager 不变量一致。
    // 从 Eager 切回 Lazy 不会丢数据：缓存已经是最新的，之后的新写才按 Lazy 延迟。
    void setRebuildPolicy(RebuildPolicy p)
    {
        s->policy = p;
        s->lastRebuildWasRead = false;
        s->alternatingStrikes = 0;
        if (p == RebuildPolicy::Eager && s->dirty) rebuild(*s);
    }

    // 布尔兼容接口：true=>Lazy，false=>Eager；不会切换到 Adaptive。
    void setLazyRebuild(bool enable)
    {
        setRebuildPolicy(enable ? RebuildPolicy::Lazy : RebuildPolicy::Eager);
    }

    // 清空所有边：逻辑边数置0、哈希表清空，然后按当前策略使旧迭代器失效/重建缓存。
    // 顶点数 n 不变，顶点仍存在但度数变为0；若再插入边可继续使用同一对象。
    void clear()
    {
        s->e = 0;
        s->edgePos.clear();
        invalidateStructure();
    }

    // 批量用三组平行数组 (u[i],v[i],w[i]) 替换整张图的边集。
    // 设计思路（为什么不直接逐条调用 insertEdge）：
    //   1) 应用层由坐标生成完全图有 n(n-1)/2 条边，逐条 insert 会反复触发懒重建失效；
    //      这里只构建一次，最后统一 invalidate，最多只重建一次。
    //   2) 使用哈希查重，平均每条 O(1)，整个批次平均 O(cnt)；
    //      输入中的重复点对按出现顺序“后者覆盖前者权值”，与逐条插入语义一致。
    //   3) 强异常安全：先在全新临时图 tmp 中构建（复用同一 n 与策略），全部成功并
    //      处理完拓扑失效后，才把状态指针 swap 给 *this。若中途出现非法端点/自环、
    //      空指针、负数量或内存分配失败，tmp 析构回收，原图与旧迭代器完全不受影响。
    //   4) 保留原 rebuildCount 计数，使累计统计连续；旧迭代器仍持有旧 State 旧快照。
    // 参数约定：cnt>=0；cnt>0 时三个指针均非空；边端点必须合法且不能自环。
    void buildFromEdges(int cnt, const int* u, const int* v, const T* w)
    {// Bulk replace edges. Average O(cnt) thanks to hash duplicate lookup.
     // Strong exception safety: build into a fresh temporary State and commit
     // by swap only after the whole batch succeeded.  Live iterators retain
        // the old State as a safe immutable snapshot.
        if (cnt < 0) throw illegalParameterValue("negative edge count");
        if (cnt > 0 && (u == NULL || v == NULL || w == NULL))
            throw illegalParameterValue("null edge array");
        arrayWGraph<T> tmp(s->n, s->policy);        // 独立 State，原图暂不动
        tmp.s->rebuildCount = s->rebuildCount;      // 延续重建次数统计
        tmp.s->edgePos.reserve(cnt * 2 + 8);        // 预留桶，降低构建中 rehash
        for (int i = 0; i < cnt; ++i)
        {
            checkAllowedEdge(u[i], v[i]);            // 任一条非法都会抛，tmp 自动清理
            int a = u[i] < v[i] ? u[i] : v[i];
            int b = u[i] < v[i] ? v[i] : u[i];
            int idx = -1;
            unordered_map<unsigned long long, int>::const_iterator it =
                tmp.s->edgePos.find(edgeKey(a, b));
            if (it != tmp.s->edgePos.end()) idx = it->second;
            if (idx >= 0)
            {
                tmp.s->edges[idx].weight = w[i];     // 重复边只覆盖权值，不增加边数
            }
            else
            {
                growEdges(*tmp.s);
                int ni = tmp.s->e;
                tmp.s->edges[ni].u = a;
                tmp.s->edges[ni].v = b;
                tmp.s->edges[ni].weight = w[i];
                tmp.s->edgePos[edgeKey(a, b)] = ni;
                ++tmp.s->e;
            }
        }
        tmp.invalidateStructure();  // 只有新图自己失效：Lazy置脏；Eager/Adaptive按策略处理
        s.swap(tmp.s);              // 原子提交；旧 State 由旧迭代器续命或由 tmp 释放
    }
};

// 流输出运算符重载：委托 output()，支持 std::cout << graph。
template <class T>
ostream& operator<<(ostream& out, const arrayWGraph<T>& x)
{
    x.output(out);
    return out;
}

#endif
