// routeopt -- command line front-end of the Logistics Route Optimization
// System (Data Structures and Algorithms discussion project).
//
// Commands:
//   routeopt info  --input <file>
//   routeopt tsp   --input <file> --algo <dp|brute|nn|2opt>
//   routeopt vrp   --input <file>
//   routeopt cycle --input <edge list file: one "u v" per line>

#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "route/instance.hpp"
#include "route/tsp.hpp"
#include "route/vrp.hpp"
#include "arrayGraph.h"
#include "arrayWGraph.h"

#ifdef _WIN32
#include <windows.h>
#include <shellapi.h>
#endif

using namespace route;

static void usage(const char*) {
    std::cout <<
        "routeopt -- Logistics Route Optimization System\n"
        "\n"
        "用法:\n"
        "  routeopt info  --input <file>                   读实例并打印图的概况\n"
        "  routeopt tsp   --input <file> --algo <dp|brute|nn|2opt>\n"
        "  routeopt vrp   --input <file>                   CVRP: Clarke-Wright 节约法 + 2-opt\n"
        "  routeopt cycle --input <file>                   无向图边表 (每行 u v)，调用 graph::cycle()\n"
        "\n"
        "算法说明:\n"
        "  dp    Held-Karp 状态压缩 DP（精确，n <= 20）\n"
        "  brute 全排列（精确，n <= 10，用于对拍）\n"
        "  nn    最近邻\n"
        "  2opt  最近邻 + 2-opt 局部搜索\n"
        "  (单独写 --algo 时省略默认: n<=20 用 dp, 否则 2opt)\n";
}

static void print_tour(const std::vector<int>& t) {
    for (std::size_t i = 0; i < t.size(); ++i) {
        if (i) std::cout << " -> ";
        std::cout << t[i];
    }
    // A TSP tour is open (the closing edge is implicit); a CVRP route is
    // already closed (it starts and ends with the depot).
    if (!t.empty() && (t.size() < 2 || t.front() != t.back()))
        std::cout << " -> " << t.front();
    std::cout << '\n';
}

static int cmd_info(const std::string& input) {
    Instance inst = load_instance(input);
    arrayWGraph<long long> g = build_graph(inst);
    std::cout << "实例 : " << inst.name << "   (TYPE " << inst.type << ", " << inst.n << " 个顶点)\n";
    std::cout << "图   : arrayWGraph<long long> (邻接数组)  顶点 " << g.numberOfVertices()
              << "  边 " << g.numberOfEdges() << "  weighted=" << g.weighted()
              << "  directed=" << g.directed() << '\n';
    long long degSum = 0;
    for (int i = 1; i <= inst.n; ++i) degSum += g.degree(i);
    std::cout << "度数 : 和 = " << degSum << " = 2e = " << 2 * g.numberOfEdges() << '\n';
    if (inst.is_vrp()) {
        long long total = 0;
        for (int i = 2; i <= inst.n; ++i) total += inst.demand[i];
        std::cout << "CVRP : 车辆 " << inst.vehicles << "  容量 " << inst.capacity
                  << "  总需求 " << total << '\n';
    }
    std::cout << "样例边: ";
    int printed = 0;
    for (int i = 1; i <= inst.n && printed < 6; ++i)
        for (const auto& a : g.neighbors(i)) {
            if (i < a.to) {
                std::cout << '(' << i << "," << a.to << ")=" << a.w << ' ';
                if (++printed >= 6) break;
            }
        }
    std::cout << "\n";
    return 0;
}

static int cmd_tsp(const std::string& input, const std::string& algoIn) {
    Instance inst = load_instance(input);
    arrayWGraph<long long> g = build_graph(inst);
    const int n = g.numberOfVertices();

    std::string algo = algoIn;
    if (algo.empty()) algo = (n <= 20) ? "dp" : "2opt";

    TspResult res;
    if (algo == "dp") res = tsp_held_karp(g);
    else if (algo == "brute") res = tsp_brute_force(g);
    else if (algo == "nn") res = tsp_nearest_neighbor(g);
    else if (algo == "2opt") res = tsp_two_opt(g);
    else throw std::invalid_argument("unknown --algo: " + algo + " (dp|brute|nn|2opt)");

    const long long check = tour_length(g, res.tour);
    std::cout << "实例   : " << inst.name << "  (TSP, " << n << " 个顶点)\n";
    std::cout << "算法   : " << res.algorithm
              << (res.exact ? "  [精确]" : "  [启发式, 不保证最优]") << '\n';
    std::cout << "路线   : ";
    print_tour(res.tour);
    std::cout << "总里程 : " << res.cost << "   (独立重算 = " << check << ")\n";
    std::cout << "耗时   : " << res.elapsed_ms << " ms\n";
    if (check != res.cost) { std::cerr << "internal error: cost mismatch\n"; return 3; }
    return 0;
}

static int cmd_vrp(const std::string& input) {
    Instance inst = load_instance(input);
    if (!inst.is_vrp()) throw std::runtime_error("vrp needs an instance with TYPE: CVRP");
    arrayWGraph<long long> g = build_graph(inst);
    VrpResult res = vrp_savings(g, inst.demand, inst.capacity);

    std::cout << "实例   : " << inst.name << "  (CVRP, " << inst.n << " 个顶点, "
              << inst.vehicles << " 辆车, 容量 " << inst.capacity << ")\n";
    std::cout << "算法   : Clarke-Wright 节约法 + 每条路线 2-opt  [启发式]\n";
    for (std::size_t k = 0; k < res.routes.size(); ++k) {
        const auto& r = res.routes[k];
        long long load = 0, len = 0;
        for (std::size_t i = 1; i + 1 < r.size(); ++i) load += inst.demand[r[i]];
        for (std::size_t i = 0; i + 1 < r.size(); ++i) {
            long long w = 0;
            g.getWeight(r[i], r[i + 1], w);
            len += w;
        }
        std::cout << "  车 " << (k + 1) << ": ";
        print_tour(r);
        std::cout << "      载重 " << load << "/" << inst.capacity << "  里程 " << len << '\n';
    }
    std::cout << "使用车辆 : " << res.vehicles_used << " / " << inst.vehicles << '\n';
    std::cout << "总里程   : " << res.cost << '\n';
    std::cout << "可行性   : " << (res.feasible ? "通过 (每个客户一次, 不超载, 从仓库出发并返回)" : res.note) << '\n';
    if (res.vehicles_used > inst.vehicles)
        std::cout << "注意     : 使用的车辆数超过了实例上限 VEHICLES\n";
    return res.feasible ? 0 : 4;
}

static int cmd_cycle(const std::string& input) {
    std::ifstream in = open_input(input);
    if (!in) throw std::runtime_error("cannot open edge list: " + input);
    std::vector<std::pair<int, int>> edges;
    int maxV = 0;
    std::string line;
    while (std::getline(in, line)) {
        const auto hash = line.find('#');
        if (hash != std::string::npos) line = line.substr(0, hash);
        std::istringstream ss(line);
        int a = 0, b = 0;
        if (!(ss >> a >> b)) continue;
        edges.push_back({a, b});
        maxV = std::max(maxV, std::max(a, b));
    }
    arrayGraph g(maxV);
    for (auto& e : edges) {
        unweightedEdge<bool> ed(e.first, e.second);
        g.insertEdge(&ed);
    }
    std::cout << "arrayGraph  n=" << g.numberOfVertices() << "  e=" << g.numberOfEdges() << '\n';
    std::cout << "graph::cycle() -> " << (g.cycle() ? "true (有环)" : "false (无环)") << '\n';
    return 0;
}

// On Windows argv[] from main() is in the ANSI code page, which garbles a
// UTF-8 path containing Chinese characters.  Read the UTF-16 command line
// directly and convert every argument to UTF-8 instead.
static std::vector<std::string> argument_list(int argc, char** argv) {
#ifdef _WIN32
    std::vector<std::string> out;
    int n = 0;
    LPWSTR* w = CommandLineToArgvW(GetCommandLineW(), &n);
    if (w) {
        out.reserve(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) out.push_back(wide_to_utf8(w[i]));
        LocalFree(w);
    }
    if (!out.empty()) return out;
#endif
    return std::vector<std::string>(argv, argv + argc);
}

int main(int argc, char** argv) {
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif
    const std::vector<std::string> args = argument_list(argc, argv);
    if (args.size() < 2) { usage(args.empty() ? "routeopt" : args[0].c_str()); return 1; }
    const std::string cmd = args[1];
    if (cmd == "-h" || cmd == "--help" || cmd == "help") { usage(args[0].c_str()); return 0; }

    std::string input, algo;
    for (std::size_t i = 2; i < args.size(); ++i) {
        const std::string a = args[i];
        if (a == "--input" && i + 1 < args.size()) input = args[++i];
        else if (a == "--algo" && i + 1 < args.size()) algo = args[++i];
    }
    if (input.empty()) { std::cerr << "error: --input <file> is required\n"; return 1; }

    try {
        if (cmd == "info") return cmd_info(input);
        if (cmd == "tsp") return cmd_tsp(input, algo);
        if (cmd == "vrp") return cmd_vrp(input);
        if (cmd == "cycle") return cmd_cycle(input);
        std::cerr << "unknown command: " << cmd << "\n";
        usage(args[0].c_str());
        return 1;
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 2;
    }
}
