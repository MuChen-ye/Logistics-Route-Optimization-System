// route/instance.hpp -- read a TSP / CVRP instance and turn it into the
// weighted undirected graph of the project (arrayWGraph<long long>).
//
// Supported format (TSPLIB-like, line oriented):
//
//   NAME: demo
//   TYPE: TSP | CVRP
//   DIMENSION: n
//   EDGE_WEIGHT_TYPE: EUC_2D
//   [VEHICLES: k]        (CVRP)
//   [CAPACITY: Q]        (CVRP)
//   NODE_COORD_SECTION
//   1 x1 y1
//   ...
//   [DEMAND_SECTION]
//   1 0
//   ...
//   [DEPOT_SECTION]
//   1
//   -1
//   EOF
//
// Distances are the TSPLIB EUC_2D ones: round(sqrt(dx^2 + dy^2)) to the
// nearest integer.  Vertices are numbered 1..n, vertex 1 is the depot.

#ifndef ROUTE_INSTANCE_HPP
#define ROUTE_INSTANCE_HPP

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include "../arrayWGraph.h"

namespace route {

#ifdef _WIN32
// On Windows a narrow std::string path is interpreted in the ANSI code page
// (GBK here), so a UTF-8 path such as ".../DeepSeek本地/..." fails.  Convert
// explicitly to UTF-16 and go through std::filesystem::path.
inline std::wstring utf8_to_wide(const std::string& s) {
    if (s.empty()) return std::wstring();
    const int n = ::MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
    std::wstring w(static_cast<std::size_t>(n), L'\0');
    ::MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), w.data(), n);
    return w;
}

inline std::string wide_to_utf8(const std::wstring& w) {
    if (w.empty()) return std::string();
    const int n = ::WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
    std::string s(static_cast<std::size_t>(n), '\0');
    ::WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), s.data(), n, nullptr, nullptr);
    return s;
}
#endif

inline std::ifstream open_input(const std::string& path) {
#ifdef _WIN32
    return std::ifstream(std::filesystem::path(utf8_to_wide(path)));
#else
    return std::ifstream(path);
#endif
}

struct Instance {
    std::string name;
    std::string type;                    // "TSP" or "CVRP"
    int n = 0;                           // vertices, including the depot (vertex 1)
    int vehicles = 1;
    long long capacity = 0;
    std::vector<long long> x, y;         // 1-based coordinates
    std::vector<long long> demand;       // 1-based; demand[1] == 0
    std::vector<std::vector<long long>> d;  // (n+1) x (n+1) distance matrix

    bool is_vrp() const { return type == "CVRP"; }
};

inline std::string trim_copy(const std::string& s) {
    const char* ws = " \t\r\n";
    std::size_t b = s.find_first_not_of(ws);
    if (b == std::string::npos) return "";
    std::size_t e = s.find_last_not_of(ws);
    return s.substr(b, e - b + 1);
}

inline std::string upper_copy(std::string s) {
    for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

inline Instance load_instance(const std::string& path) {
    std::ifstream in = open_input(path);
    if (!in) throw std::runtime_error("cannot open instance file: " + path);

    Instance inst;
    enum Section { NONE, NODE_COORD, DEMAND, DEPOT } sec = NONE;
    int declared_dim = -1;
    std::string weight_type = "EUC_2D";
    std::vector<std::pair<int, std::pair<long long, long long>>> coords;
    std::vector<std::pair<int, long long>> demands;

    std::string line;
    while (std::getline(in, line)) {
        std::string t = trim_copy(line);
        if (t.empty()) continue;
        std::string u = upper_copy(t);

        if (u == "NODE_COORD_SECTION") { sec = NODE_COORD; continue; }
        if (u == "DEMAND_SECTION") { sec = DEMAND; continue; }
        if (u == "DEPOT_SECTION") { sec = DEPOT; continue; }
        if (u == "EOF") break;

        if (sec == NONE) {
            auto p = t.find(':');
            if (p != std::string::npos) {
                std::string k = upper_copy(trim_copy(t.substr(0, p)));
                std::string v = trim_copy(t.substr(p + 1));
                if (k == "NAME") inst.name = v;
                else if (k == "TYPE") inst.type = upper_copy(v);
                else if (k == "DIMENSION") declared_dim = std::stoi(v);
                else if (k == "VEHICLES") inst.vehicles = std::stoi(v);
                else if (k == "CAPACITY") inst.capacity = std::stoll(v);
                else if (k == "EDGE_WEIGHT_TYPE") weight_type = upper_copy(v);
            }
            continue;
        }

        std::istringstream ss(t);
        if (sec == NODE_COORD) {
            int id; long long xx, yy;
            if (!(ss >> id >> xx >> yy))
                throw std::runtime_error("bad NODE_COORD_SECTION line: " + t);
            coords.push_back({id, {xx, yy}});
        } else if (sec == DEMAND) {
            int id; long long q;
            if (!(ss >> id >> q))
                throw std::runtime_error("bad DEMAND_SECTION line: " + t);
            demands.push_back({id, q});
        } else if (sec == DEPOT) {
            int id;
            while (ss >> id) {
                if (id == -1) break;
                if (id != 1) throw std::runtime_error("only depot 1 is supported");
            }
        }
    }

    if (declared_dim <= 0) throw std::runtime_error("instance has no DIMENSION");
    if (weight_type != "EUC_2D")
        throw std::runtime_error("unsupported EDGE_WEIGHT_TYPE: " + weight_type);
    if (inst.type.empty()) inst.type = "TSP";
    if (inst.type != "TSP" && inst.type != "CVRP")
        throw std::runtime_error("unsupported TYPE: " + inst.type);

    inst.n = declared_dim;
    inst.x.assign(inst.n + 1, 0);
    inst.y.assign(inst.n + 1, 0);
    inst.demand.assign(inst.n + 1, 0);
    std::vector<char> has(inst.n + 1, 0);

    for (const auto& c : coords) {
        int id = c.first;
        if (id < 1 || id > inst.n) throw std::runtime_error("node id out of range");
        inst.x[id] = c.second.first;
        inst.y[id] = c.second.second;
        has[id] = 1;
    }
    for (int i = 1; i <= inst.n; ++i)
        if (!has[i]) throw std::runtime_error("missing coordinates for node " + std::to_string(i));

    for (const auto& q : demands) {
        if (q.first < 1 || q.first > inst.n) throw std::runtime_error("demand id out of range");
        inst.demand[q.first] = q.second;
    }

    inst.d.assign(inst.n + 1, std::vector<long long>(inst.n + 1, 0));
    for (int i = 1; i <= inst.n; ++i)
        for (int j = 1; j <= inst.n; ++j) {
            if (i == j) { inst.d[i][j] = 0; continue; }
            double dx = static_cast<double>(inst.x[i] - inst.x[j]);
            double dy = static_cast<double>(inst.y[i] - inst.y[j]);
            inst.d[i][j] = static_cast<long long>(std::llround(std::sqrt(dx * dx + dy * dy)));
        }

    if (inst.is_vrp()) {
        if (inst.capacity <= 0) throw std::runtime_error("CVRP instance needs CAPACITY > 0");
        if (inst.vehicles < 1) throw std::runtime_error("CVRP instance needs VEHICLES >= 1");
        if (inst.demand[1] != 0) throw std::runtime_error("depot demand must be 0");
        long long total = 0;
        for (int i = 2; i <= inst.n; ++i) total += inst.demand[i];
        if (total > inst.capacity * inst.vehicles)
            throw std::runtime_error("total demand exceeds VEHICLES * CAPACITY");
    } else {
        if (inst.n < 2) throw std::runtime_error("TSP instance needs at least 2 vertices");
    }
    return inst;
}

// Build the complete weighted undirected graph of the instance.
// Vertex numbers of the graph are 1..n (the same as in the file).
// noEdge == -1 because a distance may legitimately be 0 (duplicate point).
inline arrayWGraph<long long> build_graph(const Instance& inst) {
    arrayWGraph<long long> g(inst.n, -1);
    for (int i = 1; i <= inst.n; ++i)
        for (int j = i + 1; j <= inst.n; ++j) {
            weightedEdge<long long> e(i, j, inst.d[i][j]);
            g.insertEdge(&e);
        }
    return g;
}

} // namespace route

#endif // ROUTE_INSTANCE_HPP
