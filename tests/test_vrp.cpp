// tests/test_vrp.cpp -- CVRP instance reading and Clarke-Wright savings
// feasibility checks on the demo and on random instances.

#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "route/vrp.hpp"
#include "test_util.hpp"

using namespace route;

static void test_vrp_demo() {
    const Instance inst = load_instance(std::string(ROUTE_SOURCE_DIR) + "/instances/vrp_demo6.vrp");
    CHECK(inst.is_vrp());
    CHECK_EQ(inst.n, 6);
    CHECK_EQ(inst.capacity, 10);
    CHECK_EQ(inst.vehicles, 3);
    CHECK_EQ(inst.demand[1], 0);
    CHECK_EQ(inst.demand[2], 4);

    const arrayWGraph<long long> g = build_graph(inst);
    const VrpResult r = vrp_savings(g, inst.demand, inst.capacity);
    CHECK(r.feasible);

    long long cost = 0;
    std::string why;
    CHECK(validate_vrp(g, inst.demand, inst.capacity, r.routes, &cost, &why));
    CHECK_EQ(cost, r.cost);
    CHECK_EQ(r.vehicles_used, static_cast<int>(r.routes.size()));
    CHECK(r.vehicles_used <= inst.vehicles);
    CHECK(r.routes.size() >= 1);

    std::cout << "  vrp_demo6: routes=" << r.vehicles_used << " cost=" << r.cost << "\n";
    for (const auto& rt : r.routes) {
        std::cout << "    ";
        for (int v : rt) std::cout << v << ' ';
        std::cout << "\n";
    }
}

static void test_vrp_validation_rejects_bad_routes() {
    const Instance inst = load_instance(std::string(ROUTE_SOURCE_DIR) + "/instances/vrp_demo6.vrp");
    const arrayWGraph<long long> g = build_graph(inst);
    // route that exceeds capacity: all 5 customers (sum 20 > 10)
    std::vector<std::vector<int>> bad = {{1, 2, 3, 4, 5, 6, 1}};
    long long cost = 0;
    std::string why;
    CHECK(!validate_vrp(g, inst.demand, inst.capacity, bad, &cost, &why));
    CHECK(!why.empty());
    // route missing a customer
    std::vector<std::vector<int>> bad2 = {{1, 2, 1}, {1, 3, 1}, {1, 4, 1}, {1, 5, 1}};
    CHECK(!validate_vrp(g, inst.demand, inst.capacity, bad2, &cost, &why));
}

static void test_vrp_random() {
    for (int seed = 1; seed <= 30; ++seed) {
        std::mt19937 rng(static_cast<unsigned>(seed));
        const int n = 4 + static_cast<int>(rng() % 6);  // 4..9 vertices
        Instance inst;
        inst.name = "rand_vrp";
        inst.type = "CVRP";
        inst.n = n;
        inst.capacity = 12 + static_cast<long long>(rng() % 12);
        inst.vehicles = n - 1;
        inst.x.assign(n + 1, 0);
        inst.y.assign(n + 1, 0);
        inst.demand.assign(n + 1, 0);
        for (int i = 1; i <= n; ++i) {
            inst.x[i] = static_cast<long long>(rng() % 60);
            inst.y[i] = static_cast<long long>(rng() % 60);
        }
        for (int i = 2; i <= n; ++i) inst.demand[i] = 1 + static_cast<long long>(rng() % 8);
        inst.d.assign(n + 1, std::vector<long long>(n + 1, 0));
        for (int i = 1; i <= n; ++i)
            for (int j = 1; j <= n; ++j)
                if (i != j) {
                    const double dx = static_cast<double>(inst.x[i] - inst.x[j]);
                    const double dy = static_cast<double>(inst.y[i] - inst.y[j]);
                    inst.d[i][j] = static_cast<long long>(std::llround(std::sqrt(dx * dx + dy * dy)));
                }

        const arrayWGraph<long long> g = build_graph(inst);
        const VrpResult r = vrp_savings(g, inst.demand, inst.capacity);
        CHECK(r.feasible);
        long long cost = 0;
        std::string why;
        CHECK(validate_vrp(g, inst.demand, inst.capacity, r.routes, &cost, &why));
        CHECK_EQ(cost, r.cost);
        CHECK_EQ(r.vehicles_used, static_cast<int>(r.routes.size()));
    }
}

int main() {
    test_vrp_demo();
    test_vrp_validation_rejects_bad_routes();
    test_vrp_random();
    if (test_failures) {
        std::cerr << "test_vrp: " << test_failures << " failure(s)\n";
        return 1;
    }
    std::cout << "test_vrp: all OK\n";
    return 0;
}
