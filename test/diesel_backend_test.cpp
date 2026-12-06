#include "diesel/decision/diesel_navigation_backend.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace diesel::decision;

int main()
{
    try {
        diesel::nav::Costmap map;
        std::string error;
        if (!map.init(40, 40, 0.1, {0., 0.}, &error))
            throw std::runtime_error(error);
        for (int y = 0; y < 40; ++y)
            for (int x = 0; x < 40; ++x)
                map.set_cost(x, y, diesel::nav::kCostFree);
        map.set_cost(25, 25, diesel::nav::kCostLethal);
        DieselNavigationBackend backend;
        if (!backend.set_map(map))
            throw std::runtime_error("map rejected");
        double qcost = 1.0;
        bool qlethal = true;
        if (!backend.query_map_cost(0.5, 0.5, qcost, qlethal) || qlethal ||
            qcost > 1e-6)
            throw std::runtime_error("free cell cost query failed");
        if (!backend.query_map_cost(2.55, 2.55, qcost, qlethal) || !qlethal)
            throw std::runtime_error("lethal cell cost query failed");
        if (!backend.query_map_cost(9.0, 9.0, qcost, qlethal) || !qlethal)
            throw std::runtime_error("out-of-bounds query must be lethal");
        backend.set_pose({0.5, 0.5, 0.}, 0);
        if (!backend.start({"map", 1.5, 0.5, 0.}, 0) ||
            backend.status() != NavigationStatus::Running)
            throw std::runtime_error("valid goal rejected");
        backend.set_pose({0.5, 0.5, 0.}, 50);
        backend.poll(50);
        if (!(backend.command().vx > 0.))
            throw std::runtime_error("controller did not produce motion");
        // 运行中收到地图重发不应粗暴取消正在执行的导航。
        if (backend.set_map(map) ||
            backend.status() != NavigationStatus::Running)
            throw std::runtime_error("running map republish canceled goal");
        backend.cancel(50);
        if (backend.status() != NavigationStatus::Canceled ||
            backend.command().vx != 0. || backend.command().vy != 0.)
            throw std::runtime_error("cancel did not stop motion");
        if (backend.start({"odom", 1.5, 0.5, 0.}, 50))
            throw std::runtime_error("wrong frame accepted");
        if (!backend.start({"map", 1.5, 0.5, 0.}, 50))
            throw std::runtime_error("new goal after cancel rejected");
        backend.poll(400);
        if (backend.status() != NavigationStatus::Failed ||
            backend.command().vx != 0.)
            throw std::runtime_error("stale pose did not stop motion");
        backend.invalidate_map();
        if (backend.query_map_cost(0.5, 0.5, qcost, qlethal))
            throw std::runtime_error("invalidated map must not report cost");
        backend.set_pose({0.5, 0.5, 0.}, 450);
        if (backend.ready(450) || backend.start({"map", 1.5, 0.5, 0.}, 450))
            throw std::runtime_error("invalid map allowed navigation");
        std::cout << "diesel_backend_test: PASS\n";
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
