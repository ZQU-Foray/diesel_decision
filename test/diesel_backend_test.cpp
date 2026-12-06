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
        DieselNavigationBackend backend;
        if (!backend.set_map(map))
            throw std::runtime_error("map rejected");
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
        backend.set_pose({0.5, 0.5, 0.}, 450);
        if (backend.ready(450) || backend.start({"map", 1.5, 0.5, 0.}, 450))
            throw std::runtime_error("invalid map allowed navigation");
        std::cout << "diesel_backend_test: PASS\n";
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
