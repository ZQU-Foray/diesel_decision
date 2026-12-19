#include "diesel/decision/diesel_navigation_backend.hpp"

#include <cmath>
#include <iostream>
#include <limits>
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
        // 距静态障碍 0.20 m（小于默认车体半径 0.32 m）必须受膨胀层拦截为致死。
        if (!backend.query_map_cost(2.75, 2.55, qcost, qlethal) || !qlethal)
            throw std::runtime_error(
                "inflated radius around static obstacle must be lethal");
        if (!backend.query_map_cost(9.0, 9.0, qcost, qlethal) || !qlethal)
            throw std::runtime_error("out-of-bounds query must be lethal");

        // 动态障碍叠画与清除：叠画后立即致命，传入空列表后静态自由格必须恢复。
        if (!backend.set_dynamic_obstacles({{{1.2, 1.2}, 0.25, 0}}))
            throw std::runtime_error("dynamic obstacle stamping failed");
        if (!backend.query_map_cost(1.2, 1.2, qcost, qlethal) || !qlethal)
            throw std::runtime_error("dynamic obstacle must be lethal");
        if (!backend.set_dynamic_obstacles({}))
            throw std::runtime_error("clearing dynamic obstacles failed");
        if (!backend.query_map_cost(1.2, 1.2, qcost, qlethal) || qlethal ||
            qcost > 1e-6)
            throw std::runtime_error(
                "cleared dynamic obstacle must restore free cell");

        // 运行时隧道开关：开启时可覆盖致死墙，关闭后必须恢复不可通行。
        diesel::nav::NavParams nav_params;
        const std::vector<diesel::nav::RectRegion> regions = {
            {true, 2.2, 2.2, 2.9, 2.9}};
        if (!backend.configure(nav_params, regions))
            throw std::runtime_error("configure with tunnel region failed");
        if (!backend.tunnel_enabled() ||
            !backend.query_map_cost(2.55, 2.55, qcost, qlethal) || qlethal)
            throw std::runtime_error(
                "enabled force_open tunnel must open wall in query map");
        backend.set_tunnel_enabled(false);
        if (backend.tunnel_enabled() ||
            !backend.query_map_cost(2.55, 2.55, qcost, qlethal) || !qlethal)
            throw std::runtime_error(
                "disabled tunnel must restore lethal wall in query map");
        backend.set_tunnel_enabled(true);

        backend.set_pose({0.5, 0.5, 0.}, 0);
        if (!backend.start({"map", 1.5, 0.5, 0.}, 0) ||
            backend.status() != NavigationStatus::Running ||
            backend.current_path().size() < 2)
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
        // 乱序倒退时间戳位姿必须被忽略，NaN 位姿必须立即使定位失效。
        backend.set_pose({0.6, 0.5, 0.}, 500);
        backend.set_pose({0.4, 0.5, 0.}, 100);
        if (!backend.ready(700))
            throw std::runtime_error(
                "out-of-order old pose regressed pose timestamp");
        backend.set_pose({std::numeric_limits<double>::quiet_NaN(), 0.5, 0.},
                         510);
        if (backend.ready(510))
            throw std::runtime_error("NaN pose must fail-closed ready()");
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
