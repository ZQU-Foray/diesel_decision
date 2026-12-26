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

        // M3.6 连续多航点 6 m x 1 m 四桩全自动绕桩闭环验收（零碰桩、单趟停机、
        // 动态障碍实时重规划与失定位立即停机）。
        {
            diesel::nav::Costmap slalom_map;
            // 12 m x 8 m @ 0.05 m（240 x 160 格），四周留 1 格边界墙。
            if (!slalom_map.init(240, 160, 0.05, {0.0, 0.0}, &error))
                throw std::runtime_error(error);
            for (int y = 0; y < 160; ++y) {
                for (int x = 0; x < 240; ++x) {
                    const bool border =
                        x == 0 || y == 0 || x == 239 || y == 159;
                    slalom_map.set_cost(x, y,
                                        border ? diesel::nav::kCostLethal
                                               : diesel::nav::kCostFree);
                }
            }
            // 考核表 6 个位置（横向 6 m、纵向 1 m）：起点 (2.5, 1.5)，
            // 4 个转弯标志物半径 0.15 m，终点 (8.5, 6.5)。
            const std::vector<diesel::nav::Vec2> cones = {
                {8.5, 2.5}, {2.5, 3.5}, {8.5, 4.5}, {2.5, 5.5}};
            constexpr double kConeRadius = 0.15;
            for (const auto &c : cones) {
                for (int y = 0; y < 160; ++y) {
                    for (int x = 0; x < 240; ++x) {
                        diesel::nav::Vec2 w{};
                        if (slalom_map.grid_to_world(x, y, &w) &&
                            std::hypot(w.x - c.x, w.y - c.y) <= kConeRadius) {
                            slalom_map.set_cost(x, y, diesel::nav::kCostLethal);
                        }
                    }
                }
            }

            const std::vector<NavigationGoal> slalom_wps = {
                {"map", 8.70, 1.75, 0.0}, {"map", 9.30, 2.50, 0.0},
                {"map", 8.40, 3.20, 0.0}, {"map", 2.40, 2.80, 0.0},
                {"map", 1.70, 3.50, 0.0}, {"map", 2.60, 4.20, 0.0},
                {"map", 8.60, 3.80, 0.0}, {"map", 9.30, 4.50, 0.0},
                {"map", 8.40, 5.20, 0.0}, {"map", 2.40, 4.80, 0.0},
                {"map", 1.70, 5.50, 0.0}, {"map", 2.60, 6.20, 0.0},
                {"map", 8.50, 6.50, 0.0},
            };

            DieselNavigationBackend slalom;
            diesel::nav::NavParams sp;
            sp.engine.robot_radius = 0.32;
            sp.engine.inflation_span = 1.5;
            sp.pursuit.max_linear = 2.5;
            sp.pursuit.max_accel = 6.0;
            if (!slalom.configure(sp, {}) || !slalom.set_map(slalom_map) ||
                !slalom.has_map() || slalom.query_map().width() != 240)
                throw std::runtime_error("slalom backend setup failed");

            diesel::nav::Pose2 pose{2.5, 1.5, 0.0};
            slalom.set_pose(pose, 0);
            RouteOptions opts;
            opts.loop = false;
            opts.waypoint_pass_radius_m = 0.45;
            opts.goal_tolerance_m = 0.18;
            if (!slalom.start_route(slalom_wps, 0, opts) ||
                !slalom.route_active() || slalom.active_path().size() < 5)
                throw std::runtime_error("slalom start_route failed");

            double min_cone_dist = std::numeric_limits<double>::max();
            double max_x = pose.x;
            double min_x = pose.x;
            bool dynamic_injected = false;
            const diesel::nav::Vec2 dyn_obs{5.5, 3.0};
            constexpr double kDynRadius = 0.25;
            double min_dyn_dist = std::numeric_limits<double>::max();

            for (std::uint64_t t = 50; t <= 35000; t += 50) {
                if (!dynamic_injected &&
                    slalom.route_state().current_waypoint >= 3) {
                    // 在第 2 趟直道中央投放临时动态障碍，验证自动绕障重规划。
                    if (!slalom.set_dynamic_obstacles(
                            {{dyn_obs, kDynRadius, 0}}))
                        throw std::runtime_error(
                            "slalom dynamic obstacle inject failed");
                    dynamic_injected = true;
                }
                slalom.set_pose(pose, t);
                slalom.poll_route(t);
                const auto cmd = slalom.command();
                pose.x += cmd.vx * 0.05;
                pose.y += cmd.vy * 0.05;
                max_x = std::max(max_x, pose.x);
                min_x = std::min(min_x, pose.x);
                for (const auto &c : cones) {
                    min_cone_dist = std::min(
                        min_cone_dist, std::hypot(pose.x - c.x, pose.y - c.y));
                }
                if (dynamic_injected) {
                    min_dyn_dist =
                        std::min(min_dyn_dist, std::hypot(pose.x - dyn_obs.x,
                                                          pose.y - dyn_obs.y));
                }
                if (!slalom.route_active()) {
                    break;
                }
            }

            const auto st = slalom.route_state();
            if (st.status != NavigationStatus::Succeeded ||
                st.completed_laps != 1 ||
                st.current_waypoint != slalom_wps.size() ||
                slalom.command().vx != 0.0 || slalom.command().vy != 0.0) {
                throw std::runtime_error(
                    "slalom route did not complete cleanly at finish");
            }
            // 实体车半宽 0.2965 m + 桩半径 0.15 m = 0.4465 m，须全程无碰桩。
            if (min_cone_dist <= 0.45) {
                throw std::runtime_error("slalom hit or grazed a cone: " +
                                         std::to_string(min_cone_dist));
            }
            if (min_dyn_dist <= 0.35) {
                throw std::runtime_error(
                    "slalom collided with dynamic obstacle: " +
                    std::to_string(min_dyn_dist));
            }
            if (!(max_x > 8.6 && min_x < 2.4)) {
                throw std::runtime_error(
                    "slalom trajectory did not wrap outside all cones");
            }
            if (!dynamic_injected || st.replan_count < 1) {
                throw std::runtime_error(
                    "slalom did not trigger dynamic obstacle replan");
            }
            if (st.elapsed_s <= 0.0 || st.elapsed_s > 28.0) {
                throw std::runtime_error("slalom elapsed time out of range: " +
                                         std::to_string(st.elapsed_s));
            }

            // 失定位立即停机（invalidate_pose）与取消路线（cancel_route）验证。
            slalom.set_dynamic_obstacles({});
            slalom.set_pose({2.5, 1.5, 0.0}, 40000);
            RouteOptions loop_opts = opts;
            loop_opts.loop = true;
            if (!slalom.start_route(slalom_wps, 40000, loop_opts))
                throw std::runtime_error("loop route start failed");
            slalom.set_pose({2.5, 1.5, 0.0}, 40050);
            slalom.poll_route(40050);
            if (std::hypot(slalom.command().vx, slalom.command().vy) <= 0.01)
                throw std::runtime_error("loop route produced zero velocity");
            slalom.invalidate_pose();
            if (slalom.command().vx != 0.0 || slalom.command().vy != 0.0)
                throw std::runtime_error(
                    "invalidate_pose did not zero velocity");
            slalom.poll_route(40100);
            if (slalom.route_active() ||
                slalom.route_state().status != NavigationStatus::Failed)
                throw std::runtime_error(
                    "invalidate_pose did not fail-closed active route");
        }
        std::cout << "diesel_backend_test: PASS\n";
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
