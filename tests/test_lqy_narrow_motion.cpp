// Copyright 2026 Sentry Navigation Contributors
// Licensed under the Apache License, Version 2.0.
// Simplified 20 Hz holonomic model, no ROS or hardware. Replan every 7 ticks.
// Test the real PID, sweep, pursuit selection and velocity envelope with
// ideal localization and an axis-limited acceleration model.
#include <cassert>
#include <iostream>

#include "lqy_nav2_plugins/planners/lqy_clearance_grid.hpp"
#include "lqy_omni_pid_pursuit_controller/lqy_pid.hpp"
using lqy_nav2_plugins::ClearanceGrid;
using P = ClearanceGrid::Point;
int main() {
  PID test;
  test.output_min = -2.;
  test.output_max = 2.;
  test.kp = 1.;
  assert(test.calculate(1., .05, 1.) == 1.);
  test.kp = .5;
  assert(test.calculate(1., .05, 1.) == .5);
  test.output_max = .25;
  assert(test.calculate(1., .05, 1.) == .25);
  test.reset();
  test.kp = 0.;
  test.ki = 1.;
  assert(test.calculate(10., .05, .1) == .1);
  assert(test.calculate(-10., .05, .1) == -.1);
  constexpr int width = 90, height = 70;
  for (bool turn : {false, true})
    for (double r : {.30, .32})
      for (double offset : {-.27, -.15, 0., .15, .27}) {
        std::vector<unsigned char> map(width * height, 254);
        for (int y = 0; y < height; ++y)
          for (int x = 0; x < width; ++x) {
            if (x < 18 || (y >= 15 && y < 29 && (!turn || x < 62)) ||
                (turn && x >= 48 && x < 62 && y >= 15))
              map[y * width + x] = 200;
          }
        auto make = [&](int scale) {
          std::vector<unsigned char> m(width * height * scale * scale);
          for (int y = 0; y < height * scale; ++y)
            for (int x = 0; x < width * scale; ++x)
              m[y * width * scale + x] = map[(y / scale) * width + x / scale];
          return ClearanceGrid(width * scale, height * scale, .05 / scale,
                               m.data(), r + .02);
        };
        const auto global = make(1), local = make(2);
        P p{.411, 1.1 + offset}, goal = turn ? P{2.75, 2.98} : P{3.95, 1.1};
        double vx = 0, vy = 0;
        constexpr double dt = .05;
        PID pid;
        pid.kp = 4.;
        pid.output_min = -1.5;
        pid.output_max = 1.5;
        std::vector<P> path;
        double maxerr = 0;
        int tick = 0;
        for (; tick < 1200; ++tick) {
          if (std::hypot(goal.x - p.x, goal.y - p.y) < .20) break;
          if (tick % 7 == 0) {
            path = global.plan(p, goal, 3.);
            if (path.empty()) break;
          }
          auto dist = [&](P a) { return std::hypot(a.x - p.x, a.y - p.y); };
          auto it = std::min_element(path.begin(), path.end(), [&](P a, P b) {
            return dist(a) < dist(b);
          });
          double v = std::hypot(vx, vy), w = 0, a = 0;
          const double stop = .2 * v + v * v / 2.4;
          if (!v || local.ray(p, std::atan2(vy, vx), stop).distance >= stop) {
            for (double l = .40; l >= .05; l *= .5) {
              auto k = std::find_if(it, path.end(),
                                    [&](P q) { return dist(q) >= l; });
              P carrot;
              if (k == path.end())
                carrot = goal;
              else if (k == it)
                carrot = *k;
              else {
                auto before = *(k - 1);
                auto after = *k;
                for (int j = 0; j < 22; ++j) {
                  P mid{.5 * (before.x + after.x), .5 * (before.y + after.y)};
                  if (dist(mid) < l)
                    before = mid;
                  else
                    after = mid;
                }
                carrot = after;
              }
              a = std::atan2(carrot.y - p.y, carrot.x - p.x);
              const auto ray = local.ray(p, a, 1.5);
              if (local.canPursue(p, a, dist(carrot), l, .007, ray)) {
                const double request =
                    std::max(0., pid.calculate(dist(carrot), dt, 1.));
                const double approach =
                    std::max(.30, request * std::min(1., dist(goal)));
                w = std::min(
                    {.40, request, approach,
                     lqy_nav2_plugins::brakingSpeed(
                         std::min(ray.distance, dist(goal) - .15), 1.2, .2)});
                break;
              }
            }
          }
          const auto next = [&](double u, double target) {
            const double d = std::abs(target) > std::abs(u) ? .8 : 1.2;
            return u + std::clamp(target - u, -d * dt, d * dt);
          };
          vx = next(vx, w * std::cos(a));
          vy = next(vy, w * std::sin(a));
          const auto travel = std::hypot(vx, vy) * dt;
          assert(local.ray(p, std::atan2(vy, vx), travel + 1e-8).distance >
                 travel);
          p.x += vx * dt;
          p.y += vy * dt;
          if (p.x > 1.1 && p.x < 2.26)
            maxerr = std::max(maxerr, std::abs(p.y - 1.1));
        }
        assert(std::hypot(goal.x - p.x, goal.y - p.y) < .20);
        std::cout << (turn ? "bend " : "straight ") << "diameter=" << 2 * r
                  << " reached="
                  << (std::hypot(goal.x - p.x, goal.y - p.y) < .20)
                  << " t=" << dt * tick << " max midline error=" << maxerr
                  << " last position=" << p.x << "," << p.y << "\n";
      }
}
