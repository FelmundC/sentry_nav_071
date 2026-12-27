// Copyright 2026 Sentry Navigation Contributors
// Licensed under the Apache License, Version 2.0.
#include "lqy_nav2_plugins/planners/lqy_clearance_grid.hpp"
#include <cassert>
#include <chrono>
#include <fstream>
#include <iostream>

using lqy_nav2_plugins::ClearanceGrid;

int main(int argc, char ** argv)
{
  constexpr int w = 80, h = 50;
  std::vector<unsigned char> costs(w * h);
  const auto corridor = [&](int rows, double radius) {
      std::fill(costs.begin(), costs.end(), static_cast<unsigned char>(0));
      for (int x = 0; x < w; ++x) {
        costs[10 * w + x] = 254;
        costs[(11 + rows) * w + x] = 255;
        for (int y = 11; y < 11 + rows; ++y) {
          costs[y * w + x] = 205;  // the entire corridor is within soft inflation
        }
      }
      return ClearanceGrid(w, h, .05, costs.data(), radius + .02);
    };
  for (const double radius : {.30, .32}) {
    auto grid = corridor(14, radius);  // 70 cm, centre at y=.900 on a cell boundary
    auto path = grid.plan({.52, .90}, {3.33, .90}, 3.);
    assert(!path.empty());
    assert(path.front().x == .52 && path.back().x == 3.33);
    for (auto p : path) {assert(std::abs(p.y - .90) < 1.e-8);}
    assert(grid.ray({.52, .90}, 0., 2.8).distance == 2.8);
    assert(grid.ray({.52, .90}, std::atan(1.) * 2., .20).distance <= .031);
    assert(grid.plan({.52, .86}, {3.33, .90}, 3.).empty());
    assert(grid.plan({.10, .90}, {3.33, .90}, 3.).empty());
    assert(corridor(12, radius).plan({.52, .85}, {3.33, .85}, 3.).empty());
  }
  // Narrow entrance from an open room. Place true 253 cells at the inner
  // inflation boundary, leaving two legal rows with a centreline between.
  auto aisle = corridor(14, .30);
  for (int x = 0; x < w; ++x) {
    for (int y = 0; y < h; ++y) {
      if (x < 22 || x > 62) {costs[y * w + x] = 0;}
      else if (y < 11 || y >= 25) {costs[y * w + x] = 254;}
      else if (y != 17 && y != 18) {costs[y * w + x] = 253;}
    }
  }
  aisle = ClearanceGrid(w, h, .05, costs.data(), .32);
  auto crossing = aisle.plan({.42, 1.37}, {3.60, .73}, 3.);
  assert(!crossing.empty());
  for (auto p : crossing) {
    if (p.x > 1.3 && p.x < 2.9) {assert(std::abs(p.y - .90) < 1e-8);}
  }
  // Local 2.5 cm grid, 28 free cells with soft inflation on both sides.
  std::fill(costs.begin(), costs.end(), static_cast<unsigned char>(200));
  for (int x = 0; x < w; ++x) {
    costs[9 * w + x] = costs[38 * w + x] = 254;
  }
  ClearanceGrid local(w, h, .025, costs.data(), .34);
  assert(local.ray({.40, .60}, 0., 1.2).distance == 1.2);
  assert(local.ray({.40, .60}, .1, 1.2).distance < .11);
  assert(!local.plan({.40, .60}, {1.60, .60}, 3.).empty());
  assert(corridor(13, .32).plan({.52, .875}, {3.33, .875}, 3.).empty());
  assert(!corridor(16, .32).plan({.52, .95}, {3.33, .95}, 3.).empty());
  std::fill(costs.begin(), costs.end(), static_cast<unsigned char>(0));
  for (int x = 11; x < 60; ++x) {costs[20 * w + x] = 210;}
  auto route = ClearanceGrid(w, h, .05, costs.data(), .34).plan({.5, 1.025}, {3.1, 1.025}, 3.);
  assert(!route.empty());
  for (auto p : route) {assert(p.x <= .55 || p.x >= 3.0 || p.y < 1. || p.y > 1.05);}
  for (int y = 0; y < h; ++y) {costs[y * w + 40] = 254;}
  ClearanceGrid blocked(w, h, .05, costs.data(), .34);
  assert(blocked.plan({.5, 1.}, {3., 1.}, 3.).empty());
  assert(blocked.ray({.525, 1.025}, 0., 2.).distance <= 2. - .34 - .525 + 1e-8);
  std::fill(costs.begin(), costs.end(), static_cast<unsigned char>(0));
  costs[21 * w + 20] = costs[20 * w + 21] = 253;
  ClearanceGrid corner(w, h, .05, costs.data(), .34);
  assert(corner.plan({1.025, 1.025}, {1.075, 1.075}, 3.).size() > 3);
  assert(corner.plan({1.025, 1.025}, {1.075, 1.025}, 3.).empty());
  assert(corner.ray({1.025, 1.025}, std::atan(1.), 1.).distance < .04);
  assert(corner.ray({1.025, 1.025}, 0., 1.).distance < .03);
  assert(corner.ray({1.025, 1.025}, std::atan(1.) * 4., .4).distance == .4);
  // 90 degree turn in a 70 cm L. Check the swept disk on every segment.
  std::fill(costs.begin(), costs.end(), static_cast<unsigned char>(254));
  for (int y = 5; y < 47; ++y) {
    for (int x = (y < 19 ? 0 : 42); x < 56; ++x) {costs[y * w + x] = 190;}
  }
  ClearanceGrid bend(w, h, .05, costs.data(), .32);
  route = bend.plan({.525, .60}, {2.45, 1.94}, 3.);
  assert(!route.empty());
  for (std::size_t i = 1; i < route.size(); ++i) {
    const auto p = route[i - 1];
    double dx = route[i].x - p.x, dy = route[i].y - p.y;
    const double d = std::hypot(dx, dy);
    assert(bend.ray(p, std::atan2(dy, dx), d + .001).distance > d);
  }
  assert(bend.ray({2.15, .60}, std::atan(1.), .45).distance < .45);
  for (double d : {0., .05, .20, 1.5}) {
    const double v = lqy_nav2_plugins::brakingSpeed(d, 1.2, .2);
    assert(std::abs(.2 * v + v * v / 2.4 - d) < 1e-8);
  }
  std::cout << "Clearance, endpoint, cost, corner, stop checks passed\n";
  if (argc == 2) {
    int width, height, sx, sy, gx, gy;
    double resolution;
    std::ifstream input(argv[1], std::ios::binary);
    input >> width >> height >> resolution >> sx >> sy >> gx >> gy;
    input.get();
    costs.resize(width * height);
    input.read(reinterpret_cast<char *>(costs.data()), costs.size());
    assert(input);
    const auto start = std::chrono::steady_clock::now();
    for (int n = 0; n < 50; ++n) {
      ClearanceGrid live(width, height, resolution, costs.data(), .34);
      route = live.plan({(sx + .5) * resolution, (sy + .5) * resolution},
                        {(gx + .5) * resolution, (gy + .5) * resolution}, 3.);
      assert(!route.empty());
    }
    const auto elapsed = std::chrono::steady_clock::now() - start;
    ClearanceGrid snapshot(width, height, resolution, costs.data(), .34);
    for (std::size_t i = 1; i < route.size(); ++i) {
      const double dx = route[i].x - route[i - 1].x, dy = route[i].y - route[i - 1].y;
      const double d = std::hypot(dx, dy);
      assert(snapshot.ray(route[i - 1], std::atan2(dy, dx), d + .001).distance > d);
    }
    std::cout << route.size() << " cells, mean "
              << std::chrono::duration<double, std::milli>(elapsed).count() / 50. << " ms\n";
  }
}
