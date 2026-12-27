// Copyright 2026 Sentry Navigation Contributors
// Licensed under the Apache License, Version 2.0.
#include "small_gicp_relocalization/lqy_occupancy_search.hpp"
#include <cassert>
#include <iostream>
#include <random>

int main()
{
  std::mt19937 random(71);
  const std::array<int, 3> dims{35, 28, 6};
  const std::array<double, 3> origin{-4.5, -3.2, -0.65};
  std::array<std::vector<double>, 3> shifts;
  shifts[0] = {-4., -.8, 0., .4, 3., 5.};
  shifts[1] = {-4., -1., 1., 2., 6.};
  shifts[2] = {-.3, 0., .3};
  std::vector<std::uint8_t> grid(dims[0] * dims[1] * dims[2]);
  for (auto & voxel : grid) {voxel = random() % 5 == 0;}
  std::vector<std::array<double, 3>> points;
  std::uniform_real_distribution<double> sample(-3., 3.);
  for (int i = 0; i < 1200; ++i) {
    points.push_back({sample(random), sample(random), sample(random) / 4.});
  }
  for (int i = 0; i < 16; ++i) {
    const double yaw = i * std::atan(1.) / 2.;
    auto seeds = small_gicp_relocalization::scoreYaw(
      points, yaw, shifts, origin, dims, .30, grid, 0.);
    assert(seeds.size() == shifts[0].size() * shifts[1].size());
    for (const auto & seed : seeds) {
      int best = -1;
      double best_z = 0.;
      for (double z : shifts[2]) {
        int hits = 0;
        for (auto p : points) {
          const int x = static_cast<int>(std::floor(
              (p[0] * std::cos(yaw) - p[1] * std::sin(yaw) + seed.x - origin[0]) / .30));
          const int y = static_cast<int>(std::floor(
              (p[0] * std::sin(yaw) + p[1] * std::cos(yaw) + seed.y - origin[1]) / .30));
          const int k = static_cast<int>(std::floor((p[2] + z - origin[2]) / .30));
          if (x >= 0 && x < dims[0] && y >= 0 && y < dims[1] && k >= 0 && k < dims[2]) {
            hits += grid[x + dims[0] * (y + dims[1] * k)];
          }
        }
        if (hits > best) {best = hits; best_z = z;}
      }
      assert(seed.z == best_z && seed.score == static_cast<double>(best) / points.size());
    }
  }
  std::cout << "3D occupancy scores and Z selections agree with brute-force search\n";
}
