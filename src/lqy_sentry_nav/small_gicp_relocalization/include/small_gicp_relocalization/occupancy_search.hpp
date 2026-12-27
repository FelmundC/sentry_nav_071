// Copyright 2026 Sentry Navigation Contributors
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace small_gicp_relocalization
{
struct Seed
{
  double score, x, y, z, yaw;
};

// Fixed yaw: map each point to candidate columns, rows and slices once.
// A voxel lookup then needs only a sum of offsets, without a 4x4 transform.
inline std::vector<Seed> scoreYaw(
  const std::vector<std::array<double, 3>> & points, double yaw,
  const std::array<std::vector<double>, 3> & translations,
  const std::array<double, 3> & origin, const std::array<int, 3> & dims,
  double resolution, const std::vector<std::uint8_t> & occupancy, double min_score)
{
  const auto n = points.size();
  const double c = std::cos(yaw), s = std::sin(yaw);
  const int stride[] = {1, dims[0], dims[0] * dims[1]};
  std::array<std::vector<int>, 3> offsets;
  for (int a = 0; a < 3; ++a) {
    offsets[a].resize(n * translations[a].size());
  }
  for (std::size_t p = 0; p < n; ++p) {
    const auto & v = points[p];
    const double rotated[] = {c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]};
    for (int a = 0; a < 3; ++a) {
      for (std::size_t i = 0; i < translations[a].size(); ++i) {
        const int cell = static_cast<int>(
          std::floor((rotated[a] + translations[a][i] - origin[a]) / resolution));
        offsets[a][i * n + p] = cell >= 0 && cell < dims[a] ? cell * stride[a] : -1;
      }
    }
  }
  std::vector<Seed> seeds;
  for (std::size_t x = 0; x < translations[0].size(); ++x) {
    const auto * cols = offsets[0].data() + x * n;
    for (std::size_t y = 0; y < translations[1].size(); ++y) {
      const auto * rows = offsets[1].data() + y * n;
      std::size_t best = 0;
      double best_z = 0.;
      // The old non-maximum suppression discarded all other Z values at this XY/yaw.
      for (std::size_t z = 0; z < translations[2].size(); ++z) {
        const auto * slices = offsets[2].data() + z * n;
        std::size_t hits = 0;
        for (std::size_t p = 0; p < n; ++p) {
          if (cols[p] >= 0 && rows[p] >= 0 && slices[p] >= 0) {
            hits += occupancy[cols[p] + rows[p] + slices[p]] != 0;
          }
        }
        if (z == 0 || hits > best) {
          best = hits;
          best_z = translations[2][z];
        }
      }
      const double score = static_cast<double>(best) / n;
      if (score >= min_score) {
        seeds.push_back({score, translations[0][x], translations[1][y], best_z, yaw});
      }
    }
  }
  return seeds;
}
}  // namespace small_gicp_relocalization
