// Copyright 2026 Sentry Navigation Contributors
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <vector>

namespace lqy_nav2_plugins
{
// Coordinates are metres relative to the costmap origin. Costs 254/255 are
// solid cell squares. 253 is already inflated and only excludes the centre.
class ClearanceGrid
{
public:
  struct Point {double x, y;};
  struct Ray {double distance; unsigned char peak;};

  ClearanceGrid(int width, int height, double resolution, const unsigned char * costs, double radius)
  : w_(width), h_(height), res_(resolution), r_(radius), cost_(costs, costs + width * height) {}

  // First contact of a moving disk with the map boundary or an obstacle.
  // The Minkowski sum of a row of cells and a disk has two rectangular
  // strips and four round corners. No fixed sampling interval is needed.
  Ray ray(Point p, double angle, double limit, double extra = 0.) const
  {
    const double radius = r_ + extra;
    const double dx = std::cos(angle), dy = std::sin(angle);
    if (p.x <= radius || p.y <= radius || p.x >= w_ * res_ - radius || p.y >= h_ * res_ - radius) {
      return {0., 253};
    }
    if (dx > 0.) {limit = std::min(limit, (w_ * res_ - radius - p.x) / dx);}
    if (dx < 0.) {limit = std::min(limit, (radius - p.x) / dx);}
    if (dy > 0.) {limit = std::min(limit, (h_ * res_ - radius - p.y) / dy);}
    if (dy < 0.) {limit = std::min(limit, (radius - p.y) / dy);}
    const double end_x = p.x + dx * limit, end_y = p.y + dy * limit;
    const int x0 = std::max(0, static_cast<int>((std::min(p.x, end_x) - radius) / res_) - 1);
    const int y0 = std::max(0, static_cast<int>((std::min(p.y, end_y) - radius) / res_) - 1);
    const int x1 = std::min(w_, static_cast<int>((std::max(p.x, end_x) + radius) / res_) + 1);
    const int y1 = std::min(h_, static_cast<int>((std::max(p.y, end_y) + radius) / res_) + 1);
    unsigned char peak = 0;
    for (int y = y0; y < y1 && limit > 0.; ++y) {
      const double bottom = y * res_ - p.y, top = bottom + res_;
      for (int x = x0; x < x1;) {
        const auto cost = cost_[y * w_ + x];
        const double left = x * res_ - p.x;
        ++x;
        if (cost < 253 && cost <= peak) {continue;}
        while (x < x1 && cost_[y * w_ + x] == cost) {++x;}
        const double right = x * res_ - p.x;
        const auto box = [&](double a, double b, double c, double d) {
            double enter = 0., exit = limit;
            if (dx == 0.) {
              if (a > 0. || b < 0.) {return;}
            } else {
              enter = std::max(enter, (dx > 0. ? a : b) / dx);
              exit = std::min(exit, (dx > 0. ? b : a) / dx);
            }
            if (dy == 0.) {
              if (c > 0. || d < 0.) {return;}
            } else {
              enter = std::max(enter, (dy > 0. ? c : d) / dy);
              exit = std::min(exit, (dy > 0. ? d : c) / dy);
            }
            if (enter <= exit + 1e-10) {
              if (cost < 253) {peak = std::max(peak, cost);}
              else {limit = std::min(limit, enter);}
            }
          };
        if (cost <= 253) {
          box(left, right, bottom, top);
          continue;
        }
        box(left - radius, right + radius, bottom, top);
        box(left, right, bottom - radius, top + radius);
        for (double cx : {left, right}) {
          for (double cy : {bottom, top}) {
            const double cross = cx * dy - cy * dx;
            if (std::abs(cross) > radius) {continue;}
            const double dot = cx * dx + cy * dy;
            const double half = std::sqrt(radius * radius - cross * cross);
            if (dot + half >= 0.) {limit = std::min(limit, std::max(0., dot - half));}
          }
        }
      }
    }
    return {limit, peak};
  }

  // Prefer a shorter chord before a tight entrance. The extra tracking
  // allowance is advisory: retain the original clearance at the shortest
  // lookahead and when the robot already lies within this soft band.
  bool canPursue(Point p, double angle, double distance, double lookahead,
    double allowance, const Ray & swept) const
  {
    if (swept.distance <= distance) {return false;}
    if (lookahead < .10 || allowance == 0.) {return true;}
    const auto preferred = ray(p, angle, distance + 1e-6, allowance);
    return preferred.distance == 0. || preferred.distance > distance;
  }

  std::vector<Point> plan(Point start, Point goal, double weight) const
  {
    // A 14-cell aisle has no cell centre on its symmetry axis. Include grid
    // lines as well as cell centres, without changing the original wall edges.
    const int width = 2 * w_ + 1, height = 2 * h_ + 1;
    const double step = res_ * .5;
    const int pad = static_cast<int>(std::floor(r_ / step + 1e-9));
    std::vector<unsigned char> cost(width * height, 0);
    // Precompute horizontal spans for the disk and the one-step soft band.
    std::vector<int> hard(pad + 2), soft(pad + 2);
    for (int dy = 0; dy <= pad + 1; ++dy) {
      const double r = r_ / step;
      hard[dy] = dy > pad ? -1 :
        static_cast<int>(std::sqrt(std::max(0., r * r - dy * dy)) + 1e-9);
      soft[dy] = static_cast<int>(std::sqrt(std::max(0., (r + 1.) * (r + 1.) - dy * dy)) + 1e-9);
    }
    for (int y = 0; y < h_; ++y) {
      for (int x = 0; x < w_;) {
        const auto value = cost_[y * w_ + x];
        const int left = 2 * x;
        ++x;
        if (!value) {continue;}
        while (x < w_ && cost_[y * w_ + x] == value) {++x;}
        const int right = 2 * x;
        // Soft cost is inherited, never expanded by the body radius again.
        const int reach = value >= 254 ? pad + 1 : 0;
        for (int j = std::max(0, 2 * y - reach); j <= std::min(height - 1, 2 * y + 2 + reach); ++j) {
          auto row = cost.begin() + j * width;
          if (value < 254) {
            for (int i = left; i <= right; ++i) {row[i] = std::max(row[i], value);}
            continue;
          }
          const int dy = std::max(0, std::abs(j - 2 * y - 1) - 1);
          const auto begin = [&](int dx) {return row + std::max(0, left - dx);};
          const auto end = [&](int dx) {return row + std::min(width, right + dx + 1);};
          const auto prefer_centre = [](auto first, auto last) {
              for (; first != last; ++first) {*first = std::max<unsigned char>(*first, 252);}
            };
          if (hard[dy] < 0) {
            prefer_centre(begin(soft[dy]), end(soft[dy]));
          } else {
            prefer_centre(begin(soft[dy]), begin(hard[dy]));
            std::fill(begin(hard[dy]), end(hard[dy]), static_cast<unsigned char>(253));
            prefer_centre(end(hard[dy]), end(soft[dy]));
          }
        }
      }
    }
    const auto free = [&](int x, int y) {
        return x > pad && y > pad && x < width - 1 - pad && y < height - 1 - pad &&
               cost[y * width + x] < 253;
      };
    const auto point = [&](int i) {return Point{(i % width) * step, (i / width) * step};};
    const auto connect = [&](Point p) {
        if (!(p.x > r_ && p.y > r_ && p.x < w_ * res_ - r_ && p.y < h_ * res_ - r_)) {return -1;}
        const int ix = static_cast<int>(std::round(p.x / step));
        const int iy = static_cast<int>(std::round(p.y / step));
        int nearest = -1;
        double best = 2. * step;
        for (int y = iy - 1; y <= iy + 1; ++y) {
          for (int x = ix - 1; x <= ix + 1; ++x) {
            if (!free(x, y)) {continue;}
            const double dx = x * step - p.x, dy = y * step - p.y;
            const double d = std::hypot(dx, dy);
            if (d < best && ray(p, std::atan2(dy, dx), d + 1e-8).distance > d) {
              best = d;
              nearest = y * width + x;
            }
          }
        }
        return nearest;
      };
    const int from = connect(start), to = connect(goal);
    if (from < 0 || to < 0) {return {};}
    const int gx = to % width, gy = to / width;
    struct Entry
    {
      int cell;
      double g, f;
      bool operator<(const Entry & other) const
      {
        return f == other.f ? g < other.g : f > other.f;
      }
    };
    std::priority_queue<Entry> open;
    std::vector<double> best(cost.size(), std::numeric_limits<double>::infinity());
    std::vector<int> parent(cost.size(), -1);
    best[from] = 0;
    open.push({from, 0., 0.});
    const double diagonal = std::sqrt(2.);
    while (!open.empty()) {
      const auto [i, g, f] = open.top();
      open.pop();
      if (g > best[i]) {continue;}
      if (i == to) {
        std::vector<Point> path{goal};
        for (int n = i; n != -1; n = parent[n]) {
          auto p = point(n);
          if (std::hypot(p.x - path.back().x, p.y - path.back().y) > 1e-8) {path.push_back(p);}
        }
        if (std::hypot(start.x - path.back().x, start.y - path.back().y) > 1e-8) {
          path.push_back(start);
        }
        std::reverse(path.begin(), path.end());
        return path;
      }
      const int x = i % width, y = i / width;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if ((!dx && !dy) || !free(x + dx, y + dy)) {continue;}
          // Both sides must fit. Obstacle edges are lattice-aligned, so the
          // closest point of the swept square to any wall is one of its corners.
          if (dx && dy && (!free(x + dx, y) || !free(x, y + dy))) {continue;}
          const int j = i + dy * width + dx;
          const double c = (cost[i] + cost[j]) / 504.;
          const double next = g + (dx && dy ? diagonal : 1.) * (1. + weight * c * c);
          if (next >= best[j]) {continue;}
          best[j] = next;
          parent[j] = i;
          const int a = std::abs(gx - x - dx), b = std::abs(gy - y - dy);
          open.push({j, next, next + std::max(a, b) + (diagonal - 1.) * std::min(a, b)});
        }
      }
    }
    return {};
  }

private:
  int w_, h_;
  double res_, r_;
  std::vector<unsigned char> cost_;
};

inline double brakingSpeed(double distance, double decel, double latency)
{
  const double loss = decel * latency;
  return std::sqrt(loss * loss + 2. * decel * distance) - loss;
}
}  // namespace lqy_nav2_plugins
