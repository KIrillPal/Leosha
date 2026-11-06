// Fused bicycle rollout + MPPI stage cost.
// nvcc / NVRTC / libcudart headers are not installed; this is an OpenMP CPU
// translation of simulator.planning._rollout_cost_gpu (float64).

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace {

constexpr double kCell = 0.1;
constexpr double kWheelbase = 0.16;
constexpr double kSteerLimit = 0.5;
constexpr double kVMin = -5.0;
constexpr double kVMax = 5.0;
constexpr double kBodyRear = 0.4 * 0.28;
constexpr double kFront = 0.28 - kBodyRear;
constexpr double kHalf = 0.16 / 2.0;

struct Seg {
    double ax, ay, sx, sy, l2, sl, cum;
};

struct Index {
    double origin_x = 0, origin_y = 0, bin = 0.5;
    int nx = 0, ny = 0;
    std::vector<Seg> segs;
    std::vector<int> cell_start;
    std::vector<int> cell_segs;
    const double* poly = nullptr;
    const double* cum = nullptr;
    int p = 0;
};

inline int clamp_int(int v, int lo, int hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

inline double clearance_at(const double* table, int height, int width, double x, double y) {
    if (!(x >= 0.0 && y >= 0.0 && x < width * kCell && y < height * kCell)) return 0.0;
    int col = static_cast<int>(std::floor(x / kCell));
    int row_up = static_cast<int>(std::floor(y / kCell));
    col = clamp_int(col, 0, width - 1);
    row_up = clamp_int(row_up, 0, height - 1);
    int row = height - 1 - row_up;
    return table[static_cast<std::size_t>(row) * width + col] * kCell;
}

inline double footprint(const double* table, int height, int width, double x, double y, double yaw) {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double along[7] = {0.0, -kBodyRear, kFront, -kBodyRear, -kBodyRear, kFront, kFront};
    const double lateral[7] = {0.0, 0.0, 0.0, kHalf, -kHalf, kHalf, -kHalf};
    double worst = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 7; ++i) {
        double px = x + along[i] * c - lateral[i] * s;
        double py = y + along[i] * s + lateral[i] * c;
        worst = std::min(worst, clearance_at(table, height, width, px, py));
    }
    return worst;
}

void build_index(Index& idx, const double* poly, const double* cum, int p) {
    idx.poly = poly;
    idx.cum = cum;
    idx.p = p;
    idx.segs.clear();
    idx.cell_start.clear();
    idx.cell_segs.clear();
    if (p < 2) return;
    idx.segs.resize(static_cast<std::size_t>(p - 1));
    double minx = poly[0], maxx = poly[0], miny = poly[1], maxy = poly[1];
    for (int i = 0; i < p; ++i) {
        minx = std::min(minx, poly[i * 2]);
        maxx = std::max(maxx, poly[i * 2]);
        miny = std::min(miny, poly[i * 2 + 1]);
        maxy = std::max(maxy, poly[i * 2 + 1]);
    }
    const double margin = 8.0;
    idx.origin_x = minx - margin;
    idx.origin_y = miny - margin;
    idx.bin = 0.5;
    idx.nx = std::max(1, static_cast<int>(std::ceil((maxx + margin - idx.origin_x) / idx.bin)));
    idx.ny = std::max(1, static_cast<int>(std::ceil((maxy + margin - idx.origin_y) / idx.bin)));
    auto bin_x = [&](double x) {
        return clamp_int(static_cast<int>(std::floor((x - idx.origin_x) / idx.bin)), 0, idx.nx - 1);
    };
    auto bin_y = [&](double y) {
        return clamp_int(static_cast<int>(std::floor((y - idx.origin_y) / idx.bin)), 0, idx.ny - 1);
    };
    std::vector<int> counts(static_cast<std::size_t>(idx.nx * idx.ny), 0);
    for (int i = 0; i < p - 1; ++i) {
        double ax = poly[i * 2];
        double ay = poly[i * 2 + 1];
        double bx = poly[(i + 1) * 2];
        double by = poly[(i + 1) * 2 + 1];
        double sx = bx - ax;
        double sy = by - ay;
        Seg seg{ax, ay, sx, sy, sx * sx + sy * sy + 1e-12, 0.0, cum[i]};
        // Match the GPU station: length includes the 1e-12 added to length^2.
        seg.sl = std::sqrt(seg.l2);
        idx.segs[static_cast<std::size_t>(i)] = seg;
        int ix0 = bin_x(std::min(ax, bx));
        int ix1 = bin_x(std::max(ax, bx));
        int iy0 = bin_y(std::min(ay, by));
        int iy1 = bin_y(std::max(ay, by));
        for (int iy = iy0; iy <= iy1; ++iy) {
            for (int ix = ix0; ix <= ix1; ++ix) {
                counts[static_cast<std::size_t>(iy * idx.nx + ix)] += 1;
            }
        }
    }
    idx.cell_start.resize(counts.size() + 1);
    idx.cell_start[0] = 0;
    for (std::size_t i = 0; i < counts.size(); ++i) {
        idx.cell_start[i + 1] = idx.cell_start[i] + counts[i];
    }
    idx.cell_segs.resize(static_cast<std::size_t>(idx.cell_start.back()));
    std::vector<int> cursor = idx.cell_start;
    for (int i = 0; i < p - 1; ++i) {
        const Seg& seg = idx.segs[static_cast<std::size_t>(i)];
        double bx = seg.ax + seg.sx;
        double by = seg.ay + seg.sy;
        int ix0 = bin_x(std::min(seg.ax, bx));
        int ix1 = bin_x(std::max(seg.ax, bx));
        int iy0 = bin_y(std::min(seg.ay, by));
        int iy1 = bin_y(std::max(seg.ay, by));
        for (int iy = iy0; iy <= iy1; ++iy) {
            for (int ix = ix0; ix <= ix1; ++ix) {
                int cell = iy * idx.nx + ix;
                idx.cell_segs[static_cast<std::size_t>(cursor[static_cast<std::size_t>(cell)]++)] = i;
            }
        }
    }
}

inline void consider(const Seg& seg, int si, double x, double y, double& best_d2, int& best_i, double& best_t) {
    double t = ((x - seg.ax) * seg.sx + (y - seg.ay) * seg.sy) / seg.l2;
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;
    double cx = seg.ax + t * seg.sx;
    double cy = seg.ay + t * seg.sy;
    double dx = x - cx;
    double dy = y - cy;
    double d2 = dx * dx + dy * dy;
    if (d2 < best_d2 || (d2 == best_d2 && si < best_i)) {
        best_d2 = d2;
        best_i = si;
        best_t = t;
    }
}

void query_brute(const Index& idx, double x, double y, double& dist, double& station) {
    if (idx.p < 2 || idx.segs.empty()) {
        dist = std::hypot(x - (idx.poly ? idx.poly[0] : 0.0), y - (idx.poly ? idx.poly[1] : 0.0));
        station = 0.0;
        return;
    }
    double best_d2 = std::numeric_limits<double>::infinity();
    int best_i = 0;
    double best_t = 0.0;
    for (int i = 0; i < static_cast<int>(idx.segs.size()); ++i) {
        consider(idx.segs[static_cast<std::size_t>(i)], i, x, y, best_d2, best_i, best_t);
    }
    dist = std::sqrt(best_d2);
    station = idx.segs[static_cast<std::size_t>(best_i)].cum + best_t * idx.segs[static_cast<std::size_t>(best_i)].sl;
}

void query_index(const Index& idx, double x, double y, double& dist, double& station) {
    if (idx.nx <= 0 || idx.ny <= 0) {
        query_brute(idx, x, y, dist, station);
        return;
    }
    int cx = static_cast<int>(std::floor((x - idx.origin_x) / idx.bin));
    int cy = static_cast<int>(std::floor((y - idx.origin_y) / idx.bin));
    if (cx < 0 || cy < 0 || cx >= idx.nx || cy >= idx.ny) {
        query_brute(idx, x, y, dist, station);
        return;
    }
    double best_d2 = std::numeric_limits<double>::infinity();
    int best_i = 0;
    double best_t = 0.0;
    bool any = false;
    for (int R = 0;; ++R) {
        int x0 = std::max(0, cx - R);
        int x1 = std::min(idx.nx - 1, cx + R);
        int y0 = std::max(0, cy - R);
        int y1 = std::min(idx.ny - 1, cy + R);
        for (int iy = y0; iy <= y1; ++iy) {
            bool yedge = (iy == y0 || iy == y1);
            for (int ix = x0; ix <= x1; ++ix) {
                if (R > 0 && !yedge && ix != x0 && ix != x1) continue;
                int cell = iy * idx.nx + ix;
                int a = idx.cell_start[static_cast<std::size_t>(cell)];
                int b = idx.cell_start[static_cast<std::size_t>(cell) + 1];
                for (int k = a; k < b; ++k) {
                    int si = idx.cell_segs[static_cast<std::size_t>(k)];
                    consider(idx.segs[static_cast<std::size_t>(si)], si, x, y, best_d2, best_i, best_t);
                    any = true;
                }
            }
        }
        double left = idx.origin_x + x0 * idx.bin;
        double right = idx.origin_x + (x1 + 1) * idx.bin;
        double bottom = idx.origin_y + y0 * idx.bin;
        double top = idx.origin_y + (y1 + 1) * idx.bin;
        double dist_out = std::min(std::min(x - left, right - x), std::min(y - bottom, top - y));
        bool covered = x0 == 0 && y0 == 0 && x1 == idx.nx - 1 && y1 == idx.ny - 1;
        // Strict inequality so a segment just outside the box cannot be skipped on a tie.
        if (covered || (any && std::sqrt(best_d2) < dist_out - 1e-9)) break;
        if (R > idx.nx + idx.ny + 2) break;
    }
    if (!any) {
        query_brute(idx, x, y, dist, station);
        return;
    }
    dist = std::sqrt(best_d2);
    station = idx.segs[static_cast<std::size_t>(best_i)].cum + best_t * idx.segs[static_cast<std::size_t>(best_i)].sl;
}

inline void point_at(const double* poly, const double* cum, int p, double station, double& ox, double& oy) {
    double end = cum[p - 1];
    if (station < 0.0) station = 0.0;
    if (station > end) station = end;
    const double* it = std::upper_bound(cum, cum + p, station);
    int index = static_cast<int>(it - cum) - 1;
    index = clamp_int(index, 0, p - 2);
    double span = cum[index + 1] - cum[index];
    double frac = span < 1e-9 ? 0.0 : (station - cum[index]) / span;
    ox = poly[index * 2] * (1.0 - frac) + poly[(index + 1) * 2] * frac;
    oy = poly[index * 2 + 1] * (1.0 - frac) + poly[(index + 1) * 2 + 1] * frac;
}

inline double heading_at(const double* poly, const double* cum, int p, double station) {
    double end = cum[p - 1];
    if (station < 0.0) station = 0.0;
    if (station > end) station = end;
    const double* it = std::upper_bound(cum, cum + p, station);
    int index = static_cast<int>(it - cum) - 1;
    index = clamp_int(index, 0, p - 2);
    double dx = poly[(index + 1) * 2] - poly[index * 2];
    double dy = poly[(index + 1) * 2 + 1] - poly[index * 2 + 1];
    return std::atan2(dy, dx);
}

}  // namespace

extern "C" void rollout_cost(
    const double* samples,
    int n,
    int steps,
    double x0,
    double y0,
    double yaw0,
    double v0,
    double d0,
    const double* poly,
    const double* cum,
    int p,
    const double* clearance,
    int height,
    int width,
    double alpha_v,
    double alpha_d,
    double dt,
    double gx,
    double gy,
    int near_goal,
    double total,
    double crawl,
    int stride,
    int brute,
    double* costs) {
    Index idx;
    build_index(idx, poly, cum, p);
    double s0 = 0.0, d_ignore = 0.0;
    if (brute) query_brute(idx, x0, y0, d_ignore, s0);
    else query_index(idx, x0, y0, d_ignore, s0);
    double look_s = std::min(total, s0 + 3.5);
    double lx = x0, ly = y0;
    if (p >= 2) point_at(poly, cum, p, look_s, lx, ly);
    if (stride < 1) stride = 1;

#ifdef _OPENMP
    omp_set_num_threads(12);
#endif
#pragma omp parallel for schedule(static)
    for (int i = 0; i < n; ++i) {
        double x = x0, y = y0, yaw = yaw0, speed = v0, steer = d0;
        double prev_v = v0, prev_d = d0;
        double cost = 0.0;
        double station = s0;
        const double* cmd = samples + static_cast<std::size_t>(i) * steps * 2;
        for (int step = 0; step < steps; ++step) {
            double vcmd = cmd[step * 2];
            double dcmd = cmd[step * 2 + 1];
            speed = speed + dt * (-alpha_v * (speed - vcmd));
            steer = steer + dt * (-alpha_d * (steer - dcmd));
            speed = std::clamp(speed, kVMin, kVMax);
            steer = std::clamp(steer, -kSteerLimit, kSteerLimit);
            double c = std::cos(yaw);
            double s = std::sin(yaw);
            x += speed * c * dt;
            y += speed * s * dt;
            yaw += speed * std::tan(steer) / kWheelbase * dt;
            bool eval = stride <= 1 || ((step + 1) % stride == 0) || step == steps - 1;
            if (!eval) {
                prev_v = vcmd;
                prev_d = dcmd;
                continue;
            }
            c = std::cos(yaw);
            s = std::sin(yaw);
            double dist = 0.0;
            if (brute) query_brute(idx, x, y, dist, station);
            else query_index(idx, x, y, dist, station);
            double clear = footprint(clearance, height, width, x, y, yaw);
            cost += 10.0 * dist * dist;
            if (clear < 0.70) cost += 3.0 * (0.70 - clear) * (0.70 - clear);
            if (clear < 0.55) cost += 18.0 * (0.55 - clear) * (0.55 - clear);
            if (clear < 0.28) cost += 40.0 * (0.28 - clear) * (0.28 - clear);
            if (clear < 0.05) cost += 800.0;
            if (clear < 0.30) cost += crawl * vcmd * vcmd;
            double tang = (p >= 2) ? heading_at(poly, cum, p, station) : 0.0;
            double herr = std::atan2(std::sin(yaw - tang), std::cos(yaw - tang));
            if (dist < 0.4) cost += 5.0 * herr * herr;
            if (near_goal) {
                double dx = gx - x;
                double dy = gy - y;
                double along = c * dx + s * dy;
                double cross = -s * dx + c * dy;
                double ca = std::clamp(along, -kBodyRear, kFront);
                double cc = std::clamp(cross, -kHalf, kHalf);
                double gxerr = along - ca;
                double gyerr = cross - cc;
                cost += 900.0 * (gxerr * gxerr + gyerr * gyerr);
            }
            double dv = vcmd - prev_v;
            double dd = dcmd - prev_d;
            cost += 0.08 * dv * dv;
            cost += 0.35 * dd * dd;
            if (vcmd * prev_v < 0.0) cost += 4.0 * std::abs(vcmd - prev_v);
            prev_v = vcmd;
            prev_d = dcmd;
            cost -= 0.35 * station;
        }
        cost += 2.2 * std::hypot(x - lx, y - ly);
        cost -= 1.6 * (station - s0);
        costs[i] = cost;
    }
}
