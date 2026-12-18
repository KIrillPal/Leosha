// Continuous-curvature lattice search (Fraichard / Scheuer CC turns).
// Same edges as the Python search: straights and clothoid-arc-clothoid turns
// at SIGMA_GENTLE and SIGMA_MAX, forward and reverse, on a 0.40 m / 15 deg lattice.
//
// An update with the same map and goal reuses the previous clothoid polyline
// when the new start lies on it. Otherwise the best-first search runs in full.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#if defined(__GNUC__)
#include <time.h>
#endif

namespace {

constexpr float kCell = 0.1f;
constexpr float kInvCell = 10.0f;
constexpr float kWheelbase = 0.16f;
constexpr float kSteerLimit = 0.5f;
constexpr float kKappaMax = 0.54630248984f / kWheelbase;  // tan(0.5) / L
constexpr float kSigmaGentle = 3.2f;
constexpr float kSigmaMax = 8.0f;
constexpr float kPosStep = 0.40f;
constexpr float kYawStep = 0.2617993878f;  // 15 deg
constexpr int kNYaw = 24;
constexpr float kSampleDs = 0.05f;
constexpr float kInflationM = 0.10f;
constexpr float kInflationCells = 1.0f;
constexpr float kSharpCost = kSigmaMax / kSigmaGentle;
constexpr float kReverseTie = 1e-3f;
constexpr float kBodyLength = 0.28f;
constexpr float kBodyWidth = 0.16f;
constexpr float kBodyRear = 0.4f * kBodyLength;
constexpr float kNose = kBodyLength - kBodyRear;
constexpr float kSide = kBodyWidth * 0.5f;
constexpr float kClearMargin = 0.24f;
constexpr int kIx0 = 48;
constexpr int kIy0 = 48;
constexpr int kIxN = 192;
constexpr int kIyN = 192;
constexpr int kTabN = kIxN * kIyN * kNYaw;
constexpr float kInf = 1e30f;

struct Sample {
    float x, y, yaw;
};

struct Prim {
    float direction;
    float sigma;
    float length;
    float cost;
    float end_x, end_y, end_yaw;
    float reach;  // max distance of a checked axle sample from the origin
    int axle0, axle1;    // includes the start sample
    int check0, check1;  // axle samples after the start
};

struct Node {
    float x, y, yaw, dir;
    int parent;
    int prim;
};

struct Item {
    float f, g;
    int index;
};

struct Stamp {
    uint32_t gen;
    float g;
};

struct Cache {
    const float* clearance = nullptr;
    int H = 0;
    int W = 0;
    float gx = 0, gy = 0;
    std::vector<float> xy;
    std::vector<float> yaw;
    bool valid = false;
};

struct MapCache {
    const float* clearance = nullptr;
    int H = 0;
    int W = 0;
    float gx = 0, gy = 0;
    std::vector<float> field;     // meters, inf if blocked
    std::vector<float> clear_m;   // meters
    std::vector<uint8_t> blocked;
    int goal_row = 0;
    int goal_col = 0;
    bool valid = false;
};

std::vector<Prim> g_prims;
std::vector<Sample> g_axle;
bool g_prims_ready = false;
std::vector<Stamp> g_tab;
uint32_t g_gen = 1;
Cache g_cache;
MapCache g_map;
double g_table_seconds = 0.0;

double now_sec() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

inline float wrap(float a) {
    return std::atan2(std::sin(a), std::cos(a));
}

inline int yaw_bin(float yaw) {
    int ith = static_cast<int>(std::floor(wrap(yaw) / kYawStep + 0.5f));
    ith %= kNYaw;
    if (ith < 0) ith += kNYaw;
    return ith;
}

inline int pose_index(float x, float y, float yaw) {
    int ix = static_cast<int>(std::floor(x / kPosStep + 0.5f)) + kIx0;
    int iy = static_cast<int>(std::floor(y / kPosStep + 0.5f)) + kIy0;
    if (static_cast<unsigned>(ix) >= static_cast<unsigned>(kIxN)) return -1;
    if (static_cast<unsigned>(iy) >= static_cast<unsigned>(kIyN)) return -1;
    return (ix * kIyN + iy) * kNYaw + yaw_bin(yaw);
}

inline bool in_map(float x, float y, int H, int W) {
    return x >= 0.f && y >= 0.f && x < W * kCell && y < H * kCell;
}

inline void cell_of(float x, float y, int H, int& row, int& col) {
    col = static_cast<int>(x * kInvCell);
    row = H - 1 - static_cast<int>(y * kInvCell);
}

void curvature_profile(float deflection, float sigma, float& sign, float& k_peak, float& s_cloth, float& s_arc) {
    float delta = std::fabs(deflection);
    sign = deflection >= 0.f ? 1.f : -1.f;
    float theta_min = kKappaMax * kKappaMax / sigma;
    if (delta >= theta_min) {
        k_peak = kKappaMax;
        s_cloth = kKappaMax / sigma;
        s_arc = (delta - theta_min) / kKappaMax;
    } else {
        k_peak = std::sqrt(std::max(delta * sigma, 0.f));
        s_cloth = (sigma > 0.f) ? k_peak / sigma : 0.f;
        s_arc = 0.f;
    }
}

inline float k_path(float q, float sign, float k_peak, float s_cloth, float s_arc, float total, float sigma) {
    if (q <= s_cloth) return sign * (sigma * q);
    if (q <= s_cloth + s_arc) return sign * k_peak;
    return sign * (sigma * std::max(total - q, 0.f));
}

void integrate_turn(float direction, float deflection, float sigma, std::vector<Sample>& out, float& total) {
    float sign, k_peak, s_cloth, s_arc;
    curvature_profile(deflection, sigma, sign, k_peak, s_cloth, s_arc);
    total = 2.f * s_cloth + s_arc;
    out.clear();
    out.push_back({0.f, 0.f, 0.f});
    if (total < 1e-6f) return;
    double x = 0, y = 0, yaw = 0, q = 0;
    while (q < total - 1e-12) {
        double h = std::min(static_cast<double>(kSampleDs), total - q);
        float k0 = k_path(static_cast<float>(q), sign, k_peak, s_cloth, s_arc, total, sigma);
        float k1 = k_path(static_cast<float>(q + h), sign, k_peak, s_cloth, s_arc, total, sigma);
        double km = 0.5 * (static_cast<double>(k0) + static_cast<double>(k1));
        double yaw_mid = yaw + 0.5 * km * h;
        x += direction * std::cos(yaw_mid) * h;
        y += direction * std::sin(yaw_mid) * h;
        yaw += km * h;
        q += h;
        out.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(yaw)});
    }
    out.back().yaw = deflection;
}

void integrate_straight(float direction, float length, std::vector<Sample>& out, float& total) {
    int n = std::max(1, static_cast<int>(std::lround(length / kSampleDs)));
    out.clear();
    out.reserve(n + 1);
    for (int i = 0; i <= n; ++i) {
        float t = static_cast<float>(i) / static_cast<float>(n);
        out.push_back({direction * length * t, 0.f, 0.f});
    }
    total = length;
}

void build_prims() {
    if (g_prims_ready) return;
    std::vector<Sample> tmp;
    const float straights[] = {0.40f, 0.80f, 1.20f, 2.00f, 3.20f};
    const float angles[] = {15, 30, 45, 60, 90, 120, 180};
    const float dirs[] = {1.f, -1.f};
    const float sigmas[] = {kSigmaGentle, kSigmaMax};
    for (float direction : dirs) {
        for (float length : straights) {
            float total = 0.f;
            integrate_straight(direction, length, tmp, total);
            Prim p{};
            p.direction = direction;
            p.sigma = 0.f;
            p.length = total;
            p.cost = total;
            p.end_x = tmp.back().x;
            p.end_y = tmp.back().y;
            p.end_yaw = tmp.back().yaw;
            p.axle0 = static_cast<int>(g_axle.size());
            g_axle.insert(g_axle.end(), tmp.begin(), tmp.end());
            p.axle1 = static_cast<int>(g_axle.size());
            p.check0 = p.axle0 + 1;
            p.check1 = p.axle1;
            p.reach = 0.f;
            for (int i = p.check0; i < p.check1; ++i) {
                p.reach = std::max(p.reach, std::hypot(g_axle[i].x, g_axle[i].y));
            }
            g_prims.push_back(p);
        }
        for (float sigma : sigmas) {
            for (float deg : angles) {
                for (float sign : {1.f, -1.f}) {
                    float total = 0.f;
                    integrate_turn(direction, sign * deg * 0.01745329252f, sigma, tmp, total);
                    Prim p{};
                    p.direction = direction;
                    p.sigma = sigma;
                    p.length = total;
                    float factor = sigma <= kSigmaGentle + 1e-4f ? 1.f : kSharpCost;
                    p.cost = total * factor;
                    p.end_x = tmp.back().x;
                    p.end_y = tmp.back().y;
                    p.end_yaw = tmp.back().yaw;
                    p.axle0 = static_cast<int>(g_axle.size());
                    g_axle.insert(g_axle.end(), tmp.begin(), tmp.end());
                    p.axle1 = static_cast<int>(g_axle.size());
                    p.check0 = p.axle0 + (tmp.size() > 1 ? 1 : 0);
                    p.check1 = p.axle1;
                    p.reach = 0.f;
                    for (int i = p.check0; i < p.check1; ++i) {
                        p.reach = std::max(p.reach, std::hypot(g_axle[i].x, g_axle[i].y));
                    }
                    g_prims.push_back(p);
                }
            }
        }
    }
    g_prims_ready = true;
    if (g_tab.empty()) g_tab.assign(kTabN, Stamp{0, 0.f});
}

inline float clearance_at(float x, float y, int H, int W) {
    if (!in_map(x, y, H, W)) return 0.f;
    int row, col;
    cell_of(x, y, H, row, col);
    if (static_cast<unsigned>(row) >= static_cast<unsigned>(H)) return 0.f;
    if (static_cast<unsigned>(col) >= static_cast<unsigned>(W)) return 0.f;
    return g_map.clear_m[row * W + col];
}

inline bool body_blocked(float x, float y, float yaw, int H, int W) {
    float c = std::cos(yaw);
    float s = std::sin(yaw);
    const float along[4] = {0.f, kNose, 0.f, 0.f};
    const float lat[4] = {0.f, 0.f, kSide, -kSide};
    for (int k = 0; k < 4; ++k) {
        float px = x + along[k] * c - lat[k] * s;
        float py = y + along[k] * s + lat[k] * c;
        if (clearance_at(px, py, H, W) < kInflationM) return true;
    }
    return false;
}

// Exact footprint test along axle samples. Returns false when blocked.
// min_clear is the minimum axle clearance in meters.
bool prim_free(const Prim& p, float x, float y, float yaw, int H, int W, float& min_clear, float& penalty) {
    float c0 = std::cos(yaw);
    float s0 = std::sin(yaw);
    float cl_start = clearance_at(x, y, H, W);
    if (p.check0 >= p.check1) {
        min_clear = cl_start;
        penalty = 0.f;
        return !body_blocked(x, y, yaw, H, W);
    }
    // Distance-to-obstacle is 1-Lipschitz. A high clearance at the start
    // proves the whole primitive is free and pays no corridor penalty.
    if (cl_start >= p.reach + kNose + kInflationM && cl_start - p.reach >= kClearMargin) {
        min_clear = cl_start - p.reach;
        penalty = 0.f;
        return true;
    }
    min_clear = 10.f;
    for (int i = p.check0; i < p.check1; ++i) {
        const Sample& b = g_axle[i];
        float wx = x + c0 * b.x - s0 * b.y;
        float wy = y + s0 * b.x + c0 * b.y;
        float cl = clearance_at(wx, wy, H, W);
        if (cl < kInflationM) return false;
        if (cl < min_clear) min_clear = cl;
        float syaw = yaw + b.yaw;
        float c = std::cos(syaw);
        float s = std::sin(syaw);
        if (cl < kInflationM + kNose) {
            float nx = wx + kNose * c;
            float ny = wy + kNose * s;
            if (clearance_at(nx, ny, H, W) < kInflationM) return false;
        }
        if (cl < kInflationM + kSide) {
            float lx = wx - kSide * s;
            float ly = wy + kSide * c;
            float rx = wx + kSide * s;
            float ry = wy - kSide * c;
            if (clearance_at(lx, ly, H, W) < kInflationM) return false;
            if (clearance_at(rx, ry, H, W) < kInflationM) return false;
        }
    }
    float gap = kClearMargin - min_clear;
    penalty = gap > 0.f ? p.length * gap * 12.f : 0.f;
    return true;
}

bool poses_free(const std::vector<Sample>& pts, int H, int W) {
    for (const Sample& p : pts) {
        if (body_blocked(p.x, p.y, p.yaw, H, W)) return false;
    }
    return true;
}

float shot_penalty(const std::vector<float>& xs, const std::vector<float>& ys, int H, int W) {
    if (xs.size() < 2) return 0.f;
    float min_c = 10.f;
    bool any = false;
    for (size_t i = 0; i < xs.size(); ++i) {
        if (!in_map(xs[i], ys[i], H, W)) continue;
        any = true;
        min_c = std::min(min_c, clearance_at(xs[i], ys[i], H, W));
    }
    if (!any) return 0.f;
    float length = 0.f;
    for (size_t i = 1; i < xs.size(); ++i) length += std::hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
    float gap = kClearMargin - min_c;
    return gap > 0.f ? length * gap * 12.f : 0.f;
}

bool segment_free(float x0, float y0, float x1, float y1, float yaw, int H, int W) {
    float dist = std::hypot(x1 - x0, y1 - y0);
    int n = std::max(1, static_cast<int>(std::ceil(dist / kSampleDs)));
    for (int i = 0; i <= n; ++i) {
        float t = static_cast<float>(i) / static_cast<float>(n);
        float x = x0 + (x1 - x0) * t;
        float y = y0 + (y1 - y0) * t;
        if (body_blocked(x, y, yaw, H, W)) return false;
    }
    return true;
}

bool contains_goal(float x, float y, float yaw, float gx, float gy) {
    float dx = gx - x;
    float dy = gy - y;
    float along = std::cos(yaw) * dx + std::sin(yaw) * dy;
    float cross = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    float rear = -kBodyRear;
    float front = kNose;
    return rear <= along && along <= front && std::fabs(cross) <= kSide;
}

struct Shot {
    std::vector<float> xs, ys, yaws;
    float cost = 0.f;
    bool ok = false;
};

void consider_shot(Shot& best, std::vector<float> xs, std::vector<float> ys, std::vector<float> yaws,
                   float length, float dist, float travel_yaw, int H, int W) {
    if (xs.size() < 2 || length >= best.cost || length > dist * 2.6f + 1.2f) return;
    float opening = std::atan2(ys[1] - ys[0], xs[1] - xs[0]);
    if (std::fabs(wrap(opening - travel_yaw)) > 0.3839724354f) return;  // 22 deg
    bool kink = false;
    float prev = opening;
    for (size_t i = 1; i + 1 < xs.size(); ++i) {
        float head = std::atan2(ys[i + 1] - ys[i], xs[i + 1] - xs[i]);
        float turn = std::fabs(wrap(head - prev));
        if (turn > 0.4886921906f && turn < 2.617993878f) {  // 28 .. 150 deg
            kink = true;
            break;
        }
        prev = head;
    }
    if (kink) return;
    length += shot_penalty(xs, ys, H, W);
    best.xs.swap(xs);
    best.ys.swap(ys);
    best.yaws.swap(yaws);
    best.cost = length;
    best.ok = true;
}

Shot goal_shot(float x, float y, float yaw, float travel_yaw, float gx, float gy, int H, int W) {
    Shot best;
    best.cost = 1e9f;
    float dx = gx - x;
    float dy = gy - y;
    float dist = std::hypot(dx, dy);
    if (dist < 0.05f) {
        float bearing = std::atan2(dy, dx);
        if (std::fabs(wrap(bearing - travel_yaw)) > 0.436332313f) return Shot{};
        best.xs = {x, gx};
        best.ys = {y, gy};
        best.yaws = {yaw, yaw};
        best.cost = std::max(dist, 0.01f);
        best.ok = true;
        return best;
    }
    if (dist > 3.2f) return Shot{};
    float bearing = std::atan2(dy, dx);
    float err = wrap(bearing - yaw);
    float travel_err = wrap(bearing - travel_yaw);
    if (std::fabs(travel_err) <= 0.3490658504f && segment_free(x, y, gx, gy, bearing, H, W)) {
        int n = std::max(1, static_cast<int>(std::ceil(dist / kSampleDs)));
        std::vector<float> xs, ys, yaws;
        xs.reserve(n + 1);
        ys.reserve(n + 1);
        yaws.reserve(n + 1);
        for (int i = 0; i <= n; ++i) {
            float t = static_cast<float>(i) / static_cast<float>(n);
            xs.push_back(x + (gx - x) * t);
            ys.push_back(y + (gy - y) * t);
            yaws.push_back(bearing);
        }
        consider_shot(best, std::move(xs), std::move(ys), std::move(yaws), dist, dist, travel_yaw, H, W);
    }
    float aerr = std::fabs(err);
    if (aerr >= 0.13962634016f && aerr <= 2.96705972839f) {
        for (float sigma : {kSigmaGentle, kSigmaMax}) {
            std::vector<Sample> body;
            float total = 0.f;
            integrate_turn(1.f, err, sigma, body, total);
            if (body.size() < 2) continue;
            std::vector<Sample> world(body.size());
            float c = std::cos(yaw);
            float s = std::sin(yaw);
            for (size_t i = 0; i < body.size(); ++i) {
                world[i].x = x + c * body[i].x - s * body[i].y;
                world[i].y = y + s * body[i].x + c * body[i].y;
                world[i].yaw = wrap(yaw + body[i].yaw);
            }
            std::vector<Sample> tail(world.begin() + 1, world.end());
            if (!poses_free(tail, H, W)) continue;
            float ex = world.back().x;
            float ey = world.back().y;
            float eyaw = world.back().yaw;
            float rdx = gx - ex;
            float rdy = gy - ey;
            float remain = std::hypot(rdx, rdy);
            if (remain >= dist - 0.02f) continue;
            float align = std::fabs(wrap(std::atan2(rdy, rdx) - eyaw));
            if (align > 0.3490658504f || remain > 1.6f) continue;
            if (!segment_free(ex, ey, gx, gy, eyaw, H, W)) continue;
            int n = std::max(1, static_cast<int>(std::ceil(remain / kSampleDs)));
            std::vector<float> xs, ys, yaws;
            xs.reserve(world.size() + n);
            ys.reserve(world.size() + n);
            yaws.reserve(world.size() + n);
            for (const Sample& p : world) {
                xs.push_back(p.x);
                ys.push_back(p.y);
                yaws.push_back(p.yaw);
            }
            for (int i = 1; i <= n; ++i) {
                float t = static_cast<float>(i) / static_cast<float>(n);
                xs.push_back(ex + (gx - ex) * t);
                ys.push_back(ey + (gy - ey) * t);
                yaws.push_back(eyaw);
            }
            float factor = sigma <= kSigmaGentle + 1e-4f ? 1.f : kSharpCost;
            consider_shot(best, std::move(xs), std::move(ys), std::move(yaws), total * factor + remain, dist, travel_yaw, H, W);
        }
    }
    if (!best.ok) return Shot{};
    return best;
}

void push_heap(std::vector<Item>& h, Item it) {
    h.push_back(it);
    int i = static_cast<int>(h.size()) - 1;
    while (i > 0) {
        int parent = (i - 1) >> 2;
        const Item& p = h[parent];
        if (p.f < it.f || (p.f == it.f && p.g <= it.g)) break;
        h[i] = p;
        i = parent;
    }
    h[i] = it;
}

Item pop_heap(std::vector<Item>& h) {
    Item out = h[0];
    Item last = h.back();
    h.pop_back();
    if (h.empty()) return out;
    int n = static_cast<int>(h.size());
    int i = 0;
    while (true) {
        int c0 = (i << 2) + 1;
        if (c0 >= n) break;
        int best = c0;
        int c1 = c0 + 3;
        if (c1 >= n) c1 = n - 1;
        for (int c = c0 + 1; c <= c1; ++c) {
            const Item& a = h[c];
            const Item& b = h[best];
            if (a.f < b.f || (a.f == b.f && a.g < b.g)) best = c;
        }
        if (last.f < h[best].f || (last.f == h[best].f && last.g <= h[best].g)) break;
        h[i] = h[best];
        i = best;
    }
    h[i] = last;
    return out;
}

int nearest_free(int row, int col, int H, int W) {
    auto ok = [&](int r, int c) {
        return static_cast<unsigned>(r) < static_cast<unsigned>(H) &&
               static_cast<unsigned>(c) < static_cast<unsigned>(W) &&
               !g_map.blocked[r * W + c];
    };
    if (ok(row, col)) return row * W + col;
    for (int rad = 1; rad < 80; ++rad) {
        int r0 = std::max(0, row - rad);
        int r1 = std::min(H - 1, row + rad);
        int c0 = std::max(0, col - rad);
        int c1 = std::min(W - 1, col + rad);
        int best = -1;
        int best_d = 1 << 30;
        for (int r = r0; r <= r1; ++r) {
            for (int c = c0; c <= c1; ++c) {
                if (std::max(std::abs(r - row), std::abs(c - col)) != rad) continue;
                if (!ok(r, c)) continue;
                int d = (r - row) * (r - row) + (c - col) * (c - col);
                if (d < best_d) {
                    best_d = d;
                    best = r * W + c;
                }
            }
        }
        if (best >= 0) return best;
    }
    return row * W + col;
}

void build_field(float gx, float gy) {
    int H = g_map.H;
    int W = g_map.W;
    int grow, gcol;
    cell_of(gx, gy, H, grow, gcol);
    grow = std::clamp(grow, 0, H - 1);
    gcol = std::clamp(gcol, 0, W - 1);
    int goal = nearest_free(grow, gcol, H, W);
    g_map.goal_row = goal / W;
    g_map.goal_col = goal - g_map.goal_row * W;
    g_map.field.assign(H * W, kInf);
    g_map.field[goal] = 0.f;
    std::vector<Item> heap;
    heap.reserve(H * W);
    push_heap(heap, Item{0.f, 0.f, goal});
    const int drs[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int dcs[8] = {0, 0, -1, 1, -1, 1, -1, 1};
    const float steps[8] = {kCell, kCell, kCell, kCell,
                            kCell * 1.41421356f, kCell * 1.41421356f,
                            kCell * 1.41421356f, kCell * 1.41421356f};
    while (!heap.empty()) {
        Item it = pop_heap(heap);
        int idx = it.index;
        if (it.f > g_map.field[idx]) continue;
        int row = idx / W;
        int col = idx - row * W;
        for (int k = 0; k < 8; ++k) {
            int nr = row + drs[k];
            int nc = col + dcs[k];
            if (static_cast<unsigned>(nr) >= static_cast<unsigned>(H)) continue;
            if (static_cast<unsigned>(nc) >= static_cast<unsigned>(W)) continue;
            int nidx = nr * W + nc;
            if (g_map.blocked[nidx]) continue;
            float nd = it.f + steps[k];
            if (nd < g_map.field[nidx]) {
                g_map.field[nidx] = nd;
                push_heap(heap, Item{nd, nd, nidx});
            }
        }
    }
}

void ensure_map(const float* clearance, int H, int W, float gx, float gy) {
    if (g_map.valid && g_map.clearance == clearance && g_map.H == H && g_map.W == W &&
        std::fabs(g_map.gx - gx) < 1e-4f && std::fabs(g_map.gy - gy) < 1e-4f) {
        return;
    }
    double t0 = now_sec();
    build_prims();
    g_map.clearance = clearance;
    g_map.H = H;
    g_map.W = W;
    g_map.gx = gx;
    g_map.gy = gy;
    g_map.clear_m.resize(H * W);
    g_map.blocked.resize(H * W);
    for (int i = 0; i < H * W; ++i) {
        float meters = clearance[i] * kCell;
        g_map.clear_m[i] = meters;
        g_map.blocked[i] = meters < kInflationM ? 1 : 0;
    }
    build_field(gx, gy);
    g_map.valid = true;
    g_cache.valid = false;
    g_table_seconds = now_sec() - t0;
}

inline float heuristic(float x, float y, float gx, float gy) {
    float eucl = std::hypot(x - gx, y - gy);
    int H = g_map.H;
    int W = g_map.W;
    if (!in_map(x, y, H, W)) return eucl;
    int row, col;
    cell_of(x, y, H, row, col);
    float hol = g_map.field[row * W + col];
    if (!(hol < kInf * 0.5f)) return eucl + 2.f;
    return std::max(eucl, hol);
}

struct PathOut {
    std::vector<float> xy;
    std::vector<float> yaw;
    float length = 0.f;
};

void emit_prim(PathOut& out, float px, float py, float pyaw, int prim) {
    const Prim& p = g_prims[prim];
    float c = std::cos(pyaw);
    float s = std::sin(pyaw);
    for (int i = p.axle0; i < p.axle1; ++i) {
        const Sample& b = g_axle[i];
        float wx = px + c * b.x - s * b.y;
        float wy = py + s * b.x + c * b.y;
        out.xy.push_back(wx);
        out.xy.push_back(wy);
        out.yaw.push_back(wrap(pyaw + b.yaw));
    }
}

PathOut reconstruct(const std::vector<Node>& nodes, int tip, const Shot* shot) {
    std::vector<int> chain;
    int cursor = tip;
    std::vector<uint8_t> seen(nodes.size(), 0);
    while (cursor >= 0 && cursor < static_cast<int>(nodes.size()) && !seen[cursor]) {
        seen[cursor] = 1;
        chain.push_back(cursor);
        cursor = nodes[cursor].parent;
    }
    std::reverse(chain.begin(), chain.end());
    PathOut out;
    out.xy.reserve(2048);
    out.yaw.reserve(1024);
    for (int id : chain) {
        const Node& n = nodes[id];
        if (n.prim == -2) {
            if (shot && shot->ok) {
                for (size_t i = 0; i < shot->xs.size(); ++i) {
                    out.xy.push_back(shot->xs[i]);
                    out.xy.push_back(shot->ys[i]);
                    out.yaw.push_back(shot->yaws[i]);
                }
            }
            continue;
        }
        if (n.prim < 0 || n.parent < 0) {
            out.xy.push_back(n.x);
            out.xy.push_back(n.y);
            out.yaw.push_back(n.yaw);
            continue;
        }
        const Node& parent = nodes[n.parent];
        emit_prim(out, parent.x, parent.y, parent.yaw, n.prim);
    }
    if (out.xy.size() < 4) return out;
    PathOut compact;
    compact.xy.push_back(out.xy[0]);
    compact.xy.push_back(out.xy[1]);
    compact.yaw.push_back(out.yaw.empty() ? 0.f : out.yaw[0]);
    for (size_t i = 1; i < out.yaw.size(); ++i) {
        float x = out.xy[2 * i];
        float y = out.xy[2 * i + 1];
        float px = compact.xy[compact.xy.size() - 2];
        float py = compact.xy.back();
        if (std::hypot(x - px, y - py) > 1e-3f) {
            compact.xy.push_back(x);
            compact.xy.push_back(y);
            compact.yaw.push_back(out.yaw[i]);
        }
    }
    float length = 0.f;
    for (size_t i = 2; i < compact.xy.size(); i += 2) {
        length += std::hypot(compact.xy[i] - compact.xy[i - 2], compact.xy[i + 1] - compact.xy[i - 1]);
    }
    compact.length = length;
    return compact;
}

struct SearchResult {
    PathOut path;
    int expansions = 0;
    int states = 0;
    bool ok = false;
};

SearchResult search(float x, float y, float yaw, float gx, float gy) {
    SearchResult result;
    int H = g_map.H;
    int W = g_map.W;
    if (++g_gen == 0) {
        std::fill(g_tab.begin(), g_tab.end(), Stamp{0, 0.f});
        g_gen = 1;
    }
    std::vector<Node> nodes;
    nodes.reserve(131072);
    nodes.push_back(Node{x, y, yaw, 0.f, -1, -1});
    int start_key = pose_index(x, y, yaw);
    if (start_key >= 0) g_tab[start_key] = Stamp{g_gen, 0.f};
    std::vector<Item> heap;
    heap.reserve(131072);
    float start_h = heuristic(x, y, gx, gy);
    push_heap(heap, Item{start_h, 0.f, 0});
    int expansions = 0;
    int states = 1;
    Shot goal_shot_pts;
    float goal_g = kInf;
    int goal_index = -1;
    int max_expand = std::max(H, W) >= 200 ? 120000 : 80000;
    const int nprim = static_cast<int>(g_prims.size());
    double t0 = now_sec();
    while (!heap.empty()) {
        Item cur = pop_heap(heap);
        // Copy: later push_back may reallocate the node buffer.
        Node node = nodes[cur.index];
        if (node.prim == -2) {
            if (cur.index == goal_index) break;
            continue;
        }
        int key = pose_index(node.x, node.y, node.yaw);
        if (key >= 0) {
            const Stamp& st = g_tab[key];
            if (st.gen == g_gen && cur.g > st.g + 1e-6f) continue;
        }
        if (goal_index >= 0 && cur.f > goal_g + 1e-6f) {
            cur.index = goal_index;
            break;
        }
        ++expansions;
        if (expansions > max_expand || now_sec() - t0 > 20.0) break;
        float travel_yaw = node.dir >= 0.f ? node.yaw : wrap(node.yaw + 3.14159265f);
        if (contains_goal(node.x, node.y, node.yaw, gx, gy) && cur.g < goal_g) {
            goal_g = cur.g;
            goal_shot_pts = Shot{};
            goal_index = static_cast<int>(nodes.size());
            nodes.push_back(Node{node.x, node.y, node.yaw, node.dir, cur.index, -2});
            push_heap(heap, Item{cur.g, cur.g, goal_index});
        }
        Shot shot = goal_shot(node.x, node.y, node.yaw, travel_yaw, gx, gy, H, W);
        if (shot.ok) {
            float g2 = cur.g + shot.cost;
            if (node.dir < 0.f) g2 += kReverseTie;
            if (g2 < goal_g) {
                goal_g = g2;
                goal_shot_pts = std::move(shot);
                goal_index = static_cast<int>(nodes.size());
                nodes.push_back(Node{gx, gy, node.yaw, node.dir, cur.index, -2});
                push_heap(heap, Item{g2, g2, goal_index});
            }
        }
        float c = std::cos(node.yaw);
        float s = std::sin(node.yaw);
        for (int i = 0; i < nprim; ++i) {
            const Prim& p = g_prims[i];
            float penalty = 0.f;
            float min_clear = 10.f;
            if (!prim_free(p, node.x, node.y, node.yaw, H, W, min_clear, penalty)) continue;
            float extra = p.cost + penalty;
            if (node.dir != 0.f && p.direction != node.dir) extra += kReverseTie;
            float g2 = cur.g + extra;
            if (g2 >= goal_g) continue;
            float ex = node.x + c * p.end_x - s * p.end_y;
            float ey = node.y + s * p.end_x + c * p.end_y;
            float eyaw = wrap(node.yaw + p.end_yaw);
            int ck = pose_index(ex, ey, eyaw);
            if (ck < 0) continue;
            Stamp& st = g_tab[ck];
            if (st.gen == g_gen && g2 >= st.g - 1e-9f) continue;
            if (st.gen != g_gen) ++states;
            st.gen = g_gen;
            st.g = g2;
            int child = static_cast<int>(nodes.size());
            nodes.push_back(Node{ex, ey, eyaw, p.direction, cur.index, i});
            float h = heuristic(ex, ey, gx, gy);
            push_heap(heap, Item{g2 + h, g2, child});
        }
        if (goal_index >= 0 && heap.empty()) break;
    }
    result.expansions = expansions;
    result.states = states;
    if (goal_index < 0) return result;
    result.path = reconstruct(nodes, goal_index, goal_shot_pts.ok ? &goal_shot_pts : nullptr);
    result.ok = result.path.yaw.size() >= 2 && result.path.length > 0.f;
    return result;
}

bool reuse_path(float x, float y, float yaw, float gx, float gy, PathOut& out) {
    if (!g_cache.valid) return false;
    if (g_cache.clearance != g_map.clearance || g_cache.H != g_map.H || g_cache.W != g_map.W) return false;
    if (std::fabs(g_cache.gx - gx) > 1e-3f || std::fabs(g_cache.gy - gy) > 1e-3f) return false;
    const int n = static_cast<int>(g_cache.yaw.size());
    if (n < 2) return false;
    float best = 1e9f;
    int seg = -1;
    float bt = 0.f;
    float bx = 0.f, by = 0.f;
    for (int i = 0; i < n - 1; ++i) {
        float ax = g_cache.xy[2 * i];
        float ay = g_cache.xy[2 * i + 1];
        float bx1 = g_cache.xy[2 * i + 2];
        float by1 = g_cache.xy[2 * i + 3];
        float vx = bx1 - ax;
        float vy = by1 - ay;
        float len2 = vx * vx + vy * vy;
        float t = 0.f;
        if (len2 > 1e-12f) {
            t = ((x - ax) * vx + (y - ay) * vy) / len2;
            if (t < 0.f) t = 0.f;
            else if (t > 1.f) t = 1.f;
        }
        float px = ax + t * vx;
        float py = ay + t * vy;
        float d = std::hypot(x - px, y - py);
        if (d < best) {
            best = d;
            seg = i;
            bt = t;
            bx = px;
            by = py;
        }
    }
    if (seg < 0 || best > 0.30f) return false;
    float hyaw = g_cache.yaw[seg];
    float tax = g_cache.xy[2 * seg + 2] - g_cache.xy[2 * seg];
    float tay = g_cache.xy[2 * seg + 3] - g_cache.xy[2 * seg + 1];
    float tyaw = std::atan2(tay, tax);
    if (std::fabs(wrap(yaw - hyaw)) > 0.90f && std::fabs(wrap(yaw - tyaw)) > 0.90f &&
        std::fabs(wrap(yaw - hyaw - 3.14159265f)) > 0.90f) {
        return false;
    }
    float sx = bx;
    float sy = by;
    if (std::hypot(x - bx, y - by) <= 0.05f) {
        sx = x;
        sy = y;
    }
    int start_vertex = seg + 1;
    if (bt <= 1e-4f) start_vertex = seg;
    out.xy.clear();
    out.yaw.clear();
    out.xy.push_back(sx);
    out.xy.push_back(sy);
    out.yaw.push_back(std::hypot(x - bx, y - by) <= 0.05f ? yaw : g_cache.yaw[seg]);
    for (int i = start_vertex; i < n; ++i) {
        float px = g_cache.xy[2 * i];
        float py = g_cache.xy[2 * i + 1];
        float lx = out.xy[out.xy.size() - 2];
        float ly = out.xy.back();
        if (std::hypot(px - lx, py - ly) <= 1e-3f) continue;
        out.xy.push_back(px);
        out.xy.push_back(py);
        out.yaw.push_back(g_cache.yaw[i]);
    }
    if (out.yaw.size() < 2) return false;
    // The nudged head must stay outside inflation. The suffix was already checked.
    if (std::hypot(sx - bx, sy - by) > 1e-4f) {
        float head_yaw = out.yaw[0];
        if (body_blocked(sx, sy, head_yaw, g_map.H, g_map.W)) return false;
        float nx = out.xy[2];
        float ny = out.xy[3];
        int steps = std::max(1, static_cast<int>(std::ceil(std::hypot(nx - sx, ny - sy) / kSampleDs)));
        for (int i = 1; i < steps; ++i) {
            float t = static_cast<float>(i) / static_cast<float>(steps);
            float mx = sx + (nx - sx) * t;
            float my = sy + (ny - sy) * t;
            if (body_blocked(mx, my, head_yaw, g_map.H, g_map.W)) return false;
        }
    }
    float length = 0.f;
    for (size_t i = 2; i < out.xy.size(); i += 2) {
        length += std::hypot(out.xy[i] - out.xy[i - 2], out.xy[i + 1] - out.xy[i - 1]);
    }
    out.length = length;
    return length > 0.f;
}

void remember(const PathOut& path) {
    g_cache.clearance = g_map.clearance;
    g_cache.H = g_map.H;
    g_cache.W = g_map.W;
    g_cache.gx = g_map.gx;
    g_cache.gy = g_map.gy;
    g_cache.xy = path.xy;
    g_cache.yaw = path.yaw;
    g_cache.valid = path.yaw.size() >= 2;
}

float min_clearance(const float* xy, const float* yaw, int n) {
    float worst = 10.f;
    int H = g_map.H;
    int W = g_map.W;
    for (int i = 0; i < n; ++i) {
        float c = std::cos(yaw[i]);
        float s = std::sin(yaw[i]);
        const float along[4] = {0.f, kNose, 0.f, 0.f};
        const float lat[4] = {0.f, 0.f, kSide, -kSide};
        for (int k = 0; k < 4; ++k) {
            float px = xy[2 * i] + along[k] * c - lat[k] * s;
            float py = xy[2 * i + 1] + along[k] * s + lat[k] * c;
            worst = std::min(worst, clearance_at(px, py, H, W));
        }
    }
    return worst;
}

}  // namespace

extern "C" {

struct CSStats {
    int expansions;
    int states;
    int points;
    int mode;
    float seconds;
    float length;
    float min_clear;
    float table_seconds;
    int prims;
};

int cs_prim_count() {
    build_prims();
    return static_cast<int>(g_prims.size());
}

int cs_axle_count() {
    build_prims();
    return static_cast<int>(g_axle.size());
}

void cs_clear_path() { g_cache.valid = false; }

void cs_clear_all() {
    g_cache.valid = false;
    g_map.valid = false;
    g_table_seconds = 0.0;
}

float cs_prepare(const float* clearance, int H, int W, float gx, float gy) {
    double t0 = now_sec();
    ensure_map(clearance, H, W, gx, gy);
    return static_cast<float>(now_sec() - t0);
}

void cs_plan(const float* clearance, int H, int W,
             float x, float y, float yaw, float gx, float gy,
             float* out_xy, float* out_yaw, int cap, CSStats* stats) {
    double t0 = now_sec();
    ensure_map(clearance, H, W, gx, gy);
    PathOut reused;
    int mode = 3;
    int expansions = 0;
    int states = 0;
    PathOut path;
    if (reuse_path(x, y, yaw, gx, gy, reused)) {
        path = std::move(reused);
        mode = 0;
    } else {
        float dist = std::hypot(gx - x, gy - y);
        if (dist <= 3.2f) {
            float travel = yaw;
            Shot shot = goal_shot(x, y, yaw, travel, gx, gy, H, W);
            if (shot.ok && shot.xs.size() >= 2) {
                path.xy.reserve(shot.xs.size() * 2);
                path.yaw.reserve(shot.xs.size());
                for (size_t i = 0; i < shot.xs.size(); ++i) {
                    path.xy.push_back(shot.xs[i]);
                    path.xy.push_back(shot.ys[i]);
                    path.yaw.push_back(shot.yaws[i]);
                }
                path.length = 0.f;
                for (size_t i = 1; i < shot.xs.size(); ++i) {
                    path.length += std::hypot(shot.xs[i] - shot.xs[i - 1], shot.ys[i] - shot.ys[i - 1]);
                }
                mode = 1;
                if (!g_cache.valid) remember(path);
            }
        }
        if (mode != 1) {
            SearchResult found = search(x, y, yaw, gx, gy);
            expansions = found.expansions;
            states = found.states;
            if (found.ok) {
                path = std::move(found.path);
                mode = 2;
                remember(path);
            }
        }
    }
    int n = static_cast<int>(path.yaw.size());
    if (n > cap) n = cap;
    for (int i = 0; i < n; ++i) {
        out_xy[2 * i] = path.xy[2 * i];
        out_xy[2 * i + 1] = path.xy[2 * i + 1];
        out_yaw[i] = path.yaw[i];
    }
    if (stats) {
        stats->expansions = expansions;
        stats->states = states;
        stats->points = n;
        stats->mode = (n >= 2) ? mode : 3;
        stats->seconds = static_cast<float>(now_sec() - t0);
        stats->length = (n >= 2) ? path.length : 0.f;
        stats->min_clear = (n >= 2 && g_map.valid) ? min_clearance(out_xy, out_yaw, n) : 0.f;
        stats->table_seconds = static_cast<float>(g_table_seconds);
        stats->prims = static_cast<int>(g_prims.size());
    }
}

float cs_min_clearance(const float* xy, const float* yaw, int n) {
    if (!g_map.valid || n <= 0) return 0.f;
    return min_clearance(xy, yaw, n);
}

}  // extern "C"
