// Kinodynamic A* for the bicycle. State is (x, y, theta, v). Edge cost is travel
// time. A primitive is kept only when |steer| stays inside the stop and
// |v^2 * kappa| stays inside a_lat. The map and the goal are static, so the
// holonomic distance field is built once. A later call whose start lies on the
// previous solution splices that kinodynamic path after one analytic shot.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <queue>
#include <string>
#include <vector>

#include <immintrin.h>
#include <omp.h>
#include <time.h>

namespace {

constexpr double kCell = 0.1;
constexpr double kWheel = 0.16;
constexpr double kSteerMax = 0.5;
constexpr double kVMax = 5.0;
constexpr double kVMin = -5.0;
constexpr double kALat = 6.0;
constexpr double kALon = 8.0;
constexpr int kNTheta = 16;
constexpr double kThetaRes = 2.0 * M_PI / kNTheta;
constexpr double kXyRes = 0.50;
constexpr double kStep = 0.60;
constexpr double kStepTight = 0.40;
constexpr double kInflation = 0.10;
constexpr double kMinClear = kInflation / kCell;
constexpr double kKappaMax = std::tan(kSteerMax) / kWheel;
constexpr double kGoalReach = 0.42;
constexpr double kShotAlign = 0.32;
constexpr double kSpeeds[] = {-1.5, -0.7, 0.0, 0.7, 1.5, 2.4, 3.4, 4.4, 5.0};
constexpr int kNV = 9;
constexpr double kSteers[] = {0.0, 0.05, -0.05, 0.10, -0.10, 0.20, -0.20, 0.35, -0.35, 0.50, -0.50};
constexpr int kNSteer = 11;
constexpr int kMaxPts = 16384;

double wrap_pi(double angle) {
    angle = std::fmod(angle + M_PI, 2.0 * M_PI);
    if (angle < 0.0) angle += 2.0 * M_PI;
    return angle - M_PI;
}

double kappa_of(double steer) { return std::tan(steer) / kWheel; }

bool curvature_ok(double speed, double steer) {
    const double kappa = kappa_of(steer);
    if (std::fabs(kappa) > kKappaMax + 1e-9) return false;
    return std::fabs(speed * speed * kappa) <= kALat + 1e-6;
}

double now_s() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

// #region agent log
void dbg_kino(const char* hypothesis, const char* branch, int exp, int n, double cost, double pre_gap,
              double max_step, double x, double y, double corridor) {
    FILE* f = std::fopen("/opt/leo/.cursor/debug-d99f02.log", "a");
    if (!f) return;
    std::fprintf(
        f,
        "{\"sessionId\":\"d99f02\",\"hypothesisId\":\"%s\",\"location\":\"kino_search.cpp\","
        "\"message\":\"%s\",\"data\":{\"exp\":%d,\"pts\":%d,\"cost\":%.3f,\"pre_gap\":%.3f,"
        "\"max_step\":%.3f,\"x\":%.3f,\"y\":%.3f,\"corridor\":%.2f},\"timestamp\":%.0f}\n",
        hypothesis, branch, exp, n, cost, pre_gap, max_step, x, y, corridor, now_s() * 1000.0);
    std::fclose(f);
}
// #endregion

struct Sample {
    double x, y;
};

struct Prim {
    int v1;
    int n;
    int off;
    double duration;
    double dx, dy, dyaw;
};

struct Item {
    double f, h, g;
    int seq;
    int key;
    bool operator>(const Item& o) const {
        if (f != o.f) return f > o.f;
        if (h != o.h) return h > o.h;
        if (g != o.g) return g > o.g;
        return seq > o.seq;
    }
};

struct Warm {
    std::vector<double> x, y, v, t_from;
    double total = 0.0;
    double corridor = 0.0;
    bool ok = false;
};

struct Cache {
    std::string name;
    int goal_row = -1;
    int goal_col = -1;
    int height = 0;
    int width = 0;
    std::vector<float> clearance;
    std::vector<float> field;
    std::vector<float> guide_yaw;
    std::vector<int> holo_parent;
    bool field_ok = false;
    Warm warm;

    int nx = 0;
    int ny = 0;
    int nstates = 0;
    std::vector<uint32_t> stamp;
    std::vector<float> gscore;
    std::vector<uint8_t> closed;
    std::vector<int> parent;
    std::vector<int> came;
    std::vector<float> sx, sy, syaw;
    uint32_t gen = 1;
};

Cache g_cache;
double g_w_dist = 1.5;
std::vector<Prim> g_prims;
std::vector<Sample> g_samples;
std::vector<int> g_by_v[kNV];
bool g_prims_ok = false;

void build_primitives() {
    if (g_prims_ok) return;
    g_prims.clear();
    g_samples.clear();
    for (int i = 0; i < kNV; ++i) g_by_v[i].clear();
    for (int i0 = 0; i0 < kNV; ++i0) {
        const double v0 = kSpeeds[i0];
        for (int i1 = 0; i1 < kNV; ++i1) {
            const double v1 = kSpeeds[i1];
            if (std::abs(i1 - i0) > 2 || (v0 * v1 < 0.0)) continue;
            if (std::fabs(v0) < 1e-9 && std::fabs(v1) < 1e-9) continue;
            for (int is = 0; is < kNSteer; ++is) {
                const double steer = kSteers[is];
                if (!curvature_ok(v0, steer) || !curvature_ok(v1, steer)) continue;
                const double step = std::fabs(steer) >= 0.30 ? kStepTight : kStep;
                const double v_avg = 0.5 * (v0 + v1);
                if (std::fabs(v_avg) < 0.20) continue;
                const double duration = step / std::fabs(v_avg);
                if (std::fabs(v1 - v0) > kALon * duration + 1e-6) continue;
                const int n = step < 0.5 ? 8 : 10;
                const double dt = duration / n;
                const double tan_steer = std::tan(steer);
                double x = 0.0, y = 0.0, yaw = 0.0;
                std::vector<Sample> local;
                local.reserve(n);
                bool good = true;
                for (int k = 0; k < n; ++k) {
                    const double v = v0 + (v1 - v0) * ((k + 0.5) / n);
                    if (!curvature_ok(v, steer)) {
                        good = false;
                        break;
                    }
                    x += v * std::cos(yaw) * dt;
                    y += v * std::sin(yaw) * dt;
                    yaw += v * tan_steer / kWheel * dt;
                    local.push_back({x, y});
                }
                if (!good || static_cast<int>(local.size()) != n) continue;
                if (std::hypot(x, y) < 0.08) continue;
                Prim prim;
                prim.v1 = i1;
                prim.n = n;
                prim.off = static_cast<int>(g_samples.size());
                prim.duration = duration;
                prim.dx = x;
                prim.dy = y;
                prim.dyaw = yaw;
                g_prims.push_back(prim);
                g_samples.insert(g_samples.end(), local.begin(), local.end());
                g_by_v[i0].push_back(static_cast<int>(g_prims.size()) - 1);
            }
        }
    }
    g_prims_ok = true;
}

int nearest_speed(double speed) {
    int best = 0;
    double best_d = 1e9;
    for (int i = 0; i < kNV; ++i) {
        const double gap = std::fabs(kSpeeds[i] - speed);
        if (gap < best_d) {
            best_d = gap;
            best = i;
        }
    }
    return best;
}

void ensure_states(Cache& cache, int height, int width) {
    const double max_x = width * kCell;
    const double max_y = height * kCell;
    const int nx = static_cast<int>(std::ceil(max_x / kXyRes));
    const int ny = static_cast<int>(std::ceil(max_y / kXyRes));
    const int nstates = nx * ny * kNTheta * kNV;
    if (nstates <= cache.nstates && cache.nx == nx && cache.ny == ny) return;
    cache.nx = nx;
    cache.ny = ny;
    cache.nstates = nstates;
    cache.stamp.assign(nstates, 0);
    cache.gscore.assign(nstates, 0.f);
    cache.closed.assign(nstates, 0);
    cache.parent.assign(nstates, -1);
    cache.came.assign(nstates, -1);
    cache.sx.assign(nstates, 0.f);
    cache.sy.assign(nstates, 0.f);
    cache.syaw.assign(nstates, 0.f);
    cache.gen = 1;
}

void bump_gen(Cache& cache) {
    if (cache.gen == 0xffffffffu) {
        std::fill(cache.stamp.begin(), cache.stamp.end(), 0);
        cache.gen = 1;
    } else {
        ++cache.gen;
    }
}

inline void activate(Cache& cache, int key) {
    if (cache.stamp[key] != cache.gen) {
        cache.stamp[key] = cache.gen;
        cache.gscore[key] = std::numeric_limits<float>::infinity();
        cache.closed[key] = 0;
        cache.parent[key] = -1;
        cache.came[key] = -1;
    }
}

struct MapView {
    const float* clear;
    int height;
    int width;
    double max_x;
    double max_y;
    double inv_cell;
    int h1;
    const uint8_t* corridor;  // nullable
    double min_clear;
    double gx, gy;
    double start_x, start_y;
};

inline int cell_of(const MapView& map, double x, double y) {
    if (x < 0.0 || y < 0.0 || x >= map.max_x || y >= map.max_y) return -1;
    const int col = static_cast<int>(x * map.inv_cell);
    const int row = map.h1 - static_cast<int>(y * map.inv_cell);
    if (row < 0 || col < 0 || row >= map.height || col >= map.width) return -1;
    return row * map.width + col;
}

inline bool hit_cell(const MapView& map, int idx, double x, double y) {
    if (idx < 0) return true;
    const float room = map.clear[idx];
    if (room >= map.min_clear) return false;
    const double dx = x - map.gx;
    const double dy = y - map.gy;
    if (dx * dx + dy * dy <= kGoalReach * kGoalReach && room >= kMinClear) return false;
    const double sx = x - map.start_x;
    const double sy = y - map.start_y;
    if (room > 0.f && sx * sx + sy * sy <= 0.30 * 0.30) return false;
    return true;
}

inline bool in_corridor(const MapView& map, int idx) {
    if (map.corridor == nullptr) return idx >= 0;
    if (idx < 0) return false;
    return map.corridor[idx] != 0;
}

// AVX2 evaluates four body-frame samples. A hit still rejects the primitive;
// checking four at a time does not change the accept/reject result.
bool samples_blocked(const MapView& map, double x, double y, double c, double s, int off, int n) {
    const Sample* samp = g_samples.data() + off;
    int i = 0;
    for (; i + 3 < n; i += 4) {
        alignas(32) double px[4], py[4], wx[4], wy[4];
        for (int k = 0; k < 4; ++k) {
            px[k] = samp[i + k].x;
            py[k] = samp[i + k].y;
        }
        const __m256d pxv = _mm256_load_pd(px);
        const __m256d pyv = _mm256_load_pd(py);
        const __m256d cv = _mm256_set1_pd(c);
        const __m256d sv = _mm256_set1_pd(s);
        const __m256d xv = _mm256_set1_pd(x);
        const __m256d yv = _mm256_set1_pd(y);
        const __m256d wxv = _mm256_add_pd(xv, _mm256_sub_pd(_mm256_mul_pd(cv, pxv), _mm256_mul_pd(sv, pyv)));
        const __m256d wyv = _mm256_add_pd(yv, _mm256_add_pd(_mm256_mul_pd(sv, pxv), _mm256_mul_pd(cv, pyv)));
        _mm256_store_pd(wx, wxv);
        _mm256_store_pd(wy, wyv);
        for (int k = 0; k < 4; ++k) {
            const int idx = cell_of(map, wx[k], wy[k]);
            if (!in_corridor(map, idx) || hit_cell(map, idx, wx[k], wy[k])) return true;
        }
    }
    for (; i < n; ++i) {
        const double wx = x + c * samp[i].x - s * samp[i].y;
        const double wy = y + s * samp[i].x + c * samp[i].y;
        const int idx = cell_of(map, wx, wy);
        if (!in_corridor(map, idx) || hit_cell(map, idx, wx, wy)) return true;
    }
    return false;
}

int pack_key(const Cache& cache, double x, double y, double yaw, int iv) {
    const int ix = static_cast<int>(x / kXyRes);
    const int iy = static_cast<int>(y / kXyRes);
    if (ix < 0 || iy < 0 || ix >= cache.nx || iy >= cache.ny) return -1;
    const double wrapped = wrap_pi(yaw);
    int it = static_cast<int>(std::floor((wrapped + M_PI) / kThetaRes + 0.5));
    it %= kNTheta;
    if (it < 0) it += kNTheta;
    return ((iy * cache.nx + ix) * kNTheta + it) * kNV + iv;
}

double heuristic_at(const Cache& cache, const MapView& map, double x, double y, double yaw) {
    const int idx = cell_of(map, x, y);
    double dist;
    double dir;
    if (idx < 0 || !std::isfinite(cache.field[idx])) {
        dist = std::hypot(map.gx - x, map.gy - y);
        dir = std::atan2(map.gy - y, map.gx - x);
    } else {
        dist = cache.field[idx];
        dir = cache.guide_yaw[idx];
    }
    // Prefer the heading that follows the obstacle-aware gradient. The penalty is
    // small next to a wrong-way detour, and it keeps the 4D queue on one heading.
    const double err_f = std::fabs(wrap_pi(dir - yaw));
    const double err_r = std::fabs(wrap_pi(dir + M_PI - yaw));
    // KINO_W / KINO_H tune the inadmissible part. Defaults still follow the
    // obstacle distance first and only break heading ties strongly enough
    // that one corridor heading is expanded.
    static const double w_head = std::getenv("KINO_H") ? std::atof(std::getenv("KINO_H")) : 0.0;
    return g_w_dist * dist / kVMax + w_head * std::min(err_f, err_r);
}

struct Shot {
    double duration = 0.0;
    std::vector<double> x, y, v;
    bool ok = false;
};

Shot shoot(const MapView& map, double x, double y, double yaw, double speed, double tx, double ty) {
    Shot shot;
    const double dx = tx - x;
    const double dy = ty - y;
    const double dist = std::hypot(dx, dy);
    if (dist < 1e-4) {
        shot.ok = true;
        shot.duration = 0.0;
        shot.x.push_back(tx);
        shot.y.push_back(ty);
        shot.v.push_back(0.0);
        return shot;
    }
    const double heading = std::atan2(dy, dx);
    const double err = wrap_pi(heading - yaw);
    const double behind = wrap_pi(err - M_PI);
    const bool forward = std::fabs(err) <= kShotAlign;
    const bool reverse = std::fabs(behind) <= kShotAlign && speed <= 0.35;
    const bool near = dist <= kGoalReach;
    if (!(forward || reverse || near)) return shot;
    double face = yaw;
    if (forward || !reverse) face = heading;
    else face = wrap_pi(heading + M_PI);
    if (near && !forward && !reverse) face = yaw;
    const int n = std::max(1, static_cast<int>(dist / 0.10));
    for (int step = 1; step <= n; ++step) {
        const double t = static_cast<double>(step) / n;
        const double px = x + dx * t;
        const double py = y + dy * t;
        const int idx = cell_of(map, px, py);
        if (hit_cell(map, idx, px, py)) return Shot{};
        shot.x.push_back(px);
        shot.y.push_back(py);
    }
    if (shot.x.empty()) {
        shot.x.push_back(tx);
        shot.y.push_back(ty);
    }
    shot.x.back() = tx;
    shot.y.back() = ty;
    const bool going_forward = forward || !reverse;
    double time_speed = speed;
    if (!going_forward) time_speed = speed;
    const double cover_v = std::min(std::fabs(time_speed), kVMax);
    double duration;
    if (dist <= 1e-6) duration = 0.0;
    else if (cover_v >= kVMax - 1e-6) duration = dist / kVMax;
    else {
        const double d_acc = (kVMax * kVMax - cover_v * cover_v) / (2.0 * kALon);
        if (d_acc >= dist) duration = (-cover_v + std::sqrt(cover_v * cover_v + 2.0 * kALon * dist)) / kALon;
        else {
            const double t_acc = (kVMax - cover_v) / kALon;
            duration = t_acc + (dist - d_acc) / kVMax;
        }
    }
    double sign = (!forward && reverse) ? -1.0 : 1.0;
    if (near && !forward && !reverse) sign = std::fabs(err) <= 0.5 * M_PI ? 1.0 : -1.0;
    const double cruise = std::min(kVMax, std::max(std::fabs(speed), 0.6));
    double v = speed;
    double prev_x = x, prev_y = y;
    for (size_t i = 0; i < shot.x.size(); ++i) {
        const double ds = std::hypot(shot.x[i] - prev_x, shot.y[i] - prev_y);
        const double target = sign * cruise;
        double dt;
        if (ds > 1e-6 && std::fabs(v) > 1e-3) dt = ds / std::max(std::fabs(v), 0.3);
        else dt = 0.05;
        const double dv = std::max(-kALon * dt, std::min(kALon * dt, target - v));
        v = std::max(kVMin, std::min(kVMax, v + dv));
        shot.v.push_back(v);
        prev_x = shot.x[i];
        prev_y = shot.y[i];
    }
    shot.duration = duration;
    shot.ok = true;
    (void)face;
    return shot;
}

int nearest_warm(const Warm& warm, double x, double y, double max_dist, double* out_d2) {
    if (!warm.ok) return -1;
    const double max_d2 = max_dist * max_dist;
    double best_d2 = max_d2;
    double best_t = 1e300;
    int best = -1;
    const int n = static_cast<int>(warm.x.size());
    for (int i = 0; i < n; ++i) {
        const double dx = warm.x[i] - x;
        const double dy = warm.y[i] - y;
        const double d2 = dx * dx + dy * dy;
        const double remain = warm.total - warm.t_from[i];
        if (d2 < best_d2 - 1e-12 || (std::fabs(d2 - best_d2) <= 1e-12 && remain < best_t)) {
            best_d2 = d2;
            best_t = remain;
            best = i;
        }
    }
    if (best < 0) return -1;
    if (out_d2) *out_d2 = best_d2;
    return best;
}

struct Found {
    bool ok = false;
    int expansions = 0;
    double time_s = 0.0;
    double corridor = 0.0;
    double pre_gap = 0.0;
    double max_step = 0.0;
    std::vector<double> x, y, v;
};

double detour_m() {
    static const double value = []() {
        const char* env = std::getenv("KINO_DETOUR");
        return env ? std::atof(env) : 0.0;
    }();
    return value;
}

Found search(Cache& cache, MapView map, double sx, double sy, double syaw, double sv, int expand_cap, double time_budget, bool allow_warm, bool stop_when_warm) {
    Found found;
    const double kDetour = detour_m();
    ensure_states(cache, map.height, map.width);
    bump_gen(cache);
    const int start_iv = nearest_speed(sv);
    const int start_key = pack_key(cache, sx, sy, syaw, start_iv);
    if (start_key < 0) return found;
    activate(cache, start_key);
    cache.gscore[start_key] = 0.f;
    cache.sx[start_key] = static_cast<float>(sx);
    cache.sy[start_key] = static_cast<float>(sy);
    cache.syaw[start_key] = static_cast<float>(syaw);
    cache.parent[start_key] = -1;
    const double h0 = heuristic_at(cache, map, sx, sy, syaw);
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> heap;
    heap.push({h0, h0, 0.0, 0, start_key});
    double best_cost = std::numeric_limits<double>::infinity();
    int best_key = -1;
    int best_warm = -1;
    int best_at = -1;
    Shot best_shot;
    int expansions = 0;
    int seq = 1;
    const double t_limit = now_s() + time_budget;
    const Warm& warm = cache.warm;

    while (!heap.empty() && expansions < expand_cap) {
        const Item cur = heap.top();
        heap.pop();
        const int key = cur.key;
        if (cache.stamp[key] != cache.gen) continue;
        if (cur.g > static_cast<double>(cache.gscore[key]) + 1e-7) continue;
        if (cache.closed[key]) continue;
        if (cur.f >= best_cost) break;
        if ((expansions & 255) == 0 && now_s() > t_limit) break;
        cache.closed[key] = 1;
        ++expansions;
        const double x = cache.sx[key];
        const double y = cache.sy[key];
        const double yaw = cache.syaw[key];
        const int iv = key % kNV;
        const double speed = kSpeeds[iv];
        const double g = cur.g;

        Shot goal_shot = shoot(map, x, y, yaw, speed, map.gx, map.gy);
        if (goal_shot.ok) {
            const double total = g + goal_shot.duration;
            if (total < best_cost) {
                best_cost = total;
                best_key = key;
                best_warm = -1;
                best_shot = std::move(goal_shot);
                best_at = expansions;
            }
        }
        if (allow_warm && warm.ok) {
            double d2 = 0.0;
            const int wi = nearest_warm(warm, x, y, kGoalReach, &d2);
            if (wi >= 0) {
                Shot join = shoot(map, x, y, yaw, speed, warm.x[wi], warm.y[wi]);
                if (join.ok) {
                    const double remain = warm.total - warm.t_from[wi];
                    const double total = g + join.duration + std::max(0.0, remain);
                    if (total < best_cost) {
                        best_cost = total;
                        best_key = key;
                        best_warm = wi;
                        best_shot = std::move(join);
                    }
                }
            }
        }
        if (stop_when_warm && best_warm >= 0) break;

        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        const auto& bucket = g_by_v[iv];
        for (int prim_id : bucket) {
            const Prim& prim = g_prims[prim_id];
            const double ex = x + c * prim.dx - s * prim.dy;
            const double ey = y + s * prim.dx + c * prim.dy;
            const double eyaw = wrap_pi(yaw + prim.dyaw);
            const int eidx = cell_of(map, ex, ey);
            if (!in_corridor(map, eidx) || hit_cell(map, eidx, ex, ey)) continue;
            if (kDetour > 0.0 && eidx >= 0) {
                const int cidx = cell_of(map, x, y);
                if (cidx >= 0 && std::isfinite(cache.field[eidx]) && std::isfinite(cache.field[cidx]) &&
                    cache.field[eidx] > cache.field[cidx] + kDetour) {
                    continue;
                }
            }
            if (samples_blocked(map, x, y, c, s, prim.off, prim.n)) continue;
            const int nkey = pack_key(cache, ex, ey, eyaw, prim.v1);
            if (nkey < 0 || nkey == key) continue;
            const double ng = g + prim.duration;
            activate(cache, nkey);
            if (ng >= static_cast<double>(cache.gscore[nkey])) continue;
            cache.gscore[nkey] = static_cast<float>(ng);
            cache.parent[nkey] = key;
            cache.came[nkey] = prim_id;
            cache.sx[nkey] = static_cast<float>(ex);
            cache.sy[nkey] = static_cast<float>(ey);
            cache.syaw[nkey] = static_cast<float>(eyaw);
            const double nh = heuristic_at(cache, map, ex, ey, eyaw);
            heap.push({ng + nh, nh, ng, seq, nkey});
            ++seq;
        }
    }
    found.expansions = expansions;
    if (std::getenv("KINO_LOG") != nullptr) {
        std::fprintf(stderr, "  node-exp=%d best_at=%d cost=%.3f\n", expansions, best_at, best_cost);
    }
    if (best_key < 0) return found;

    std::vector<int> keys;
    int cursor = best_key;
    int guard = 0;
    while (cursor >= 0 && guard < 100000) {
        keys.push_back(cursor);
        if (cache.parent[cursor] < 0 || cache.stamp[cursor] != cache.gen) break;
        cursor = cache.parent[cursor];
        ++guard;
    }
    std::reverse(keys.begin(), keys.end());
    std::vector<double> px, py, pv;
    px.push_back(cache.sx[keys[0]]);
    py.push_back(cache.sy[keys[0]]);
    pv.push_back(kSpeeds[keys[0] % kNV]);
    std::vector<double> tstamp;
    tstamp.push_back(0.0);
    for (size_t e = 0; e + 1 < keys.size(); ++e) {
        const int prim_id = cache.came[keys[e + 1]];
        if (prim_id < 0) continue;
        const Prim& prim = g_prims[prim_id];
        const double x = cache.sx[keys[e]];
        const double y = cache.sy[keys[e]];
        const double yaw = cache.syaw[keys[e]];
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        const double v0 = kSpeeds[keys[e] % kNV];
        const double v1 = kSpeeds[keys[e + 1] % kNV];
        const double t0 = tstamp.back();
        for (int i = 1; i <= prim.n; ++i) {
            const Sample& samp = g_samples[prim.off + i - 1];
            px.push_back(x + c * samp.x - s * samp.y);
            py.push_back(y + s * samp.x + c * samp.y);
            pv.push_back(v0 + (v1 - v0) * (static_cast<double>(i) / prim.n));
            tstamp.push_back(t0 + prim.duration * (static_cast<double>(i) / prim.n));
        }
    }
    const double t_join = tstamp.empty() ? 0.0 : tstamp.back();
    for (size_t i = 0; i < best_shot.x.size(); ++i) {
        px.push_back(best_shot.x[i]);
        py.push_back(best_shot.y[i]);
        pv.push_back(best_shot.v[i]);
        const double frac = best_shot.x.size() <= 1 ? 1.0 : static_cast<double>(i + 1) / best_shot.x.size();
        tstamp.push_back(t_join + best_shot.duration * frac);
    }
    if (best_warm >= 0) {
        const double t_base = tstamp.empty() ? 0.0 : tstamp.back();
        const double warm_t = warm.t_from[best_warm];
        for (int i = best_warm + 1; i < static_cast<int>(warm.x.size()); ++i) {
            px.push_back(warm.x[i]);
            py.push_back(warm.y[i]);
            pv.push_back(warm.v[i]);
            tstamp.push_back(t_base + std::max(0.0, warm.t_from[i] - warm_t));
        }
    }
    if (!px.empty()) {
        px[0] = sx;
        py[0] = sy;
        pv[0] = sv;
    }
    std::vector<char> keep(px.size(), 1);
    if (px.size() >= 2) {
        double prev_x = px[0], prev_y = py[0];
        for (size_t i = 1; i < px.size(); ++i) {
            if (std::hypot(px[i] - prev_x, py[i] - prev_y) < 0.02) keep[i] = 0;
            else {
                prev_x = px[i];
                prev_y = py[i];
            }
        }
        keep.front() = 1;
        keep.back() = 1;
    }
    found.x.clear();
    found.y.clear();
    found.v.clear();
    std::vector<double> kept_t;
    for (size_t i = 0; i < px.size(); ++i) {
        if (!keep[i]) continue;
        found.x.push_back(px[i]);
        found.y.push_back(py[i]);
        found.v.push_back(pv[i]);
        kept_t.push_back(tstamp[i]);
    }
    if (found.x.size() < 2) return Found{};
    found.pre_gap = std::hypot(found.x.back() - map.gx, found.y.back() - map.gy);
    found.max_step = 0.0;
    for (size_t i = 1; i < found.x.size(); ++i) {
        found.max_step = std::max(
            found.max_step, std::hypot(found.x[i] - found.x[i - 1], found.y[i] - found.y[i - 1]));
    }
    found.x.back() = map.gx;
    found.y.back() = map.gy;
    found.ok = true;
    found.time_s = best_cost;
    found.expansions = expansions;
    // Stash timestamps on the warm save via time_s only; caller rebuilds t_from.
    (void)kept_t;
    return found;
}

void save_warm(Cache& cache, const Found& found) {
    Warm warm;
    warm.x = found.x;
    warm.y = found.y;
    warm.v = found.v;
    warm.corridor = found.corridor;
    warm.t_from.resize(found.x.size(), 0.0);
    for (size_t i = 1; i < found.x.size(); ++i) {
        const double ds = std::hypot(found.x[i] - found.x[i - 1], found.y[i] - found.y[i - 1]);
        const double speed = std::max(0.3, std::fabs(found.v[i - 1]));
        warm.t_from[i] = warm.t_from[i - 1] + ds / speed;
    }
    warm.total = warm.t_from.empty() ? 0.0 : warm.t_from.back();
    if (found.time_s > warm.total) warm.total = found.time_s;
    warm.ok = found.x.size() >= 2;
    cache.warm = std::move(warm);
}

void build_field(Cache& cache) {
    const int h = cache.height;
    const int w = cache.width;
    const int n = h * w;
    std::vector<uint8_t> free(n, 0);
    for (int i = 0; i < n; ++i) free[i] = cache.clearance[i] >= kMinClear ? 1 : 0;
    int gr = std::max(0, std::min(h - 1, cache.goal_row));
    int gc = std::max(0, std::min(w - 1, cache.goal_col));
    free[gr * w + gc] = 1;
    std::vector<float> dist(n, std::numeric_limits<float>::infinity());
    std::vector<int> parent(n, -1);
    using Node = std::pair<float, int>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> heap;
    const int goal = gr * w + gc;
    dist[goal] = 0.f;
    heap.push({0.f, goal});
    const int drs[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int dcs[8] = {0, 0, -1, 1, -1, 1, -1, 1};
    const float costs[8] = {
        static_cast<float>(kCell), static_cast<float>(kCell), static_cast<float>(kCell), static_cast<float>(kCell),
        static_cast<float>(kCell * std::sqrt(2.0)), static_cast<float>(kCell * std::sqrt(2.0)),
        static_cast<float>(kCell * std::sqrt(2.0)), static_cast<float>(kCell * std::sqrt(2.0))};
    while (!heap.empty()) {
        const auto [cd, u] = heap.top();
        heap.pop();
        if (cd > dist[u]) continue;
        const int r = u / w;
        const int c = u - r * w;
        for (int k = 0; k < 8; ++k) {
            const int rr = r + drs[k];
            const int cc = c + dcs[k];
            if (rr < 0 || cc < 0 || rr >= h || cc >= w) continue;
            const int v = rr * w + cc;
            if (!free[v]) continue;
            if (drs[k] != 0 && dcs[k] != 0) {
                if (!free[(r + drs[k]) * w + c] || !free[r * w + (c + dcs[k])]) continue;
            }
            const float nd = cd + costs[k];
            if (nd < dist[v]) {
                dist[v] = nd;
                parent[v] = u;
                heap.push({nd, v});
            }
        }
    }
    cache.field = std::move(dist);
    cache.holo_parent = std::move(parent);
    cache.guide_yaw.assign(n, 0.f);
    const double goaly = (h - gr - 0.5) * kCell;
    const double goalx = (gc + 0.5) * kCell;
    for (int i = 0; i < n; ++i) {
        if (!std::isfinite(cache.field[i])) {
            cache.guide_yaw[i] = 0.f;
            continue;
        }
        int cursor = i;
        for (int step = 0; step < 8; ++step) {
            const int nxt = cache.holo_parent[cursor];
            if (nxt < 0 || nxt == cursor) break;
            cursor = nxt;
        }
        const int r = i / w;
        const int c = i - r * w;
        const double x = (c + 0.5) * kCell;
        const double y = (h - r - 0.5) * kCell;
        double dir;
        if (cursor == i) dir = std::atan2(goaly - y, goalx - x);
        else {
            const int pr = cursor / w;
            const int pc = cursor - pr * w;
            dir = std::atan2((h - pr - 0.5) * kCell - y, (pc + 0.5) * kCell - x);
        }
        cache.guide_yaw[i] = static_cast<float>(dir);
    }
    cache.field_ok = true;
}

int nearest_free_index(const Cache& cache, int row, int col, float margin) {
    const int h = cache.height;
    const int w = cache.width;
    row = std::max(0, std::min(h - 1, row));
    col = std::max(0, std::min(w - 1, col));
    if (cache.clearance[row * w + col] >= margin) return row * w + col;
    const int radius = static_cast<int>(std::ceil(std::max(margin, 0.4f) / static_cast<float>(kCell))) + 8;
    const int r0 = std::max(0, row - radius);
    const int r1 = std::min(h, row + radius + 1);
    const int c0 = std::max(0, col - radius);
    const int c1 = std::min(w, col + radius + 1);
    int best = row * w + col;
    int best_d = std::numeric_limits<int>::max();
    bool any = false;
    for (int r = r0; r < r1; ++r) {
        for (int c = c0; c < c1; ++c) {
            if (cache.clearance[r * w + c] < margin) continue;
            const int d = (r - row) * (r - row) + (c - col) * (c - col);
            if (d < best_d) {
                best_d = d;
                best = r * w + c;
                any = true;
            }
        }
    }
    if (any) return best;
    best_d = std::numeric_limits<int>::max();
    for (int i = 0; i < h * w; ++i) {
        if (cache.clearance[i] < margin) continue;
        const int r = i / w;
        const int c = i - r * w;
        const int d = (r - row) * (r - row) + (c - col) * (c - col);
        if (d < best_d) {
            best_d = d;
            best = i;
        }
    }
    return best;
}

std::vector<std::pair<double, double>> astar_guide(const Cache& cache, double sx, double sy, float margin) {
    const int h = cache.height;
    const int w = cache.width;
    int row = h - 1 - static_cast<int>(std::floor(sy / kCell));
    int col = static_cast<int>(std::floor(sx / kCell));
    row = std::max(0, std::min(h - 1, row));
    col = std::max(0, std::min(w - 1, col));
    const int start = row * w + col;
    const int goal = nearest_free_index(cache, cache.goal_row, cache.goal_col, margin);
    std::vector<uint8_t> trav(h * w, 0);
    for (int i = 0; i < h * w; ++i) trav[i] = cache.clearance[i] >= margin ? 1 : 0;
    trav[start] = 1;
    if (!trav[goal]) return {};
    const int gr = goal / w;
    const int gc = goal - gr * w;
    auto octile = [&](int idx) {
        const int r = idx / w;
        const int c = idx - r * w;
        const int dr = std::abs(r - gr);
        const int dc = std::abs(c - gc);
        return std::max(dr, dc) + (std::sqrt(2.0) - 1.0) * std::min(dr, dc);
    };
    std::vector<double> g(h * w, std::numeric_limits<double>::infinity());
    std::vector<int> parent(h * w, -1);
    std::vector<uint8_t> closed(h * w, 0);
    using Node = std::pair<double, int>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> heap;
    g[start] = 0.0;
    heap.push({octile(start), start});
    bool found = false;
    const int drs[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int dcs[8] = {0, 0, -1, 1, -1, 1, -1, 1};
    const double costs[8] = {1, 1, 1, 1, std::sqrt(2.0), std::sqrt(2.0), std::sqrt(2.0), std::sqrt(2.0)};
    while (!heap.empty()) {
        const auto [f, u] = heap.top();
        heap.pop();
        (void)f;
        if (closed[u]) continue;
        if (u == goal) {
            found = true;
            break;
        }
        closed[u] = 1;
        const int r = u / w;
        const int c = u - r * w;
        const double base = g[u];
        for (int k = 0; k < 8; ++k) {
            const int rr = r + drs[k];
            const int cc = c + dcs[k];
            if (rr < 0 || cc < 0 || rr >= h || cc >= w) continue;
            const int v = rr * w + cc;
            if (!trav[v]) continue;
            const double cost = base + costs[k];
            if (cost < g[v]) {
                g[v] = cost;
                parent[v] = u;
                const int vr = v / w;
                const int vc = v - vr * w;
                const int ddr = std::abs(vr - gr);
                const int ddc = std::abs(vc - gc);
                const double hcost = std::max(ddr, ddc) + (std::sqrt(2.0) - 1.0) * std::min(ddr, ddc);
                heap.push({cost + 1.2 * hcost, v});
            }
        }
    }
    if (!found) return {};
    std::vector<int> cells;
    int cursor = goal;
    while (cursor >= 0) {
        cells.push_back(cursor);
        if (cursor == start) break;
        cursor = parent[cursor];
    }
    std::reverse(cells.begin(), cells.end());
    std::vector<std::pair<double, double>> world;
    world.reserve(cells.size());
    for (int idx : cells) {
        const int r = idx / w;
        const int c = idx - r * w;
        world.push_back({(c + 0.5) * kCell, (h - r - 0.5) * kCell});
    }
    return world;
}

std::vector<std::pair<double, double>> holo_guide(const Cache& cache, double sx, double sy) {
    const int h = cache.height;
    const int w = cache.width;
    int row = h - 1 - static_cast<int>(std::floor(sy / kCell));
    int col = static_cast<int>(std::floor(sx / kCell));
    row = std::max(0, std::min(h - 1, row));
    col = std::max(0, std::min(w - 1, col));
    auto free_at = [&](int r, int c) {
        if (r < 0 || c < 0 || r >= h || c >= w) return false;
        return std::isfinite(cache.field[r * w + c]);
    };
    if (!free_at(row, col)) {
        bool got = false;
        int best_d = 1e9;
        int br = row, bc = col;
        for (int r = std::max(0, row - 8); r <= std::min(h - 1, row + 8); ++r) {
            for (int c = std::max(0, col - 8); c <= std::min(w - 1, col + 8); ++c) {
                if (!free_at(r, c)) continue;
                const int d = (r - row) * (r - row) + (c - col) * (c - col);
                if (d < best_d) {
                    best_d = d;
                    br = r;
                    bc = c;
                    got = true;
                }
            }
        }
        if (!got) return {};
        row = br;
        col = bc;
    }
    const int goal = std::max(0, std::min(h - 1, cache.goal_row)) * w + std::max(0, std::min(w - 1, cache.goal_col));
    std::vector<std::pair<double, double>> world;
    int cursor = row * w + col;
    int guard = 0;
    while (cursor >= 0 && guard < h * w + 2) {
        const int r = cursor / w;
        const int c = cursor - r * w;
        world.push_back({(c + 0.5) * kCell, (h - r - 0.5) * kCell});
        if (cursor == goal) break;
        const int nxt = cache.holo_parent[cursor];
        if (nxt == cursor) break;
        cursor = nxt;
        ++guard;
    }
    if (world.size() < 2) return {};
    return world;
}

void edt_1d(const float* f, float* d, int n, int* v, float* z) {
    int k = 0;
    v[0] = 0;
    z[0] = -1e20f;
    z[1] = 1e20f;
    for (int q = 1; q < n; ++q) {
        float s = ((f[q] + static_cast<float>(q) * q) - (f[v[k]] + static_cast<float>(v[k]) * v[k])) /
                  (2.f * q - 2.f * v[k]);
        while (s <= z[k]) {
            --k;
            s = ((f[q] + static_cast<float>(q) * q) - (f[v[k]] + static_cast<float>(v[k]) * v[k])) /
                (2.f * q - 2.f * v[k]);
        }
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = 1e20f;
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[k + 1] < q) ++k;
        const int vk = v[k];
        d[q] = static_cast<float>(q - vk) * static_cast<float>(q - vk) + f[vk];
    }
}

std::vector<uint8_t> corridor_mask(const Cache& cache, const std::vector<std::pair<double, double>>& guide, double radius, double sx, double sy, double gx, double gy) {
    const int h = cache.height;
    const int w = cache.width;
    const int n = h * w;
    std::vector<uint8_t> painted(n, 0);
    auto paint = [&](double x, double y) {
        const int col = static_cast<int>(std::floor(x / kCell));
        const int row = h - 1 - static_cast<int>(std::floor(y / kCell));
        if (row >= 0 && col >= 0 && row < h && col < w) painted[row * w + col] = 1;
    };
    paint(sx, sy);
    paint(gx, gy);
    for (const auto& p : guide) paint(p.first, p.second);
    for (size_t i = 1; i < guide.size(); ++i) {
        const double ax = guide[i - 1].first, ay = guide[i - 1].second;
        const double bx = guide[i].first, by = guide[i].second;
        const double span = std::hypot(bx - ax, by - ay);
        const int steps = std::max(1, static_cast<int>(span / 0.08));
        for (int s = 0; s <= steps; ++s) {
            const double t = static_cast<double>(s) / steps;
            paint(ax + (bx - ax) * t, ay + (by - ay) * t);
        }
    }
    const float INF = 1e20f;
    std::vector<float> tmp(n, INF);
    const int rows_n = std::max(h, w);
    // Serial distance transform. On a 256^2 grid the fork cost of a parallel
    // region is larger than the transform itself.
    std::vector<float> f(rows_n), d(rows_n), z(static_cast<size_t>(rows_n) + 1);
    std::vector<int> v(rows_n);
    for (int x = 0; x < w; ++x) {
        for (int y = 0; y < h; ++y) f[y] = painted[y * w + x] ? 0.f : INF;
        edt_1d(f.data(), d.data(), h, v.data(), z.data());
        for (int y = 0; y < h; ++y) tmp[y * w + x] = d[y];
    }
    std::vector<uint8_t> mask(n, 0);
    const float r2 = static_cast<float>((radius / kCell) * (radius / kCell));
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) f[x] = tmp[y * w + x];
        edt_1d(f.data(), d.data(), w, v.data(), z.data());
        for (int x = 0; x < w; ++x) mask[y * w + x] = d[x] <= r2 + 1e-3f ? 1 : 0;
    }
    return mask;
}

bool same_problem(const Cache& cache, const char* name, int h, int w, int gr, int gc) {
    return cache.field_ok && cache.height == h && cache.width == w && cache.goal_row == gr && cache.goal_col == gc &&
           cache.name == (name ? name : "");
}

}  // namespace

extern "C" {

int kino_primitive_count() {
    build_primitives();
    return static_cast<int>(g_prims.size());
}

void kino_clear_warm() { g_cache.warm.ok = false; }

int kino_solve(
    const float* clearance,
    int height,
    int width,
    int goal_row,
    int goal_col,
    const char* map_name,
    double x,
    double y,
    double yaw,
    double v,
    double* out_x,
    double* out_y,
    double* out_v,
    int max_pts,
    int* out_exp,
    double* out_time,
    double* out_corridor) {
    build_primitives();
    if (!same_problem(g_cache, map_name, height, width, goal_row, goal_col)) {
        g_cache = Cache{};
        g_cache.name = map_name ? map_name : "";
        g_cache.height = height;
        g_cache.width = width;
        g_cache.goal_row = goal_row;
        g_cache.goal_col = goal_col;
        g_cache.clearance.assign(clearance, clearance + static_cast<size_t>(height) * width);
        build_field(g_cache);
        ensure_states(g_cache, height, width);
    }
    // Same admissible heuristic as the Python search: distance / v_max.
    // A weight of 1.5 found a parallel corridor that the shooter tracked
    // about twice as slowly and often missed the goal hull.
    if (const char* env_w = std::getenv("KINO_W")) g_w_dist = std::atof(env_w);
    else g_w_dist = 1.0;
    v = std::max(kVMin, std::min(kVMax, v));
    const double gx = (goal_col + 0.5) * kCell;
    const double gy = (height - goal_row - 0.5) * kCell;
    MapView map;
    map.clear = g_cache.clearance.data();
    map.height = height;
    map.width = width;
    map.max_x = width * kCell;
    map.max_y = height * kCell;
    map.inv_cell = 1.0 / kCell;
    map.h1 = height - 1;
    map.corridor = nullptr;
    map.min_clear = kMinClear;
    map.gx = gx;
    map.gy = gy;
    map.start_x = x;
    map.start_y = y;

    if (g_cache.warm.ok) {
        map.min_clear = kMinClear;
        // On the previous kinodynamic path the analytic shot is the whole search.
        double near_d2 = 0.0;
        const int near_i = nearest_warm(g_cache.warm, x, y, 0.30, &near_d2);
        if (near_i >= 0 && near_d2 <= 0.30 * 0.30) {
            bool line_ok = near_d2 <= 1e-8;
            if (!line_ok) {
                const double tx = g_cache.warm.x[near_i];
                const double ty = g_cache.warm.y[near_i];
                const double dist = std::sqrt(near_d2);
                const int steps = std::max(1, static_cast<int>(dist / 0.05));
                line_ok = true;
                for (int s = 1; s <= steps; ++s) {
                    const double t = static_cast<double>(s) / steps;
                    const double px = x + (tx - x) * t;
                    const double py = y + (ty - y) * t;
                    const int idx = cell_of(map, px, py);
                    if (hit_cell(map, idx, px, py)) {
                        line_ok = false;
                        break;
                    }
                }
            }
            if (line_ok) {
                std::vector<double> ox, oy, ov;
                ox.push_back(x);
                oy.push_back(y);
                ov.push_back(v);
                const Warm& warm = g_cache.warm;
                if (std::hypot(warm.x[near_i] - x, warm.y[near_i] - y) >= 0.02) {
                    ox.push_back(warm.x[near_i]);
                    oy.push_back(warm.y[near_i]);
                    ov.push_back(warm.v[near_i]);
                }
                for (int i = near_i + 1; i < static_cast<int>(warm.x.size()); ++i) {
                    if (std::hypot(warm.x[i] - ox.back(), warm.y[i] - oy.back()) < 0.02) continue;
                    ox.push_back(warm.x[i]);
                    oy.push_back(warm.y[i]);
                    ov.push_back(warm.v[i]);
                }
                if (ox.size() >= 2) {
                    // Snapping a far vertex onto the goal draws a chord through
                    // obstacles. Only a point that already arrived may be nudged.
                    const double snap = std::hypot(ox.back() - gx, oy.back() - gy);
                    if (snap > 0.40) {
                        // #region agent log
                        dbg_kino("H2", "suffix-reject", 0, static_cast<int>(ox.size()), 0.0, snap, 0.0, x, y, -1.0);
                        // #endregion
                        ox.clear();
                    } else {
                    double max_step = 0.0;
                    for (size_t i = 1; i < ox.size(); ++i) {
                        max_step = std::max(max_step, std::hypot(ox[i] - ox[i - 1], oy[i] - oy[i - 1]));
                    }
                    ox.back() = gx;
                    oy.back() = gy;
                    const int n = static_cast<int>(ox.size());
                    if (n <= max_pts) {
                        for (int i = 0; i < n; ++i) {
                            out_x[i] = ox[i];
                            out_y[i] = oy[i];
                            out_v[i] = ov[i];
                        }
                        if (out_exp) *out_exp = 1;
                        if (out_time) *out_time = std::max(0.0, warm.total - warm.t_from[near_i]);
                        if (out_corridor) *out_corridor = warm.corridor;
                        // #region agent log
                        dbg_kino("H2", "suffix", 1, n, out_time ? *out_time : 0.0, snap, max_step, x, y, warm.corridor);
                        // #endregion
                        return n;
                    }
                    }
                }
            }
        }
        Found repaired = search(g_cache, map, x, y, yaw, v, 1, 0.05, true, true);
        if (!repaired.ok) {
            // A start a short step off the previous path: search until the shot lands on it.
            repaired = search(g_cache, map, x, y, yaw, v, 2500, 0.008, true, true);
        }
        if (repaired.ok) {
            repaired.corridor = g_cache.warm.corridor;
            const int n = static_cast<int>(std::min(repaired.x.size(), static_cast<size_t>(max_pts)));
            for (int i = 0; i < n; ++i) {
                out_x[i] = repaired.x[i];
                out_y[i] = repaired.y[i];
                out_v[i] = repaired.v[i];
            }
            if (out_exp) *out_exp = repaired.expansions;
            if (out_time) *out_time = repaired.time_s;
            if (out_corridor) *out_corridor = repaired.corridor;
            const double end_gap = std::hypot(repaired.x.back() - gx, repaired.y.back() - gy);
            // #region agent log
            dbg_kino("H2", "repair", repaired.expansions, n, repaired.time_s, repaired.pre_gap, repaired.max_step, x, y,
                     end_gap);
            // #endregion
            // A warm stitch can be a short analytic join the shooter cannot track.
            // Seed 1 on map 2 replaced a 386-point path with this 110-point one and
            // the arrival went from 13.6 s to 48.7 s. Keep the previous path unless
            // a full search finds another.
            (void)end_gap;
            (void)n;
        } else {
            // #region agent log
            dbg_kino("H3", "repair-empty", repaired.expansions, 0, 0.0, 0.0, 0.0, x, y, -1.0);
            // #endregion
        }
    }

    const auto grid_guide = astar_guide(g_cache, x, y, static_cast<float>(0.16 / kCell));
    auto guide_cells = grid_guide.size() >= 2 ? grid_guide : holo_guide(g_cache, x, y);
    if (guide_cells.size() < 2) guide_cells = holo_guide(g_cache, x, y);
    const auto holo = holo_guide(g_cache, x, y);
    std::vector<std::pair<double, double>> unified = guide_cells;
    if (holo.size() >= 2) unified.insert(unified.end(), holo.begin(), holo.end());

    struct Attempt {
        const std::vector<std::pair<double, double>>* guide;
        double clear;
        double radius;
        int cap;
        double budget;
    };
    const Attempt attempts[3] = {
        {&guide_cells, 1.6, 1.6, 16000, 4.0},
        // The far corner of map 2 is solved by the Python search at this radius
        // after 11160 expansions. Stopping at 20000 let the 0.10 m search win
        // with a wall-hugging path the shooter did not finish in 100 s.
        {&unified, 1.6, 2.8, 40000, 5.0},
        {&unified, 1.0, 3.2, 22000, 6.0},
    };
    Found best;
    const bool log_attempts = std::getenv("KINO_LOG") != nullptr;
    // Same corridor as the Python search. An open search on a large map used up
    // the 0.16 m attempts and accepted a 0.10 m path the shooter did not finish.
    const bool no_corridor = std::getenv("KINO_OPEN") != nullptr;
    for (const Attempt& attempt : attempts) {
        std::vector<uint8_t> mask;
        map.corridor = nullptr;
        map.min_clear = attempt.clear;
        const double t_attempt = now_s();
        if (!no_corridor && attempt.guide->size() >= 2 && attempt.radius < 1e8) {
            mask = corridor_mask(g_cache, *attempt.guide, attempt.radius, x, y, gx, gy);
            map.corridor = mask.data();
        }
        const double t_search = now_s();
        Found got = search(g_cache, map, x, y, yaw, v, attempt.cap, attempt.budget, false, false);
        if (log_attempts) {
            std::fprintf(stderr, "attempt clear=%.1f r=%.1f exp=%d ok=%d search_ms=%.2f prep_ms=%.2f\n",
                         attempt.clear, attempt.radius, got.expansions, got.ok ? 1 : 0,
                         (now_s() - t_search) * 1000.0, (t_search - t_attempt) * 1000.0);
        }
        // #region agent log
        dbg_kino(got.ok ? "H5" : "H5", got.ok ? "attempt-ok" : "attempt-fail", got.expansions, 0, got.time_s,
                 attempt.clear, 0.0, x, y, map.corridor ? attempt.radius : -1.0);
        // #endregion
        if (got.ok) {
            got.corridor = map.corridor ? attempt.radius : -1.0;
            best = std::move(got);
            break;
        }
    }
    if (!best.ok) {
        map.corridor = nullptr;
        map.min_clear = kMinClear;
        best = search(g_cache, map, x, y, yaw, v, 80000, 0.25, false, false);
        if (best.ok) best.corridor = -1.0;
    }
    if (!best.ok || best.x.size() < 2) {
        // #region agent log
        dbg_kino("H3", "fail", best.expansions, static_cast<int>(best.x.size()), best.time_s, best.pre_gap, best.max_step,
                 x, y, -1.0);
        // #endregion
        return -1;
    }
    save_warm(g_cache, best);
    const int n = static_cast<int>(std::min(best.x.size(), static_cast<size_t>(max_pts)));
    for (int i = 0; i < n; ++i) {
        out_x[i] = best.x[i];
        out_y[i] = best.y[i];
        out_v[i] = best.v[i];
    }
    if (out_exp) *out_exp = best.expansions;
    if (out_time) *out_time = best.time_s;
    if (out_corridor) *out_corridor = best.corridor;
    if (best.x.size() > static_cast<size_t>(max_pts)) return -1;
    // #region agent log
    dbg_kino("H4", "full", best.expansions, n, best.time_s, best.pre_gap, best.max_step, x, y, best.corridor);
    // #endregion
    return n;
}

}  // extern "C"
