#include "pursuit.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "main.h"
#include "screen.hpp"

namespace pursuit {

namespace {

Path g_paths[MAX_PATHS];
int g_n = 0;
int g_sd_n = 0;
bool g_busy = false;
volatile bool g_abort = false;
char g_err[64] = "";

Config g_cfg = {
    10.0,
    11.5,
    52.0,
    70.0,
    1.96,
    1.1,
    0.6,
    90.0,
    2.0,
    0.0,
    2.0,
    0.7,
    0,
    true,
    false,
};

double clampd(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

double wrap_deg(double a) {
  while (a > 180.0) a -= 360.0;
  while (a < -180.0) a += 360.0;
  return a;
}

double wrap_rad(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

void fail(const char* why) {
  strncpy(g_err, why, sizeof(g_err) - 1);
  g_err[sizeof(g_err) - 1] = '\0';
  printf("pursuit: %s\n", g_err);
}

double seg_len(const Point& a, const Point& b) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  return sqrt(dx * dx + dy * dy);
}

double path_len(const Path& p) {
  double t = 0.0;
  for (int i = 1; i < p.n; ++i) t += seg_len(p.pts[i - 1], p.pts[i]);
  return t;
}

double menger(const Point& a, const Point& b, const Point& c) {
  const double la = seg_len(b, c);
  const double lb = seg_len(a, c);
  const double lc = seg_len(a, b);
  if (la < 1e-6 || lb < 1e-6 || lc < 1e-6) return 0.0;
  const double area2 =
      fabs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
  return 2.0 * area2 / (la * lb * lc);
}

void resolve_speeds(const Path& p, double* out) {
  double raw_max = 0.0;
  for (int i = 0; i < p.n; ++i) {
    const double s = fabs(p.pts[i].speed);
    if (s > raw_max) raw_max = s;
  }

  double scale = g_cfg.speed_scale;
  if (scale <= 0.0) {
    if (raw_max <= 1.01) {
      scale = g_cfg.max_ips;
    } else if (raw_max > 70.0) {
      scale = g_cfg.max_ips / 127.0;
    } else {
      scale = 1.0;
    }
  }

  for (int i = 0; i < p.n; ++i) {
    double v = fabs(p.pts[i].speed) * scale;
    if (v < 1e-6) v = g_cfg.max_ips;
    out[i] = clampd(v, 3.0, g_cfg.max_ips);
  }

  for (int i = 1; i < p.n - 1; ++i) {
    const double k = menger(p.pts[i - 1], p.pts[i], p.pts[i + 1]);
    if (k > 1e-6) {
      const double cap = sqrt(g_cfg.curve_slow / k);
      if (cap < out[i]) out[i] = clampd(cap, 3.0, g_cfg.max_ips);
    }
  }

  out[p.n - 1] = 0.0;
  for (int i = p.n - 2; i >= 0; --i) {
    const double ds = seg_len(p.pts[i], p.pts[i + 1]);
    const double reach =
        sqrt(out[i + 1] * out[i + 1] + 2.0 * g_cfg.accel_ips2 * ds);
    if (reach < out[i]) out[i] = reach;
  }
}

int closest_index(const Path& p, double x, double y, int from) {
  int best = from;
  double bd = 1e18;
  for (int i = from; i < p.n; ++i) {
    const double dx = p.pts[i].x - x;
    const double dy = p.pts[i].y - y;
    const double d = dx * dx + dy * dy;
    if (d < bd) {
      bd = d;
      best = i;
    }
  }
  return best;
}

bool seg_circle(const Point& a, const Point& b, double cx, double cy, double r,
                double& t) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double A = dx * dx + dy * dy;
  if (A < 1e-12) return false;
  const double fx = a.x - cx;
  const double fy = a.y - cy;
  const double B = 2.0 * (fx * dx + fy * dy);
  const double C = fx * fx + fy * fy - r * r;
  double disc = B * B - 4.0 * A * C;
  if (disc < 0.0) return false;
  disc = sqrt(disc);
  const double t1 = (-B + disc) / (2.0 * A);
  const double t2 = (-B - disc) / (2.0 * A);
  if (t1 >= 0.0 && t1 <= 1.0) {
    t = t1;
    return true;
  }
  if (t2 >= 0.0 && t2 <= 1.0) {
    t = t2;
    return true;
  }
  return false;
}

Point lookahead_point(const Path& p, double x, double y, double r, int from,
                      int& seg_out) {
  for (int i = p.n - 2; i >= from; --i) {
    double t = 0.0;
    if (seg_circle(p.pts[i], p.pts[i + 1], x, y, r, t)) {
      seg_out = i;
      Point out;
      out.x = p.pts[i].x + t * (p.pts[i + 1].x - p.pts[i].x);
      out.y = p.pts[i].y + t * (p.pts[i + 1].y - p.pts[i].y);
      out.speed = 0.0;
      return out;
    }
  }
  seg_out = from;
  return p.pts[p.n - 1];
}

void seed_odom(const Path& p) {
  if (p.n < 2) return;
  const double dx = p.pts[1].x - p.pts[0].x;
  const double dy = p.pts[1].y - p.pts[0].y;
  double th = atan2(dx, dy) * 180.0 / M_PI;
  if (g_cfg.reversed) th = wrap_deg(th + 180.0);
  chassis.odom_xyt_set(p.pts[0].x, p.pts[0].y, th);
}

int auto_timeout(const Path& p) {
  if (g_cfg.timeout_ms > 0) return g_cfg.timeout_ms;
  const double len = path_len(p);
  return (int)(len / (0.30 * g_cfg.max_ips) * 1000.0) + 2000;
}

void drive_wheels(double vl, double vr, double ml, double mr, double head_err) {
  const double corr = g_cfg.kp_heading * head_err;
  double lv = g_cfg.kv * vl + g_cfg.kp_vel * (vl - ml) + corr;
  double rv = g_cfg.kv * vr + g_cfg.kp_vel * (vr - mr) - corr;
  if (g_cfg.reversed) {
    const double swap = lv;
    lv = -rv;
    rv = -swap;
  }
  chassis.drive_set((int)clampd(lv, -127.0, 127.0),
                    (int)clampd(rv, -127.0, 127.0));
}

void settle() {
  chassis.drive_set(0, 0);
  chassis.pid_targets_reset();
}

bool begin(const Path& p) {
  if (p.n < 2) {
    fail("path needs 2+ points");
    return false;
  }
  if (g_busy) {
    fail("already following");
    return false;
  }
  g_busy = true;
  g_abort = false;
  g_err[0] = '\0';
  chassis.pid_targets_reset();
  chassis.drive_mode_set(ez::DISABLE, false);
  if (g_cfg.seed_pose) seed_odom(p);
  return true;
}

}

Config& config() { return g_cfg; }

int path_count() { return g_n; }

const char* path_name(int i) {
  if (i < 0 || i >= g_n) return "";
  return g_paths[i].name;
}

const Path* path_at(int i) {
  if (i < 0 || i >= g_n) return nullptr;
  return &g_paths[i];
}

int path_find(const char* name) {
  for (int i = 0; i < g_n; ++i) {
    if (strcmp(g_paths[i].name, name) == 0) return i;
  }
  return -1;
}

bool path_clear() {
  g_n = 0;
  g_sd_n = 0;
  return true;
}

bool path_add(const char* name, const Point* pts, int n) {
  if (g_n >= MAX_PATHS) {
    fail("path table full");
    return false;
  }
  if (n < 2) {
    fail("path needs 2+ points");
    return false;
  }
  if (n > MAX_POINTS) n = MAX_POINTS;
  Path& p = g_paths[g_n];
  for (int i = 0; i < n; ++i) p.pts[i] = pts[i];
  p.n = n;
  strncpy(p.name, name, NAME_LEN - 1);
  p.name[NAME_LEN - 1] = '\0';
  ++g_n;
  return true;
}

bool load_file(const char* file, const char* name) {
  FILE* f = fopen(file, "r");
  if (f == nullptr) {
    fail("cannot open file");
    return false;
  }

  static Point buf[MAX_POINTS];
  int n = 0;
  char line[160];

  while (n < MAX_POINTS && fgets(line, sizeof(line), f) != nullptr) {
    char* c = line;
    while (*c == ' ' || *c == '\t') ++c;
    if (*c == '\0' || *c == '\r' || *c == '\n' || *c == '#') continue;
    if (strncmp(c, "endData", 7) == 0) break;
    if ((c[0] < '0' || c[0] > '9') && c[0] != '-' && c[0] != '+' &&
        c[0] != '.') {
      continue;
    }

    double v[3] = {0.0, 0.0, 0.0};
    int got = 0;
    char* tok = c;
    while (got < 3 && *tok != '\0') {
      char* end = nullptr;
      const double d = strtod(tok, &end);
      if (end == tok) break;
      v[got++] = d;
      tok = end;
      while (*tok == ',' || *tok == ' ' || *tok == '\t' || *tok == ';') ++tok;
    }
    if (got < 2) continue;

    buf[n].x = v[0];
    buf[n].y = v[1];
    buf[n].speed = (got >= 3) ? v[2] : 0.0;
    ++n;
  }

  fclose(f);

  if (n < 2) {
    fail("no usable points in file");
    return false;
  }
  return path_add(name, buf, n);
}

int load_sd(const char* dir) {
  if (pros::usd::is_installed() == 0) {
    fail("no sd card");
    return 0;
  }

  static char names[1024];
  const int cap = (int)sizeof(names);
  memset(names, 0, cap);
  pros::usd::list_files(dir, names, cap - 1);
  names[cap - 1] = '\0';
  if (names[0] == '\0') {
    fail("no files listed");
    return 0;
  }

  int loaded = 0;
  char* line = names;
  const char* limit = names + cap - 1;
  while (line < limit && *line != '\0' && g_n < MAX_PATHS) {
    char* nl = (char*)memchr(line, '\n', (size_t)(limit - line));
    if (nl != nullptr) *nl = '\0';

    const int len = (int)strnlen(line, (size_t)(limit - line));
    if (len > 4 && strcmp(line + len - 4, ".txt") == 0) {
      char full[96];
      snprintf(full, sizeof(full), "/usd%s/%s", dir, line);

      char label[NAME_LEN];
      strncpy(label, line, NAME_LEN - 1);
      label[NAME_LEN - 1] = '\0';
      char* dot = strrchr(label, '.');
      if (dot != nullptr) *dot = '\0';

      if (load_file(full, label)) {
        ++loaded;
        ++g_sd_n;
        printf("pursuit: loaded %s (%d pts)\n", label,
               g_paths[g_n - 1].n);
      }
    }

    if (nl == nullptr) break;
    line = nl + 1;
  }

  if (loaded == 0) fail("no .txt paths found");
  return loaded;
}

int sd_path_count() { return g_sd_n; }

bool follow(const Path& p) {
  if (!begin(p)) return false;

  static double speeds[MAX_POINTS];
  resolve_speeds(p, speeds);

  const int timeout = auto_timeout(p);
  const uint32_t t0 = pros::millis();
  const double half = g_cfg.track_width / 2.0;

  double prev_l = chassis.drive_sensor_left();
  double prev_r = chassis.drive_sensor_right();
  double cmd = 0.0;
  int idx = 0;
  bool done = false;

  while (!g_abort) {
    if ((int)(pros::millis() - t0) > timeout) {
      fail("timeout");
      break;
    }

    const double x = chassis.odom_x_get();
    const double y = chassis.odom_y_get();
    const double th = g_cfg.reversed ? wrap_deg(chassis.odom_theta_get() + 180.0)
                                     : chassis.odom_theta_get();
    const double rad = th * M_PI / 180.0;
    const double sn = sin(rad);
    const double cs = cos(rad);

    idx = closest_index(p, x, y, idx);

    const double ex = p.pts[p.n - 1].x - x;
    const double ey = p.pts[p.n - 1].y - y;
    if (sqrt(ex * ex + ey * ey) < g_cfg.finish_tol && idx >= p.n - 2) {
      done = true;
      break;
    }

    int seg = idx;
    const Point la = lookahead_point(p, x, y, g_cfg.lookahead, idx, seg);

    const double dx = la.x - x;
    const double dy = la.y - y;
    const double lx = dx * cs - dy * sn;
    const double ly = dx * sn + dy * cs;
    const double dist2 = lx * lx + ly * ly;
    const double curv = dist2 > 1e-6 ? (2.0 * lx / dist2) : 0.0;

    double target = speeds[idx];
    if (seg + 1 < p.n && speeds[seg + 1] < target) target = speeds[seg + 1];
    const double step = g_cfg.accel_ips2 * 0.01;
    if (target > cmd + step) {
      cmd += step;
    } else {
      cmd = target;
    }

    const double omega = cmd * curv;
    const double vl = cmd + omega * half;
    const double vr = cmd - omega * half;

    const double nl = chassis.drive_sensor_left();
    const double nr = chassis.drive_sensor_right();
    double ml = (nl - prev_l) / 0.01;
    double mr = (nr - prev_r) / 0.01;
    prev_l = nl;
    prev_r = nr;
    if (g_cfg.reversed) {
      const double sw = ml;
      ml = -mr;
      mr = -sw;
    }

    const double bearing = atan2(dx, dy) * 180.0 / M_PI;
    const double head_err = ly > 0.0 ? wrap_deg(bearing - th) : 0.0;

    drive_wheels(vl, vr, ml, mr, head_err);
    pros::delay(10);
  }

  settle();
  g_busy = false;
  if (done) printf("pursuit: finished %s\n", p.name);
  return done;
}

bool follow(int index) {
  const Path* p = path_at(index);
  if (p == nullptr) {
    fail("no such path");
    return false;
  }
  return follow(*p);
}

bool follow_named(const char* name) { return follow(path_find(name)); }

bool ramsete(const Path& p) {
  if (!begin(p)) return false;

  static double speeds[MAX_POINTS];
  static double tX[MAX_POINTS];
  static double tY[MAX_POINTS];
  static double tPsi[MAX_POINTS];
  static double tV[MAX_POINTS];
  static double tW[MAX_POINTS];
  static double tT[MAX_POINTS];

  resolve_speeds(p, speeds);

  for (int i = 0; i < p.n; ++i) {
    tX[i] = p.pts[i].y;
    tY[i] = -p.pts[i].x;
    tV[i] = speeds[i];
  }
  for (int i = 0; i < p.n - 1; ++i) {
    tPsi[i] = atan2(tY[i + 1] - tY[i], tX[i + 1] - tX[i]);
  }
  tPsi[p.n - 1] = p.n >= 2 ? tPsi[p.n - 2] : 0.0;

  tT[0] = 0.0;
  for (int i = 1; i < p.n; ++i) {
    const double ds = seg_len(p.pts[i - 1], p.pts[i]);
    const double avg = fmax(2.0, 0.5 * (tV[i - 1] + tV[i]));
    tT[i] = tT[i - 1] + ds / avg;
  }
  for (int i = 0; i < p.n - 1; ++i) {
    const double dt = fmax(1e-3, tT[i + 1] - tT[i]);
    tW[i] = wrap_rad(tPsi[i + 1] - tPsi[i]) / dt;
  }
  tW[p.n - 1] = 0.0;

  const int timeout = auto_timeout(p);
  const uint32_t t0 = pros::millis();
  const double half = g_cfg.track_width / 2.0;
  const double total = tT[p.n - 1];

  double prev_l = chassis.drive_sensor_left();
  double prev_r = chassis.drive_sensor_right();
  int k = 0;
  bool done = false;

  while (!g_abort) {
    const double now = (pros::millis() - t0) / 1000.0;
    if ((int)(pros::millis() - t0) > timeout) {
      fail("timeout");
      break;
    }

    while (k < p.n - 2 && tT[k + 1] < now) ++k;

    const double X = chassis.odom_y_get();
    const double Y = -chassis.odom_x_get();
    double psi = -chassis.odom_theta_get() * M_PI / 180.0;
    if (g_cfg.reversed) psi = wrap_rad(psi + M_PI);

    const double dxe = tX[k] - X;
    const double dye = tY[k] - Y;
    const double e_x = cos(psi) * dxe + sin(psi) * dye;
    const double e_y = -sin(psi) * dxe + cos(psi) * dye;
    const double e_th = wrap_rad(tPsi[k] - psi);

    const double vr_ref = tV[k];
    const double wr_ref = tW[k];
    const double gain =
        2.0 * g_cfg.zeta * sqrt(wr_ref * wr_ref + g_cfg.b * vr_ref * vr_ref);
    const double sinc = fabs(e_th) < 1e-6 ? 1.0 : sin(e_th) / e_th;

    const double v = vr_ref * cos(e_th) + gain * e_x;
    const double w_ccw = wr_ref + gain * e_th + g_cfg.b * vr_ref * sinc * e_y;
    const double w = -w_ccw;

    const double vl = v + w * half;
    const double vr = v - w * half;

    const double nl = chassis.drive_sensor_left();
    const double nr = chassis.drive_sensor_right();
    double ml = (nl - prev_l) / 0.01;
    double mr = (nr - prev_r) / 0.01;
    prev_l = nl;
    prev_r = nr;
    if (g_cfg.reversed) {
      const double sw = ml;
      ml = -mr;
      mr = -sw;
    }

    drive_wheels(clampd(vl, -g_cfg.max_ips, g_cfg.max_ips),
                 clampd(vr, -g_cfg.max_ips, g_cfg.max_ips), ml, mr, 0.0);

    const double fx = p.pts[p.n - 1].x - chassis.odom_x_get();
    const double fy = p.pts[p.n - 1].y - chassis.odom_y_get();
    if (now > total && sqrt(fx * fx + fy * fy) < g_cfg.finish_tol) {
      done = true;
      break;
    }
    if (now > total + 1.5) {
      done = sqrt(fx * fx + fy * fy) < g_cfg.finish_tol * 2.0;
      if (!done) fail("ramsete ran out of trajectory");
      break;
    }

    pros::delay(10);
  }

  settle();
  g_busy = false;
  if (done) printf("ramsete: finished %s\n", p.name);
  return done;
}

bool ramsete(int index) {
  const Path* p = path_at(index);
  if (p == nullptr) {
    fail("no such path");
    return false;
  }
  return ramsete(*p);
}

bool ramsete_named(const char* name) { return ramsete(path_find(name)); }

void stop() { g_abort = true; }

bool busy() { return g_busy; }

const char* last_error() { return g_err; }

namespace {

template <int I>
void path_thunk() {
  follow(I);
}

typedef void (*Thunk)();

const Thunk THUNKS[MAX_PATHS] = {
    path_thunk<0>, path_thunk<1>, path_thunk<2>,  path_thunk<3>,
    path_thunk<4>, path_thunk<5>, path_thunk<6>,  path_thunk<7>,
    path_thunk<8>, path_thunk<9>, path_thunk<10>, path_thunk<11>,
};

}

void register_sd_paths() {
  const int before = g_n;
  load_sd("/paths");
  for (int i = before; i < g_n; ++i) {
    screen::add_routine(g_paths[i].name, THUNKS[i]);
  }
}

namespace mcl {

namespace {

struct Mount {
  pros::Distance* sensor;
  double x;
  double y;
  double facing;
};

Mount g_mounts[MAX_SENSORS];
int g_mount_n = 0;

double g_px[PARTICLES];
double g_py[PARTICLES];
double g_pt[PARTICLES];
double g_pw[PARTICLES];

bool g_running = false;
bool g_seeded = false;
bool g_head_lock = true;
double g_gate = 10.0;
double g_half = 70.25;
double g_conf = 0.0;
Pose g_est = {0.0, 0.0, 0.0};
pros::Task* g_task = nullptr;
uint32_t g_rng = 0x9e3779b9u;

double urand() {
  g_rng ^= g_rng << 13;
  g_rng ^= g_rng >> 17;
  g_rng ^= g_rng << 5;
  return (double)(g_rng & 0xffffffu) / (double)0xffffffu;
}

double nrand(double sigma) {
  const double u1 = fmax(1e-9, urand());
  const double u2 = urand();
  return sigma * sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

double ray_to_wall(double x, double y, double deg) {
  const double rad = deg * M_PI / 180.0;
  const double sn = sin(rad);
  const double cs = cos(rad);
  double best = 1e4;
  if (sn > 1e-9) {
    best = fmin(best, (g_half - x) / sn);
  } else if (sn < -1e-9) {
    best = fmin(best, (-g_half - x) / sn);
  }
  if (cs > 1e-9) {
    best = fmin(best, (g_half - y) / cs);
  } else if (cs < -1e-9) {
    best = fmin(best, (-g_half - y) / cs);
  }
  return best < 0.0 ? 0.0 : best;
}

double expected_for(const Mount& m, double x, double y, double th) {
  const double rad = th * M_PI / 180.0;
  const double sn = sin(rad);
  const double cs = cos(rad);
  const double wx = x + m.x * cs + m.y * sn;
  const double wy = y - m.x * sn + m.y * cs;
  return ray_to_wall(wx, wy, wrap_deg(th + m.facing));
}

void resample() {
  static double nx[PARTICLES];
  static double ny[PARTICLES];
  static double nt[PARTICLES];

  double sum = 0.0;
  for (int i = 0; i < PARTICLES; ++i) sum += g_pw[i];
  if (sum < 1e-12) {
    for (int i = 0; i < PARTICLES; ++i) g_pw[i] = 1.0 / PARTICLES;
    return;
  }
  for (int i = 0; i < PARTICLES; ++i) g_pw[i] /= sum;

  const double step = 1.0 / PARTICLES;
  double r = urand() * step;
  double acc = g_pw[0];
  int src = 0;
  for (int i = 0; i < PARTICLES; ++i) {
    const double target = r + i * step;
    while (target > acc && src < PARTICLES - 1) {
      ++src;
      acc += g_pw[src];
    }
    nx[i] = g_px[src];
    ny[i] = g_py[src];
    nt[i] = g_pt[src];
  }
  for (int i = 0; i < PARTICLES; ++i) {
    g_px[i] = nx[i];
    g_py[i] = ny[i];
    g_pt[i] = nt[i];
    g_pw[i] = 1.0 / PARTICLES;
  }
}

void estimate_from_particles() {
  double sx = 0.0;
  double sy = 0.0;
  double ss = 0.0;
  double sc = 0.0;
  double sw = 0.0;
  for (int i = 0; i < PARTICLES; ++i) {
    const double w = g_pw[i];
    sx += g_px[i] * w;
    sy += g_py[i] * w;
    const double rad = g_pt[i] * M_PI / 180.0;
    ss += sin(rad) * w;
    sc += cos(rad) * w;
    sw += w;
  }
  if (sw < 1e-12) return;
  g_est.x = sx / sw;
  g_est.y = sy / sw;
  g_est.theta = atan2(ss / sw, sc / sw) * 180.0 / M_PI;

  double var = 0.0;
  for (int i = 0; i < PARTICLES; ++i) {
    const double dx = g_px[i] - g_est.x;
    const double dy = g_py[i] - g_est.y;
    var += g_pw[i] * (dx * dx + dy * dy);
  }
  g_conf = 1.0 / (1.0 + sqrt(var / fmax(1e-12, sw)));
}

void loop(void*) {
  double last_d = 0.5 * (chassis.drive_sensor_left() +
                         chassis.drive_sensor_right());
  double last_t = chassis.odom_theta_get();

  while (g_running) {
    const double d =
        0.5 * (chassis.drive_sensor_left() + chassis.drive_sensor_right());
    const double t = chassis.odom_theta_get();
    const double dd = d - last_d;
    const double dt = wrap_deg(t - last_t);
    last_d = d;
    last_t = t;

    for (int i = 0; i < PARTICLES; ++i) {
      const double nt = g_head_lock
                            ? wrap_deg(t + nrand(0.25))
                            : g_pt[i] + dt + nrand(0.35 + fabs(dt) * 0.04);
      const double step = dd + nrand(0.08 + fabs(dd) * 0.03);
      const double rad = nt * M_PI / 180.0;
      g_px[i] += step * sin(rad);
      g_py[i] += step * cos(rad);
      g_pt[i] = wrap_deg(nt);
      if (g_px[i] > g_half) g_px[i] = g_half;
      if (g_px[i] < -g_half) g_px[i] = -g_half;
      if (g_py[i] > g_half) g_py[i] = g_half;
      if (g_py[i] < -g_half) g_py[i] = -g_half;
    }

    int used = 0;
    for (int s = 0; s < g_mount_n; ++s) {
      pros::Distance* dev = g_mounts[s].sensor;
      if (dev == nullptr) continue;
      const int mm = dev->get();
      const int conf = dev->get_confidence();
      if (mm <= 0 || mm == PROS_ERR || conf < 30) continue;
      const double z = mm / 25.4;
      if (z > 2.0 * g_half) continue;

      const double ref =
          expected_for(g_mounts[s], g_est.x, g_est.y, g_est.theta);
      if (g_conf > 0.2 && fabs(z - ref) > g_gate) continue;

      ++used;
      for (int i = 0; i < PARTICLES; ++i) {
        const double e = expected_for(g_mounts[s], g_px[i], g_py[i], g_pt[i]);
        const double r = z - e;
        g_pw[i] *= exp(-(r * r) / (2.0 * 2.5 * 2.5)) + 0.02;
      }
    }

    if (used > 0) {
      resample();
      estimate_from_particles();
    } else {
      estimate_from_particles();
      g_conf = 0.0;
    }

    pros::delay(20);
  }
}

}

bool sensor_add(pros::Distance* sensor, double mount_x, double mount_y,
                double facing_deg) {
  if (g_mount_n >= MAX_SENSORS || sensor == nullptr) return false;
  g_mounts[g_mount_n].sensor = sensor;
  g_mounts[g_mount_n].x = mount_x;
  g_mounts[g_mount_n].y = mount_y;
  g_mounts[g_mount_n].facing = facing_deg;
  ++g_mount_n;
  return true;
}

int sensor_count() { return g_mount_n; }

void field_half_set(double inches) { g_half = inches; }

double field_half() { return g_half; }

void heading_lock_set(bool on) { g_head_lock = on; }

bool heading_lock() { return g_head_lock; }

void outlier_gate_set(double inches) { g_gate = inches; }

void robot_extent_set(double front_in, double back_in) {
  for (int i = 0; i < g_mount_n; ++i) {
    if (g_mounts[i].facing > -90.0 && g_mounts[i].facing < 90.0) {
      g_mounts[i].y = front_in;
    } else {
      g_mounts[i].y = -back_in;
    }
  }
}

void seed(double x, double y, double theta, double spread) {
  for (int i = 0; i < PARTICLES; ++i) {
    g_px[i] = x + nrand(spread);
    g_py[i] = y + nrand(spread);
    g_pt[i] = g_head_lock ? theta : wrap_deg(theta + nrand(spread * 0.5 + 1.0));
    g_pw[i] = 1.0 / PARTICLES;
  }
  g_est.x = x;
  g_est.y = y;
  g_est.theta = theta;
  g_seeded = true;
}

void start() {
  if (g_running) return;
  if (g_mount_n == 0) {
    printf("mcl: no distance sensors registered, not starting\n");
    return;
  }
  if (!g_seeded) {
    seed(chassis.odom_x_get(), chassis.odom_y_get(), chassis.odom_theta_get(),
         2.0);
  }
  g_running = true;
  g_task = new pros::Task(loop, nullptr, "mcl");
  printf("mcl: running with %d sensors\n", g_mount_n);
}

void stop() {
  if (!g_running) return;
  g_running = false;
  if (g_task != nullptr) {
    g_task->join();
    delete g_task;
    g_task = nullptr;
  }
}

bool running() { return g_running; }

Pose estimate() { return g_est; }

double confidence() { return g_conf; }

void apply_to_odom() {
  if (!g_running || g_conf <= 0.0) return;
  chassis.odom_xyt_set(g_est.x, g_est.y, g_est.theta);
}

}

}
