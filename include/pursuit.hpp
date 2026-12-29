#pragma once

namespace pros {
inline namespace v5 {
class Distance;
}
}

namespace pursuit {

constexpr int MAX_POINTS = 512;
constexpr int MAX_PATHS = 12;
constexpr int NAME_LEN = 20;

struct Point {
  double x;
  double y;
  double speed;
};

struct Pose {
  double x;
  double y;
  double theta;
};

struct Path {
  Point pts[MAX_POINTS];
  int n;
  char name[NAME_LEN];
};

struct Config {
  double lookahead;
  double track_width;
  double max_ips;
  double accel_ips2;
  double kv;
  double kp_vel;
  double kp_heading;
  double curve_slow;
  double finish_tol;
  double speed_scale;
  double b;
  double zeta;
  int timeout_ms;
  bool seed_pose;
  bool reversed;
};

Config& config();

int path_count();
const char* path_name(int i);
const Path* path_at(int i);
int path_find(const char* name);

bool path_add(const char* name, const Point* pts, int n);
bool path_clear();

bool load_file(const char* file, const char* name);
int load_sd(const char* dir);
int sd_path_count();

bool follow(const Path& p);
bool follow(int index);
bool follow_named(const char* name);

bool ramsete(const Path& p);
bool ramsete(int index);
bool ramsete_named(const char* name);

void stop();
bool busy();
const char* last_error();

void register_sd_paths();

namespace mcl {

constexpr int MAX_SENSORS = 6;
constexpr int PARTICLES = 240;

bool sensor_add(pros::Distance* sensor, double mount_x, double mount_y, double facing_deg);
int sensor_count();

void field_half_set(double inches);
double field_half();

void heading_lock_set(bool on);
bool heading_lock();
void outlier_gate_set(double inches);
void robot_extent_set(double front_in, double back_in);

void seed(double x, double y, double theta, double spread);
void start();
void stop();
bool running();

Pose estimate();
double confidence();
void apply_to_odom();

}

}
