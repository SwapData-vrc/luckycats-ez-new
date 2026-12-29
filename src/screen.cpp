#include "screen.hpp"

#include "autons.hpp"
#include "field_img.h"
#include "liblvgl/lvgl.h"
#include "logo_img.h"
#include "main.h"
#include "pursuit.hpp"
#include "pros/misc.hpp"
#include "pros/screen.hpp"
#include "subsystems.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

namespace screen {
namespace {

namespace ink {
constexpr uint32_t BG = 0x06070a;
constexpr uint32_t CARD = 0x0e1015;
constexpr uint32_t EDGE = 0x1d2129;
constexpr uint32_t CTRL = 0x141820;
constexpr uint32_t TEXT = 0xf6f1ea;
constexpr uint32_t DIM = 0x737d8c;
constexpr uint32_t GOLD = 0xf5a623;
constexpr uint32_t EMBER = 0xe8661f;
constexpr uint32_t RED = 0xd93f1d;
constexpr uint32_t BLUE = 0x3d8bfd;
constexpr uint32_t GOOD = 0x44d07b;
constexpr uint32_t WARN = 0xffc14d;
}

struct Routine {
  const char* name;
  void (*run)();
};

Routine* registry() {
  static Routine slots[MAX_ROUTINES];
  return slots;
}

int& registry_n() {
  static int n = 0;
  return n;
}

int rows() {
  const int n = registry_n();
  return n > 0 ? n : 1;
}

void (*routine_run(int i))() {
  if (i < 0 || i >= registry_n()) return nullptr;
  return registry()[i].run;
}

int g_selected = 0;
Alliance g_alliance = Alliance::Red;
volatile bool g_running = false;
volatile bool g_dirty = false;
bool g_field_run = false;
pros::Task* g_run_task = nullptr;
const char* g_refusal = nullptr;
uint32_t g_refusal_at = 0;

constexpr int SCR_W = 480, SCR_H = 240;

constexpr int STRIP_H = 6;
constexpr int STRIP_RED_Y = SCR_H - STRIP_H * 2;
constexpr int STRIP_GOLD_Y = SCR_H - STRIP_H;

constexpr int LOGO_DRAW_W = 32;
constexpr int LOGO_ZOOM = 256 * LOGO_DRAW_W / 113;
constexpr int LOGO_X = 12, LOGO_Y = 8;

constexpr int NAV_X = 12, NAV_D = 32, NAV_GAP = 8;
constexpr int NAV_Y0 = 64;
constexpr int ICON_PX = 18;
constexpr int ICON_OFF = (NAV_D - ICON_PX) / 2;
constexpr int PAGES = 3;
int nav_y(int i) { return NAV_Y0 + i * (NAV_D + NAV_GAP); }

constexpr int CONTENT_X = 76;
constexpr int L_X = CONTENT_X, L_W = 200;
constexpr int CAP_Y = 28;

constexpr int BAR_TOP_Y = 4;
constexpr int DOT_X = CONTENT_X, DOT_Y = 11;
constexpr int STATE_X = CONTENT_X + 16;
constexpr int BATT_X = 416, BATT_W = 54;

constexpr int RULE_Y = 44;
constexpr int LIST_Y = 50, LIST_H = 146;
constexpr int ITEM_H = 32;

constexpr int FOOT_Y = 202;
constexpr int FOOT_W = SCR_W - L_X - 10;

constexpr int FIELD_PX = 140;
constexpr int FIELD_ZOOM = 256 * FIELD_PX / 232;
constexpr int FIELD_X = 300, FIELD_Y = 26;
constexpr float FIELD_IN = 144.0f;
constexpr float PX_PER_IN = FIELD_PX / FIELD_IN;
constexpr int POSE_Y = FIELD_Y + FIELD_PX + 10;

constexpr int RUN_W = 100, RUN_H = 34;
constexpr int RUN_X = FIELD_X, RUN_Y = 188;

constexpr int ALLY_W = 62, ALLY_H = 16;
constexpr int ALLY_X = FIELD_X + RUN_W + 8;
constexpr int ALLY_RED_Y = RUN_Y, ALLY_BLUE_Y = RUN_Y + ALLY_H + 2;

constexpr int PLAY_BTN_W = 100, PLAY_BTN_H = 34;
constexpr int PLAY_BTN_X = L_X, PLAY_BTN_Y = 72;
constexpr int BAR_X = L_X, BAR_Y = 126, BAR_W = L_W, BAR_H = 8;

constexpr int DIAG_X = CONTENT_X, DIAG_TOP = 42, DIAG_ROW = 17;
constexpr int DIAG_TEMP_X = 300, DIAG_CUR_X = 374, DIAG_DOT_X = 452;
constexpr int DIAG_ROWS = 11;
constexpr int DIAG_MOTORS = 3;
constexpr int DIAG_PISTONS = 3;

constexpr int MAX_PAGE_OBJ = 64;
lv_obj_t* g_page_obj[PAGES][MAX_PAGE_OBJ] = {};
int g_page_n[PAGES] = {};
int g_page = 0;

lv_obj_t* page_add(int p, lv_obj_t* o) {
  if (o != nullptr && g_page_n[p] < MAX_PAGE_OBJ) g_page_obj[p][g_page_n[p]++] = o;
  return o;
}

lv_obj_t* g_nav[PAGES] = {};
lv_obj_t* g_nav_icon[PAGES] = {};
LV_ATTRIBUTE_MEM_ALIGN uint8_t g_icon_buf[PAGES][LV_CANVAS_BUF_SIZE_TRUE_COLOR_ALPHA(ICON_PX, ICON_PX)];
lv_obj_t* g_list = nullptr;
lv_obj_t* g_items[MAX_ROUTINES] = {};
lv_obj_t* g_item_lbl[MAX_ROUTINES] = {};
lv_obj_t* g_foot = nullptr;
lv_obj_t* g_run = nullptr;
lv_obj_t* g_run_lbl = nullptr;
lv_obj_t* g_ally_red = nullptr;
lv_obj_t* g_ally_red_lbl = nullptr;
lv_obj_t* g_ally_blue = nullptr;
lv_obj_t* g_ally_blue_lbl = nullptr;
lv_obj_t* g_batt_lbl = nullptr;
lv_obj_t* g_state = nullptr;
lv_obj_t* g_dot = nullptr;
lv_obj_t* g_trail = nullptr;
lv_obj_t* g_bot = nullptr;
lv_obj_t* g_pose = nullptr;
lv_obj_t* g_play_lbl = nullptr;
lv_obj_t* g_play_fill = nullptr;
lv_obj_t* g_play_count = nullptr;
lv_obj_t* g_ghost = nullptr;
lv_obj_t* g_screen = nullptr;

lv_obj_t* g_diag_temp[DIAG_ROWS] = {};
lv_obj_t* g_diag_cur[DIAG_ROWS] = {};
lv_obj_t* g_diag_dot[DIAG_ROWS] = {};

void draw_icon(int which, uint32_t colour, uint32_t knockout) {
  lv_obj_t* cv = g_nav_icon[which];
  if (cv == nullptr) return;
  lv_canvas_fill_bg(cv, lv_color_hex(0x000000), LV_OPA_TRANSP);

  lv_draw_rect_dsc_t ink_dsc;
  lv_draw_rect_dsc_init(&ink_dsc);
  ink_dsc.bg_color = lv_color_hex(colour);
  ink_dsc.bg_opa = LV_OPA_COVER;

  switch (which) {
    case 0: {
      lv_point_t roof[3] = {{ICON_PX / 2, 1}, {0, 9}, {ICON_PX, 9}};
      lv_canvas_draw_polygon(cv, roof, 3, &ink_dsc);
      lv_canvas_draw_rect(cv, 3, 8, ICON_PX - 6, 9, &ink_dsc);
      lv_draw_rect_dsc_t door;
      lv_draw_rect_dsc_init(&door);
      door.bg_color = lv_color_hex(knockout);
      door.bg_opa = LV_OPA_COVER;
      lv_canvas_draw_rect(cv, 7, 11, 4, 6, &door);
      break;
    }
    case 1: {
      const int h[3] = {7, 14, 10};
      for (int i = 0; i < 3; ++i) {
        const int x = 2 + i * 6;
        lv_canvas_draw_rect(cv, x, ICON_PX - 2 - h[i], 3, h[i], &ink_dsc);
      }
      break;
    }
    default: {
      lv_point_t tri[3] = {{4, 2}, {4, ICON_PX - 2}, {ICON_PX - 2, ICON_PX / 2}};
      lv_canvas_draw_polygon(cv, tri, 3, &ink_dsc);
      break;
    }
  }
}

constexpr int BOT_PX = 34;
constexpr float BOT_IN = 15.0f;
LV_ATTRIBUTE_MEM_ALIGN uint8_t g_bot_buf[LV_CANVAS_BUF_SIZE_TRUE_COLOR_ALPHA(BOT_PX, BOT_PX)];
LV_ATTRIBUTE_MEM_ALIGN uint8_t g_ghost_buf[LV_CANVAS_BUF_SIZE_TRUE_COLOR_ALPHA(BOT_PX, BOT_PX)];

void draw_bot(lv_obj_t* canvas, float theta_deg, bool ghost) {
  if (canvas == nullptr) return;
  lv_canvas_fill_bg(canvas, lv_color_hex(0x000000), LV_OPA_TRANSP);

  const float t = theta_deg * 3.14159265f / 180.0f;
  const float s = std::sin(t), c = std::cos(t);
  const float half = BOT_IN * PX_PER_IN * 0.5f;
  const float mid = BOT_PX * 0.5f;

  auto put = [&](float fx, float fy, lv_point_t& p) {
    p.x = static_cast<lv_coord_t>(mid + (fx * c + fy * s));
    p.y = static_cast<lv_coord_t>(mid - (-fx * s + fy * c));
  };
  auto quad = [&](float x0, float y0, float x1, float y1, lv_draw_rect_dsc_t& d) {
    lv_point_t q[4];
    put(x0, y0, q[0]);
    put(x1, y0, q[1]);
    put(x1, y1, q[2]);
    put(x0, y1, q[3]);
    lv_canvas_draw_polygon(canvas, q, 4, &d);
  };

  lv_draw_rect_dsc_t body;
  lv_draw_rect_dsc_init(&body);
  body.bg_color = lv_color_hex(ink::TEXT);
  body.bg_opa = ghost ? LV_OPA_10 : LV_OPA_30;
  body.border_color = lv_color_hex(ghost ? ink::DIM : ink::TEXT);
  body.border_width = 1;
  body.border_opa = LV_OPA_COVER;
  quad(-half, -half, half, half, body);

  lv_draw_rect_dsc_t wheel;
  lv_draw_rect_dsc_init(&wheel);
  wheel.bg_color = lv_color_hex(ink::DIM);
  wheel.bg_opa = LV_OPA_COVER;
  for (int i = -1; i <= 1; ++i) {
    const float cy = i * half * 0.62f;
    quad(-half, cy - half * 0.17f, -half * 0.66f, cy + half * 0.17f, wheel);
    quad(half * 0.66f, cy - half * 0.17f, half, cy + half * 0.17f, wheel);
  }

  lv_draw_rect_dsc_t front;
  lv_draw_rect_dsc_init(&front);
  front.bg_color = lv_color_hex(ghost ? ink::EMBER : ink::GOLD);
  front.bg_opa = LV_OPA_COVER;
  quad(-half * 0.8f, half * 0.56f, half * 0.8f, half, front);
}

constexpr float FIELD_HALF_IN = FIELD_IN * 0.5f;
constexpr float BOT_HALF_IN = 7.5f;
constexpr float WALL_LIMIT = FIELD_HALF_IN - BOT_HALF_IN;

struct Goal {
  float x, y, r;
};
const Goal GOALS[] = {};
constexpr int GOAL_N = static_cast<int>(sizeof(GOALS) / sizeof(Goal));

bool g_pose_impossible = false;

bool collides(float x, float y) {
  if (x > WALL_LIMIT || x < -WALL_LIMIT) return true;
  if (y > WALL_LIMIT || y < -WALL_LIMIT) return true;
  for (int i = 0; i < GOAL_N; ++i) {
    const float dx = x - GOALS[i].x, dy = y - GOALS[i].y;
    const float hit = GOALS[i].r + BOT_HALF_IN;
    if (dx * dx + dy * dy < hit * hit) return true;
  }
  return false;
}

float clamp_in(float v) {
  if (v > WALL_LIMIT) return WALL_LIMIT;
  if (v < -WALL_LIMIT) return -WALL_LIMIT;
  return v;
}

constexpr int TRAIL_MAX = 120;
lv_point_t g_pts[TRAIL_MAX];
int g_pts_n = 0;

struct Snap {
  float x, y, t;
};
constexpr int SNAP_MAX = 200;
Snap g_path[SNAP_MAX];
int g_path_n = 0;
int g_play_i = 0;
bool g_playing = false;

lv_coord_t px_x(float x_in) {
  return static_cast<lv_coord_t>(FIELD_PX * 0.5f + x_in * PX_PER_IN);
}
lv_coord_t px_y(float y_in) {
  return static_cast<lv_coord_t>(FIELD_PX * 0.5f - y_in * PX_PER_IN);
}

void trail_clear() {
  g_pts_n = 0;
  g_path_n = 0;
  g_play_i = 0;
  g_playing = false;
  g_dirty = true;
}

lv_obj_t* label(lv_obj_t* p, int x, int y, const char* s, uint32_t c,
                const lv_font_t* f) {
  lv_obj_t* l = lv_label_create(p);
  lv_label_set_text(l, s);
  lv_obj_set_style_text_color(l, lv_color_hex(c), LV_PART_MAIN);
  lv_obj_set_style_text_font(l, f, LV_PART_MAIN);
  lv_obj_set_pos(l, x, y);
  return l;
}

lv_obj_t* caption(lv_obj_t* p, int x, int y, const char* s) {
  lv_obj_t* l = label(p, x, y, s, ink::DIM, &lv_font_montserrat_12);
  lv_obj_set_style_text_letter_space(l, 3, LV_PART_MAIN);
  return l;
}

lv_obj_t* box(lv_obj_t* scr, int x, int y, int w, int h, uint32_t bg,
              uint32_t edge, int radius) {
  lv_obj_t* o = lv_obj_create(scr);
  lv_obj_set_pos(o, x, y);
  lv_obj_set_size(o, w, h);
  lv_obj_set_style_bg_color(o, lv_color_hex(bg), LV_PART_MAIN);
  lv_obj_set_style_border_width(o, edge ? 1 : 0, LV_PART_MAIN);
  if (edge) lv_obj_set_style_border_color(o, lv_color_hex(edge), LV_PART_MAIN);
  lv_obj_set_style_radius(o, radius, LV_PART_MAIN);
  lv_obj_set_style_pad_all(o, 0, LV_PART_MAIN);
  lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE);
  return o;
}

lv_obj_t* centred(lv_obj_t* parent, const char* text, uint32_t colour,
                  const lv_font_t* font, int space) {
  lv_obj_t* l = lv_label_create(parent);
  lv_obj_set_style_text_font(l, font, LV_PART_MAIN);
  lv_obj_set_style_text_color(l, lv_color_hex(colour), LV_PART_MAIN);
  lv_obj_set_style_text_letter_space(l, space, LV_PART_MAIN);
  lv_label_set_text(l, text);
  lv_obj_center(l);
  return l;
}

bool in(int x, int y, int rx, int ry, int rw, int rh) {
  return x >= rx && x < rx + rw && y >= ry && y < ry + rh;
}

bool chassis_ready() { return chassis.drive_imu_calibrated(); }

void paint();

void show_page(int p) {
  g_page = p;
  for (int i = 0; i < PAGES; ++i) {
    for (int k = 0; k < g_page_n[i]; ++k) {
      if (i == p) lv_obj_clear_flag(g_page_obj[i][k], LV_OBJ_FLAG_HIDDEN);
      else lv_obj_add_flag(g_page_obj[i][k], LV_OBJ_FLAG_HIDDEN);
    }
    if (g_nav[i] == nullptr) continue;
    lv_obj_set_style_bg_color(g_nav[i],
                              lv_color_hex(i == p ? ink::GOLD : ink::CTRL),
                              LV_PART_MAIN);
    lv_obj_set_style_border_color(g_nav[i],
                                  lv_color_hex(i == p ? ink::GOLD : ink::EDGE),
                                  LV_PART_MAIN);
    draw_icon(i, i == p ? ink::BG : ink::DIM, i == p ? ink::GOLD : ink::BG);
  }
}

void paint() {
  const bool live = g_running;
  const bool on_main = g_page == 0;

  for (int i = 0; i < rows(); ++i) {
    if (g_items[i] == nullptr) continue;
    const bool sel = (i == g_selected);
    lv_obj_set_style_bg_color(g_items[i], lv_color_hex(sel ? ink::GOLD : ink::CARD),
                              LV_PART_MAIN);
    lv_obj_set_style_text_color(g_item_lbl[i],
                                lv_color_hex(sel ? ink::BG : ink::TEXT),
                                LV_PART_MAIN);
  }

  if (g_foot != nullptr) lv_label_set_text(g_foot, routine_name(g_selected));

  if (g_run != nullptr && on_main) {
    lv_obj_set_style_bg_color(g_run, lv_color_hex(live ? ink::EMBER : ink::GOLD),
                              LV_PART_MAIN);
    lv_obj_set_style_border_color(g_run,
                                  lv_color_hex(live ? ink::EMBER : ink::GOLD),
                                  LV_PART_MAIN);
    lv_label_set_text(g_run_lbl, live ? "RUNNING" : "RUN");
  }

  if (g_ally_red != nullptr) {
    const bool red = g_alliance == Alliance::Red;
    lv_obj_set_style_bg_color(g_ally_red, lv_color_hex(red ? ink::RED : ink::CTRL),
                              LV_PART_MAIN);
    lv_obj_set_style_border_color(g_ally_red, lv_color_hex(ink::RED), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_ally_red_lbl,
                                lv_color_hex(red ? ink::TEXT : ink::DIM),
                                LV_PART_MAIN);
    lv_obj_set_style_bg_color(g_ally_blue,
                              lv_color_hex(red ? ink::CTRL : ink::BLUE),
                              LV_PART_MAIN);
    lv_obj_set_style_border_color(g_ally_blue, lv_color_hex(ink::BLUE), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_ally_blue_lbl,
                                lv_color_hex(red ? ink::DIM : ink::TEXT),
                                LV_PART_MAIN);
  }

  if (g_state != nullptr) {
    const bool refused =
        g_refusal != nullptr && (pros::millis() - g_refusal_at) < 2500;
    const char* text = refused             ? g_refusal
                       : registry_n() == 0 ? "NO ROUTINES"
                       : !chassis_ready()  ? "CALIBRATING"
                       : pros::competition::is_connected() && !live ? "FIELD"
                       : g_pose_impossible ? "ODOM LOST"
                       : live              ? "DRIVING"
                                           : "READY";
    lv_label_set_text(g_state, text);
    lv_obj_set_style_text_color(
        g_state,
        lv_color_hex(refused || g_pose_impossible ? ink::RED
                                                  : (live ? ink::GOLD : ink::DIM)),
        LV_PART_MAIN);
    lv_obj_set_style_bg_color(g_dot,
                              lv_color_hex(g_pose_impossible ? ink::RED
                                           : !chassis_ready() ? ink::WARN
                                           : live             ? ink::GOLD
                                                              : ink::GOOD),
                              LV_PART_MAIN);
  }

  if (g_play_lbl != nullptr) lv_label_set_text(g_play_lbl, g_playing ? "PAUSE" : "PLAY");
}

void select(int i) {
  if (i < 0 || i >= registry_n()) return;
  g_selected = i;
  printf("auton selected: %s\n", routine_name(i));
}

void set_alliance(Alliance a) {
  if (g_alliance == a) return;
  g_alliance = a;
  printf("alliance: %s\n", a == Alliance::Red ? "RED" : "BLUE");
  paint();
}

void sample() {
  const float raw_x = static_cast<float>(chassis.odom_x_get());
  const float raw_y = static_cast<float>(chassis.odom_y_get());
  const float raw_t = static_cast<float>(chassis.odom_theta_get());

  g_pose_impossible = collides(raw_x, raw_y);
  const lv_coord_t x = px_x(clamp_in(raw_x));
  const lv_coord_t y = px_y(clamp_in(raw_y));

  if (g_bot != nullptr) {
    lv_obj_set_pos(g_bot, FIELD_X + x - BOT_PX / 2, FIELD_Y + y - BOT_PX / 2);
    draw_bot(g_bot, raw_t, false);
  }
  if (g_pose != nullptr) {
    char buf[48];
    std::snprintf(buf, sizeof(buf), "X %6.1f   Y %6.1f   H %4.0f",
                  static_cast<double>(raw_x), static_cast<double>(raw_y),
                  static_cast<double>(raw_t));
    lv_label_set_text(g_pose, buf);
  }

  if (g_pts_n > 0) {
    const lv_coord_t dx = x - g_pts[g_pts_n - 1].x;
    const lv_coord_t dy = y - g_pts[g_pts_n - 1].y;
    if (dx * dx + dy * dy < 4) return;
  }
  if (g_pts_n >= TRAIL_MAX) return;

  g_pts[g_pts_n].x = x;
  g_pts[g_pts_n].y = y;
  ++g_pts_n;
  if (g_trail != nullptr && g_pts_n >= 2) lv_line_set_points(g_trail, g_pts, g_pts_n);

  if (g_path_n < SNAP_MAX) {
    g_path[g_path_n].x = raw_x;
    g_path[g_path_n].y = raw_y;
    g_path[g_path_n].t = raw_t;
    ++g_path_n;
  }
}

void draw_playback() {
  if (g_ghost == nullptr) return;

  if (g_path_n == 0) {
    lv_obj_add_flag(g_ghost, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_width(g_play_fill, 1);
    if (g_play_count != nullptr) lv_label_set_text(g_play_count, "nothing recorded yet");
    return;
  }

  if (g_play_i >= g_path_n) g_play_i = g_path_n - 1;
  const Snap& s = g_path[g_play_i];

  if (g_page == 2) lv_obj_clear_flag(g_ghost, LV_OBJ_FLAG_HIDDEN);
  lv_obj_set_pos(g_ghost, FIELD_X + px_x(s.x) - BOT_PX / 2,
                 FIELD_Y + px_y(s.y) - BOT_PX / 2);
  draw_bot(g_ghost, s.t, true);

  const int w = BAR_W * (g_play_i + 1) / g_path_n;
  lv_obj_set_width(g_play_fill, w < 1 ? 1 : w);

  char b[48];
  std::snprintf(b, sizeof(b), "%d / %d    X %.0f  Y %.0f  H %.0f", g_play_i + 1,
                g_path_n, static_cast<double>(s.x), static_cast<double>(s.y),
                static_cast<double>(s.t));
  if (g_play_count != nullptr) lv_label_set_text(g_play_count, b);
}

const char* DEV_NAME[DIAG_ROWS] = {"DRIVE LEFT",   "DRIVE RIGHT",
                                   "LIFT",         "CLAW",
                                   "LEFT TOGGLE",  "RIGHT TOGGLE",
                                   "IMU",          "BACK TRACKER",
                                   "CLAW DIST",    "TOGGLE DIST",
                                   "LIFT POS"};

double group_hottest(std::vector<pros::Motor>& motors) {
  double hot = 0;
  for (auto& m : motors) hot = std::fmax(hot, m.get_temperature());
  return hot;
}

double group_amps(std::vector<pros::Motor>& motors) {
  double a = 0;
  for (auto& m : motors) a += m.get_current_draw();
  return a / 1000.0;
}

double hottest(const std::vector<double>& v) {
  double hot = 0;
  for (double t : v) hot = std::fmax(hot, t);
  return hot;
}

double total(const std::vector<std::int32_t>& v) {
  double a = 0;
  for (std::int32_t c : v) a += c;
  return a;
}

void step_diag() {
  if (g_diag_temp[0] == nullptr) return;

  const double temp[DIAG_MOTORS] = {group_hottest(chassis.left_motors),
                                    group_hottest(chassis.right_motors),
                                    hottest(lift.get_temperature_all())};
  const double amps[DIAG_MOTORS] = {group_amps(chassis.left_motors),
                                    group_amps(chassis.right_motors),
                                    total(lift.get_current_draw_all()) / 1000.0};
  const bool pneumatic[DIAG_PISTONS] = {Claw.get(), LeftToggle.get(),
                                        RightToggle.get()};

  const double heading = chassis.imu.get_heading();
  const bool tracker_alive =
      chassis.odom_tracker_back != nullptr &&
      chassis.odom_tracker_back->get() != PROS_ERR_F;
  const int dist_mm[2] = {ClawDist.get(), ToggleDist.get()};
  const bool dist_alive[2] = {dist_mm[0] > 0 && dist_mm[0] != PROS_ERR,
                              dist_mm[1] > 0 && dist_mm[1] != PROS_ERR};

  const bool alive[DIAG_ROWS] = {
      temp[0] > 0,   temp[1] > 0,   temp[2] > 0,
      pneumatic[0],  pneumatic[1],  pneumatic[2],
      std::isfinite(heading) && heading != PROS_ERR_F, tracker_alive,
      dist_alive[0], dist_alive[1], temp[2] > 0};

  char b[16];
  for (int i = 0; i < DIAG_ROWS; ++i) {
    if (i < DIAG_MOTORS) {
      std::snprintf(b, sizeof(b), "%.0f C", temp[i]);
      lv_label_set_text(g_diag_temp[i], b);
      std::snprintf(b, sizeof(b), "%.1f A", amps[i]);
      lv_label_set_text(g_diag_cur[i], b);
      lv_obj_set_style_text_color(
          g_diag_temp[i],
          lv_color_hex(temp[i] > 55 ? ink::RED
                                    : (temp[i] > 45 ? ink::WARN : ink::TEXT)),
          LV_PART_MAIN);
    } else if (i < DIAG_MOTORS + DIAG_PISTONS) {
      const bool on = pneumatic[i - DIAG_MOTORS];
      lv_label_set_text(g_diag_temp[i], on ? "ON" : "OFF");
      lv_label_set_text(g_diag_cur[i], "");
      lv_obj_set_style_text_color(
          g_diag_temp[i], lv_color_hex(on ? ink::GOLD : ink::DIM),
          LV_PART_MAIN);
    } else if (i == DIAG_ROWS - 1) {
      std::snprintf(b, sizeof(b), "%.1f", lift.get_position());
      lv_label_set_text(g_diag_temp[i], b);
      lv_label_set_text(g_diag_cur[i], "ticks");
      lv_obj_set_style_text_color(g_diag_temp[i], lv_color_hex(ink::TEXT),
                                  LV_PART_MAIN);
    } else if (i >= DIAG_ROWS - 3) {
      const int d = i - (DIAG_ROWS - 3);
      const double in_now = dist_mm[d] / 25.4;
      const double gate = d == 0 ? 2.5 : 7.5;
      if (dist_alive[d]) {
        std::snprintf(b, sizeof(b), "%.1f in", in_now);
      } else {
        std::snprintf(b, sizeof(b), "--");
      }
      lv_label_set_text(g_diag_temp[i], b);
      lv_label_set_text(g_diag_cur[i], "");
      lv_obj_set_style_text_color(
          g_diag_temp[i],
          lv_color_hex(dist_alive[d] && in_now < gate ? ink::GOLD
                                                          : ink::TEXT),
          LV_PART_MAIN);
    } else {
      lv_label_set_text(g_diag_temp[i], alive[i] ? "reporting" : "silent");
      lv_label_set_text(g_diag_cur[i], "");
    }
    lv_obj_set_style_bg_color(g_diag_dot[i],
                              lv_color_hex(alive[i] ? ink::GOOD : ink::RED),
                              LV_PART_MAIN);
  }
}

void step_battery() {
  if (g_batt_lbl == nullptr) return;
  int pct = pros::battery::get_capacity();
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;

  char b[8];
  std::snprintf(b, sizeof(b), "%d%%", pct);
  lv_label_set_text(g_batt_lbl, b);
  lv_obj_set_style_text_color(
      g_batt_lbl,
      lv_color_hex(pct < 25 ? ink::RED : (pct < 50 ? ink::WARN : ink::TEXT)),
      LV_PART_MAIN);
}

int list_max_scroll() {
  const int content = rows() * ITEM_H;
  return content > LIST_H ? content - LIST_H : 0;
}

void list_scroll_to(int y) {
  if (g_list == nullptr) return;
  const int cap = list_max_scroll();
  if (y < 0) y = 0;
  if (y > cap) y = cap;
  lv_obj_scroll_to_y(g_list, y, LV_ANIM_OFF);
}

void poll_touch() {
  static bool was_down = false;
  static int press_x = 0, press_y = 0;
  static int scroll_at_press = 0;
  static bool dragging = false;
  static bool press_in_list = false;

  const pros::screen_touch_status_s_t t = pros::screen::touch_status();
  const bool down = (t.touch_status == pros::E_TOUCH_PRESSED ||
                     t.touch_status == pros::E_TOUCH_HELD);
  const int x = t.x, y = t.y;

  if (down && !was_down) {
    press_x = x;
    press_y = y;
    dragging = false;
    press_in_list = (g_page == 0 && g_list != nullptr &&
                     in(x, y, L_X, LIST_Y, L_W, LIST_H));
    scroll_at_press = press_in_list ? lv_obj_get_scroll_y(g_list) : 0;
  } else if (down && was_down) {
    if (press_in_list) {
      const int dy = y - press_y;
      if (!dragging && (dy > 6 || dy < -6)) dragging = true;
      if (dragging) list_scroll_to(scroll_at_press - dy);
    }
  } else if (!down && was_down) {
    if (!dragging) {
      const int tx = press_x, ty = press_y;
      bool handled = false;

      for (int i = 0; i < PAGES && !handled; ++i) {
        if (in(tx, ty, NAV_X, nav_y(i), NAV_D, NAV_D)) {
          show_page(i);
          paint();
          if (i == 2) draw_playback();
          handled = true;
        }
      }

      if (!handled && g_page == 0) {
        if (press_in_list) {
          const int row = (ty - LIST_Y + lv_obj_get_scroll_y(g_list)) / ITEM_H;
          select(row);
          paint();
        } else if (in(tx, ty, RUN_X, RUN_Y, RUN_W, RUN_H)) {
          if (!g_running) request_run();
        } else if (in(tx, ty, ALLY_X, ALLY_RED_Y, ALLY_W, ALLY_H)) {
          set_alliance(Alliance::Red);
        } else if (in(tx, ty, ALLY_X, ALLY_BLUE_Y, ALLY_W, ALLY_H)) {
          set_alliance(Alliance::Blue);
        }
      } else if (!handled && g_page == 2) {
        if (in(tx, ty, PLAY_BTN_X, PLAY_BTN_Y, PLAY_BTN_W, PLAY_BTN_H)) {
          g_playing = !g_playing;
          if (g_playing && g_play_i >= g_path_n - 1) g_play_i = 0;
          paint();
        } else if (in(tx, ty, BAR_X, BAR_Y - 10, BAR_W, BAR_H + 20) && g_path_n > 0) {
          g_playing = false;
          g_play_i = (tx - BAR_X) * g_path_n / BAR_W;
          if (g_play_i < 0) g_play_i = 0;
          if (g_play_i >= g_path_n) g_play_i = g_path_n - 1;
          draw_playback();
          paint();
        }
      }
    }
    dragging = false;
    press_in_list = false;
  }

  was_down = down;
}

constexpr int CHORD_TICKS = 3;

void poll_chord() {
  static bool was_held = false;
  const bool held = master.get_digital(pros::E_CONTROLLER_DIGITAL_UP) &&
                    master.get_digital(pros::E_CONTROLLER_DIGITAL_B);
  if (held && !was_held && !g_running) request_run();
  was_held = held;
}

void settle_subsystems() {
  const uint32_t cap = pros::millis() + 2000;
  double last_lift = hottest(lift.get_position_all());
  uint32_t still = 0;

  while (pros::millis() < cap) {
    pros::delay(20);
    const double now_lift = hottest(lift.get_position_all());
    const bool moving = std::fabs(now_lift - last_lift) > 1.0;
    last_lift = now_lift;

    if (moving) {
      still = 0;
      continue;
    }
    still += 20;
    if (still >= 100) return;
  }
  printf("run: lift still moving after 2000 ms\n");
}

void watch_run() {
  if (!g_running) return;
  if (g_field_run) {
    if (!pros::competition::is_autonomous()) {
      g_running = false;
      g_dirty = true;
    }
    return;
  }
  if (g_run_task != nullptr &&
      g_run_task->get_state() == pros::E_TASK_STATE_DELETED) {
    g_running = false;
    g_dirty = true;
  }
}

void pump(void*) {
  int tick = 0;
  while (true) {
    if ((tick % 4) == 0) sample();
    if ((tick % 25) == 0 && g_page == 1) step_diag();
    if ((tick % 50) == 0) step_battery();

    if (g_playing && g_page == 2 && (tick % 2) == 0) {
      if (g_play_i + 1 < g_path_n) {
        ++g_play_i;
      } else {
        g_playing = false;
        paint();
      }
      draw_playback();
    }

    if (g_running && (tick % 12) == 0) {
      printf("  ..     X %.1f  Y %.1f  H %.0f\n", chassis.odom_x_get(),
             chassis.odom_y_get(), chassis.odom_theta_get());
    }

    watch_run();
    if (g_screen != nullptr && lv_scr_act() != g_screen &&
        !chassis.pid_tuner_enabled()) {
      lv_scr_load(g_screen);
    }
    if ((tick % CHORD_TICKS) == 0 && !pros::competition::is_connected()) poll_chord();

    static bool was_running = false;
    if (g_running != was_running) {
      was_running = g_running;
      paint();
    }

    if (g_dirty) {
      g_dirty = false;
      if (g_trail != nullptr) {
        lv_line_set_points(g_trail, g_pts, g_pts_n >= 2 ? g_pts_n : 0);
      }
      paint();
    }

    ++tick;
    lv_timer_handler();
    lv_refr_now(NULL);
    poll_touch();
    pros::delay(20);
  }
}

void build_chrome(lv_obj_t* scr) {
  lv_obj_t* logo = lv_img_create(scr);
  lv_img_set_src(logo, &logo_img);
  lv_img_set_pivot(logo, 0, 0);
  lv_img_set_zoom(logo, LOGO_ZOOM);
  lv_obj_set_pos(logo, LOGO_X, LOGO_Y);

  for (int i = 0; i < PAGES; ++i) {
    g_nav[i] = box(scr, NAV_X, nav_y(i), NAV_D, NAV_D, ink::BG, ink::EDGE,
                   NAV_D / 2);
    g_nav_icon[i] = lv_canvas_create(scr);
    lv_canvas_set_buffer(g_nav_icon[i], g_icon_buf[i], ICON_PX, ICON_PX,
                         LV_IMG_CF_TRUE_COLOR_ALPHA);
    lv_obj_set_pos(g_nav_icon[i], NAV_X + ICON_OFF, nav_y(i) + ICON_OFF);
    draw_icon(i, ink::DIM, ink::BG);
  }

  g_dot = box(scr, DOT_X, DOT_Y, 8, 8, ink::GOOD, 0, 4);
  g_state = label(scr, STATE_X, BAR_TOP_Y, "READY", ink::DIM,
                  &lv_font_montserrat_14);
  lv_obj_set_style_text_letter_space(g_state, 3, LV_PART_MAIN);

  g_batt_lbl = label(scr, BATT_X, BAR_TOP_Y - 2, "--", ink::TEXT,
                     &lv_font_montserrat_16);
  lv_obj_set_width(g_batt_lbl, BATT_W);
  lv_obj_set_style_text_align(g_batt_lbl, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);

  box(scr, 0, STRIP_RED_Y, SCR_W, STRIP_H, ink::RED, 0, 0);
  box(scr, 0, STRIP_GOLD_Y, SCR_W, STRIP_H, ink::GOLD, 0, 0);
}

void build_field(lv_obj_t* scr, int page) {
  lv_obj_t* fld = lv_img_create(scr);
  lv_img_set_src(fld, &field_img);
  lv_img_set_pivot(fld, 0, 0);
  lv_img_set_zoom(fld, FIELD_ZOOM);
  lv_obj_set_pos(fld, FIELD_X, FIELD_Y);
  page_add(page, fld);

  page_add(page, box(scr, FIELD_X - 6, FIELD_Y, 1, FIELD_PX, ink::EDGE, 0, 0));
  page_add(page, box(scr, FIELD_X, FIELD_Y + FIELD_PX + 5, FIELD_PX, 1, ink::EDGE,
                     0, 0));
}

void build_list(lv_obj_t* scr) {
  g_list = lv_obj_create(scr);
  lv_obj_set_pos(g_list, L_X, LIST_Y);
  lv_obj_set_size(g_list, L_W, LIST_H);
  lv_obj_set_style_bg_opa(g_list, LV_OPA_TRANSP, LV_PART_MAIN);
  lv_obj_set_style_border_width(g_list, 0, LV_PART_MAIN);
  lv_obj_set_style_pad_all(g_list, 0, LV_PART_MAIN);
  lv_obj_set_style_radius(g_list, 0, LV_PART_MAIN);
  lv_obj_add_flag(g_list, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_clear_flag(g_list, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_clear_flag(g_list, LV_OBJ_FLAG_SCROLL_ELASTIC);
  lv_obj_clear_flag(g_list, LV_OBJ_FLAG_SCROLL_MOMENTUM);
  lv_obj_set_scroll_dir(g_list, LV_DIR_VER);
  lv_obj_set_scrollbar_mode(g_list, LV_SCROLLBAR_MODE_AUTO);
  lv_obj_set_style_bg_color(g_list, lv_color_hex(ink::GOLD), LV_PART_SCROLLBAR);
  lv_obj_set_style_bg_opa(g_list, LV_OPA_60, LV_PART_SCROLLBAR);
  lv_obj_set_style_width(g_list, 3, LV_PART_SCROLLBAR);
  lv_obj_set_style_radius(g_list, 2, LV_PART_SCROLLBAR);
  page_add(0, g_list);

  for (int i = 0; i < rows(); ++i) {
    g_items[i] = lv_obj_create(g_list);
    lv_obj_set_pos(g_items[i], 0, i * ITEM_H);
    lv_obj_set_size(g_items[i], L_W - 10, ITEM_H - 4);
    lv_obj_set_style_bg_color(g_items[i], lv_color_hex(ink::CARD), LV_PART_MAIN);
    lv_obj_set_style_border_width(g_items[i], 0, LV_PART_MAIN);
    lv_obj_set_style_radius(g_items[i], 4, LV_PART_MAIN);
    lv_obj_set_style_pad_all(g_items[i], 0, LV_PART_MAIN);
    lv_obj_clear_flag(g_items[i], LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(g_items[i], LV_OBJ_FLAG_CLICKABLE);

    g_item_lbl[i] = lv_label_create(g_items[i]);
    lv_label_set_long_mode(g_item_lbl[i], LV_LABEL_LONG_DOT);
    lv_obj_set_width(g_item_lbl[i], L_W - 34);
    lv_label_set_text(g_item_lbl[i], routine_name(i));
    lv_obj_set_style_text_font(g_item_lbl[i], &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_set_style_text_color(g_item_lbl[i], lv_color_hex(ink::TEXT), LV_PART_MAIN);
    lv_obj_align(g_item_lbl[i], LV_ALIGN_LEFT_MID, 12, 0);
  }
}

void build_main(lv_obj_t* scr) {
  page_add(0, caption(scr, L_X, CAP_Y, "ROUTINE"));
  page_add(0, box(scr, L_X, RULE_Y, L_W, 1, ink::GOLD, 0, 0));

  build_list(scr);

  g_foot = label(scr, L_X, FOOT_Y, routine_name(0), ink::GOLD,
                 &lv_font_montserrat_16);
  lv_label_set_long_mode(g_foot, LV_LABEL_LONG_DOT);
  lv_obj_set_width(g_foot, FOOT_W);
  page_add(0, g_foot);

  build_field(scr, 0);

  g_trail = lv_line_create(scr);
  lv_obj_set_pos(g_trail, FIELD_X, FIELD_Y);
  lv_obj_set_size(g_trail, FIELD_PX, FIELD_PX);
  lv_obj_set_style_line_color(g_trail, lv_color_hex(ink::GOLD), LV_PART_MAIN);
  lv_obj_set_style_line_width(g_trail, 2, LV_PART_MAIN);
  lv_obj_set_style_line_rounded(g_trail, true, LV_PART_MAIN);
  page_add(0, g_trail);

  g_bot = lv_canvas_create(scr);
  lv_canvas_set_buffer(g_bot, g_bot_buf, BOT_PX, BOT_PX, LV_IMG_CF_TRUE_COLOR_ALPHA);
  lv_obj_set_pos(g_bot, FIELD_X + px_x(0) - BOT_PX / 2,
                 FIELD_Y + px_y(0) - BOT_PX / 2);
  draw_bot(g_bot, 0, false);
  page_add(0, g_bot);

  g_pose = label(scr, FIELD_X, POSE_Y, "X    0.0   Y    0.0   H    0", ink::GOLD,
                 &lv_font_unscii_8);
  lv_obj_set_style_text_letter_space(g_pose, 1, LV_PART_MAIN);
  page_add(0, g_pose);

  g_run = box(scr, RUN_X, RUN_Y, RUN_W, RUN_H, ink::GOLD, ink::GOLD, RUN_H / 2);
  g_run_lbl = centred(g_run, "RUN", ink::BG, &lv_font_montserrat_20, 5);
  lv_obj_align(g_run_lbl, LV_ALIGN_CENTER, 2, 0);
  page_add(0, g_run);

  g_ally_red = box(scr, ALLY_X, ALLY_RED_Y, ALLY_W, ALLY_H, ink::RED, ink::RED,
                   ALLY_H / 2);
  g_ally_red_lbl = centred(g_ally_red, "RED", ink::TEXT, &lv_font_montserrat_12, 2);
  lv_obj_align(g_ally_red_lbl, LV_ALIGN_CENTER, 1, 0);
  g_ally_blue = box(scr, ALLY_X, ALLY_BLUE_Y, ALLY_W, ALLY_H, ink::CTRL, ink::BLUE,
                    ALLY_H / 2);
  g_ally_blue_lbl = centred(g_ally_blue, "BLUE", ink::DIM, &lv_font_montserrat_12, 2);
  lv_obj_align(g_ally_blue_lbl, LV_ALIGN_CENTER, 1, 0);
  page_add(0, g_ally_red);
  page_add(0, g_ally_blue);
}

void build_diag(lv_obj_t* scr) {
  page_add(1, caption(scr, DIAG_X, CAP_Y, "DIAGNOSTICS"));
  page_add(1, caption(scr, DIAG_TEMP_X, CAP_Y, "TEMP"));
  page_add(1, caption(scr, DIAG_CUR_X, CAP_Y, "DRAW"));
  page_add(1, box(scr, DIAG_X, RULE_Y, SCR_W - DIAG_X - 10, 1, ink::GOLD, 0, 0));

  for (int i = 0; i < DIAG_ROWS; ++i) {
    const int y = DIAG_TOP + i * DIAG_ROW;
    page_add(1, label(scr, DIAG_X, y, DEV_NAME[i], ink::TEXT,
                      &lv_font_montserrat_14));
    g_diag_temp[i] = label(scr, DIAG_TEMP_X, y, "--", ink::TEXT,
                           &lv_font_montserrat_14);
    g_diag_cur[i] = label(scr, DIAG_CUR_X, y, "--", ink::DIM,
                          &lv_font_montserrat_14);
    g_diag_dot[i] = box(scr, DIAG_DOT_X, y + 5, 8, 8, ink::GOOD, 0, 4);
    page_add(1, g_diag_temp[i]);
    page_add(1, g_diag_cur[i]);
    page_add(1, g_diag_dot[i]);
  }
}

void build_play(lv_obj_t* scr) {
  page_add(2, caption(scr, L_X, CAP_Y, "ROUTE"));
  page_add(2, box(scr, L_X, RULE_Y, L_W, 1, ink::GOLD, 0, 0));
  g_play_count = label(scr, L_X, RULE_Y + 10, "nothing recorded yet", ink::TEXT,
                       &lv_font_montserrat_16);
  page_add(2, g_play_count);

  lv_obj_t* btn = box(scr, PLAY_BTN_X, PLAY_BTN_Y, PLAY_BTN_W, PLAY_BTN_H, ink::BG,
                      ink::GOLD, PLAY_BTN_H / 2);
  g_play_lbl = centred(btn, "PLAY", ink::GOLD, &lv_font_montserrat_16, 3);
  lv_obj_align(g_play_lbl, LV_ALIGN_CENTER, 2, 0);
  page_add(2, btn);

  page_add(2, box(scr, BAR_X, BAR_Y, BAR_W, BAR_H, ink::CTRL, 0, BAR_H / 2));
  g_play_fill = box(scr, BAR_X, BAR_Y, 1, BAR_H, ink::GOLD, 0, BAR_H / 2);
  page_add(2, g_play_fill);
  page_add(2, caption(scr, BAR_X, BAR_Y + 16, "TAP TO SCRUB"));

  build_field(scr, 2);

  g_ghost = lv_canvas_create(scr);
  lv_canvas_set_buffer(g_ghost, g_ghost_buf, BOT_PX, BOT_PX,
                       LV_IMG_CF_TRUE_COLOR_ALPHA);
  lv_obj_set_pos(g_ghost, FIELD_X, FIELD_Y);
  draw_bot(g_ghost, 0, true);
  page_add(2, g_ghost);
}

}

void init() {
  screen_register_autons();
  pursuit::register_sd_paths();
  printf("screen: %d routines registered\n", registry_n());

  int waited = 0;
  while (waited < 5000 && (!lv_is_initialized() || lv_scr_act() == nullptr)) {
    pros::delay(10);
    waited += 10;
  }

  if (lv_scr_act() == nullptr) {
    printf("screen: LVGL never came up after %d ms, selector disabled\n", waited);
    return;
  }
  printf("screen: display ready after %d ms\n", waited);

  lv_obj_t* scr = lv_obj_create(NULL);
  g_screen = scr;

  lv_obj_set_style_bg_color(scr, lv_color_hex(ink::BG), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);

  build_chrome(scr);
  build_main(scr);
  build_diag(scr);
  build_play(scr);

  show_page(0);
  paint();
  lv_scr_load(scr);
  lv_refr_now(NULL);

  pros::Task pump_task(pump, nullptr, "lvgl_pump");
  printf("screen: ready, %d routines\n", registry_n());
}

void run_selected() {
  trail_clear();
  g_field_run = pros::competition::is_autonomous();
  g_running = true;
  g_dirty = true;

  printf("auton: running %s  alliance %s\n", routine_name(g_selected),
         alliance_name());
  printf("  start  X %.1f  Y %.1f  H %.0f\n", chassis.odom_x_get(),
         chassis.odom_y_get(), chassis.odom_theta_get());

  pros::task_t op = pros::c::task_get_by_name("User Operator Control (PROS)");
  const bool hold_op = op != nullptr && op != pros::c::task_get_current();
  const pros::motor_brake_mode_e_t brake = chassis.drive_brake_get();
  if (hold_op) {
    pros::c::task_suspend(op);
    chassis.drive_set(0, 0);
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    printf("run: opcontrol held\n");
  }

  const uint32_t t0 = pros::millis();
  void (*fn)() = routine_run(g_selected);
  if (fn == nullptr) {
    printf("auton: nothing selected, %d registered\n", registry_n());
  } else {
    fn();
    if (chassis.drive_mode_get() != ez::DISABLE) chassis.pid_wait();
    settle_subsystems();
  }

  printf("  end    X %.1f  Y %.1f  H %.0f  (%lu ms)\n", chassis.odom_x_get(),
         chassis.odom_y_get(), chassis.odom_theta_get(),
         static_cast<unsigned long>(pros::millis() - t0));

  if (hold_op) {
    chassis.drive_set(0, 0);
    chassis.drive_brake_set(brake);
    pros::c::task_resume(op);
    printf("run: opcontrol released\n");
  }

  g_running = false;
  g_field_run = false;
  g_dirty = true;
  printf("auton: done\n");
}

bool refuse(const char* why) {
  g_refusal = why;
  g_refusal_at = pros::millis();
  g_dirty = true;
  printf("run refused: %s\n", why);
  return false;
}

bool request_run() {
  if (pros::competition::is_connected()) return refuse("FIELD CONTROL");
  if (g_running) return refuse("ALREADY RUNNING");
  if (!chassis.drive_imu_calibrated()) return refuse("CALIBRATING");
  if (routine_run(g_selected) == nullptr) return refuse("NO ROUTINE");

  g_refusal = nullptr;
  if (g_run_task != nullptr) {
    g_run_task->join();
    delete g_run_task;
    g_run_task = nullptr;
  }
  printf("run: starting %s\n", routine_name(g_selected));
  g_run_task = new pros::Task([] { run_selected(); }, "auton_run");
  return true;
}

bool take_run_request() { return false; }

void request_stop() {
  if (!g_running) return;
  chassis.pid_targets_reset();
  chassis.drive_set(0, 0);
  g_running = false;
  g_dirty = true;
  printf("run stopped\n");
}

bool add_routine(const char* name, void (*run)()) {
  if (name == nullptr || run == nullptr) return false;
  int& n = registry_n();
  for (int i = 0; i < n; ++i) {
    if (registry()[i].run == run) return false;
  }
  if (n >= MAX_ROUTINES) return false;
  registry()[n].name = name;
  registry()[n].run = run;
  ++n;
  return true;
}

int routine_count() { return registry_n(); }

const char* routine_name(int i) {
  if (i < 0 || i >= registry_n()) return "No routine";
  return registry()[i].name;
}

bool running() { return g_running; }

void clear_running() { g_running = false; }

const char* selected_name() { return routine_name(g_selected); }

Alliance alliance() { return g_alliance; }
bool is_red() { return g_alliance == Alliance::Red; }
bool is_blue() { return g_alliance == Alliance::Blue; }
const char* alliance_name() { return g_alliance == Alliance::Red ? "RED" : "BLUE"; }

}
