#pragma once

namespace screen {

constexpr int MAX_ROUTINES = 24;

bool add_routine(const char* name, void (*run)());
int routine_count();
const char* routine_name(int i);

enum class Alliance { Red, Blue };

Alliance alliance();
bool is_red();
bool is_blue();
const char* alliance_name();

void init();

void run_selected();
bool request_run();
bool take_run_request();
void request_stop();
bool running();
void clear_running();

const char* selected_name();

}

void screen_register_autons();
