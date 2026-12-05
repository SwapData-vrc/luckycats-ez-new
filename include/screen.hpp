#pragma once

namespace screen {

enum class Alliance { Red, Blue };

Alliance alliance();
bool is_red();
bool is_blue();
const char* alliance_name();

void init();

void run_selected();
bool request_run();
void request_stop();
bool running();
void clear_running();

const char* selected_name();

}
