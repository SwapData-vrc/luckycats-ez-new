#include "autons.hpp"
#include "screen.hpp"

void screen_register_autons() {
  screen::add_routine("Nearside2", nearside2);
  screen::add_routine("Skills", skills);
}

namespace {
const bool auton_table_registered = (screen_register_autons(), true);
}
