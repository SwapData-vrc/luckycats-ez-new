#include "autons.hpp"
#include "screen.hpp"

void screen_register_autons() {
  screen::add_routine("Far Side", far_side);
  screen::add_routine("Measure Offsets", measure_offsets);
}

namespace {
const bool auton_table_registered = (screen_register_autons(), true);
}
