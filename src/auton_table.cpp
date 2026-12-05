#include "autons.hpp"
#include "screen.hpp"

void screen_register_autons() {
  screen::add_routine("Far Side", far_side);
  screen::add_routine("Measure Offsets", measure_offsets);
}
