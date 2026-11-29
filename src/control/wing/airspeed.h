#pragma once

void wing_airspeed_update();
float wing_airspeed_max_climb();
// Ground maintenance: record that profile.navigation.cruise_speed and
// profile.wing.airspeed_scale were persisted.
void wing_airspeed_mark_saved();
