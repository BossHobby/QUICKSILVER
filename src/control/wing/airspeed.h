#pragma once

void wing_airspeed_update();
float wing_nav_pitch();
// Ground maintenance: record that profile.navigation.cruise_speed was persisted.
void wing_airspeed_mark_saved();
