#pragma once

void wing_airspeed_update();
float wing_nav_pitch();
// Store a learned cruise speed once landed; see wing_update_autotrim().
void wing_airspeed_save(bool armed_at_start);
// Record that profile.navigation.cruise_speed was written to flash.
void wing_airspeed_mark_saved();
