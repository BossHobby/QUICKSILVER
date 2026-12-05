#pragma once

bool wing_launch_in_progress();
float wing_launch_target_pitch();
void wing_launch_reset_pids_if_needed();
float wing_autolaunch_throttle();
