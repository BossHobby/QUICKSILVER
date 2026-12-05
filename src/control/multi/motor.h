#pragma once

#include <stdbool.h>

#include "core/project.h"

#define MULTI_MOTOR_COUNT 4

void motor_test_calc(bool motortest_usb);
void motor_mixer_reset(void);
void motor_mixer_calc(void);
