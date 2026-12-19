#pragma once

#include <stdint.h>

// Mock hardware functions
void mock_hardware_reset_all(void);
void mock_hardware_init(void);

// Native flash and blackbox storage are files in the working directory. Run the
// suite in a private one, away from simulator data and other running suites.
bool test_storage_open();
void test_storage_close();
