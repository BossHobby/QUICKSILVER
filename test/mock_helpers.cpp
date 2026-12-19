#include "mock_helpers.h"

#include <stdlib.h>
#include <unistd.h>

static char storage_dir[] = "/tmp/quicksilver-test-XXXXXX";

// Mock hardware functions
void mock_hardware_reset_all(void) {
}

void mock_hardware_init(void) {
  // Initialize mock hardware
}

bool test_storage_open() {
  return mkdtemp(storage_dir) && chdir(storage_dir) == 0;
}

void test_storage_close() {
  unlink("flash.bin");
  unlink("blackbox.bin");
  chdir("/");
  rmdir(storage_dir);
}
