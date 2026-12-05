#include "driver/fmc.h"

#include <stdio.h>
#include <string.h>

#include "core/project.h"

#define FILENAME "flash.bin"

void fmc_lock() {
}

void fmc_unlock() {
}

void fmc_erase() {
  remove(FILENAME);
}

static FILE *open_file() {
  FILE *file = fopen(FILENAME, "rb+");
  if (file == NULL) {
    file = fopen(FILENAME, "wb+");
  }
  return file;
}

flash_word_t fmc_read(uint32_t addr) {
  flash_word_t value = ~static_cast<flash_word_t>(0);
  FILE *file = open_file();
  if (file == NULL) {
    return value;
  }
  fseek(file, addr, SEEK_SET);
  fread(&value, sizeof(flash_word_t), 1, file);
  fclose(file);
  return value;
}

void fmc_read_buf(uint32_t addr, uint8_t *data, uint32_t size) {
  FILE *file = open_file();
  if (file == NULL) {
    return;
  }
  fseek(file, addr, SEEK_SET);
  fread(data, 1, size, file);
  fclose(file);
}

void fmc_write_buf(uint32_t addr, uint8_t *data, uint32_t size) {
  FILE *file = open_file();
  if (file == NULL) {
    return;
  }
  fseek(file, addr, SEEK_SET);
  fwrite(data, 1, size, file);
  fclose(file);
}