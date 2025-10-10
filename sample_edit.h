#ifndef SAMPLE_EDIT_H
#define SAMPLE_EDIT_H

#include "pico/stdlib.h"

#define FLASH_TARGET_OFFSET (3 * 1024 * 1024) // 3 MB offset from start of flash
#define MAX_SAMPLES 3
#define SINGLE_SAMPLE_FLASH_SIZE (256 * 1024)
#define SAMPLE_FLASH_SIZE   (MAX_SAMPLES * SINGLE_SAMPLE_FLASH_SIZE) // 1 MB reserved for samples

void normalize_samples(uint16_t *buffer, size_t length);
void average_samples(uint16_t *buffer, size_t length, size_t factor);
void iir_smooth_inplace(uint16_t *buf, size_t len, float alpha);
bool save_sample_to_flash(int sample_index, uint8_t *data, size_t length);
void load_sample_from_flash(int sample_index, uint8_t *data, size_t length);

#endif // SAMPLE_EDIT_H
