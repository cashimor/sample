#ifndef SAMPLE_EDIT_H
#define SAMPLE_EDIT_H

#include "pico/stdlib.h"

void normalize_samples(uint16_t *buffer, size_t length);
void average_samples(uint16_t *buffer, size_t length, size_t factor);
void iir_smooth_inplace(uint16_t *buf, size_t len, float alpha);

#endif // SAMPLE_EDIT_H
