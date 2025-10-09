#include <string.h> // Required for memcpy()

#include "pico/stdlib.h"
#include "hardware/flash.h"
#include "hardware/sync.h"

#include "sample_edit.h"

void iir_smooth_inplace(uint16_t *buf, size_t len, float alpha) {
    if (len == 0) return;
    float state = (float)buf[0];
    for (size_t i = 0; i < len; ++i) {
        state = state + alpha * ((float)buf[i] - state);
        buf[i] = (uint16_t)state;
    }
}

void normalize_samples(uint16_t *buffer, size_t length) {
    uint16_t min_val = 0xFFFF;
    uint16_t max_val = 0;

    // Find min and max
    for (size_t i = 0; i < length; i++) {
        if (buffer[i] < min_val) min_val = buffer[i];
        if (buffer[i] > max_val) max_val = buffer[i];
    }

    if (max_val == min_val) {
        // Avoid divide by zero -> silence
        for (size_t i = 0; i < length; i++) buffer[i] = 2048;
        return;
    }

    // Normalize to 0..4095
    float scale = 4095.0f / (float)(max_val - min_val);

    for (size_t i = 0; i < length; i++) {
        uint16_t shifted = buffer[i] - min_val;
        uint16_t scaled  = (uint16_t)(shifted * scale);
        buffer[i] = scaled;
    }
}

void average_samples(uint16_t *buffer, size_t length, size_t factor) {
    if (factor <= 1) return; // No averaging needed

    size_t new_length = length / factor;
    for (size_t i = 0; i < new_length; i++) {
        uint32_t sum = 0;
        for (size_t j = 0; j < factor; j++) {
            sum += buffer[i * factor + j];
        }
        buffer[i] = sum / factor;
    }

    // Fill the rest with silence
    for (size_t i = new_length; i < length; i++) {
        buffer[i] = 2048; // Midpoint for 12-bit audio
    }
}

bool save_sample_to_flash(int sample_index, uint8_t *data, size_t length) {
    if (length > SINGLE_SAMPLE_FLASH_SIZE) {
        return false;
    }

    uint32_t ints = save_and_disable_interrupts();  // disable interrupts during flash ops
    uint32_t offset = FLASH_TARGET_OFFSET + (sample_index * SINGLE_SAMPLE_FLASH_SIZE);

    // Erase first (must erase before writing)
    flash_range_erase(offset, SINGLE_SAMPLE_FLASH_SIZE);

    // Write the data
    flash_range_program(offset, data, length);

    restore_interrupts(ints);
    return true;
}

const uint8_t* get_sample_flash_ptr(int sample_index) {
    return (const uint8_t*)(XIP_BASE + FLASH_TARGET_OFFSET + (sample_index * SINGLE_SAMPLE_FLASH_SIZE));
}

void load_sample_from_flash(int sample_index, uint8_t *dest, size_t length) {
    const uint8_t *src = get_sample_flash_ptr(sample_index);
    memcpy(dest, src, length);
}
