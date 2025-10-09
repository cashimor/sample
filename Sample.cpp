#include <math.h> // Required for powf()

#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/pwm.h"
#include "hardware/irq.h"
#include "hardware/timer.h"

#include "sample_edit.h"

extern "C" {
    extern const uint8_t __flash_binary_end;  // Provided by the linker
}

#define BUTTON_PIN 16
#define MIC_PIN 26       // GP26 -> ADC0
#define PWM_PIN 15
#define LED_PIN 25
#define SMPS_MODE_PIN 23 // Pin to force SMPS into PWM mode (reduces ADC noise)

#define DATA_PIN  17  // DS
#define LATCH_PIN 18  // ST_CP
#define CLOCK_PIN 19  // SH_CP

#define RECORD_SAMPLE_RATE 44100
#define PLAYBACK_SAMPLE_RATE 44100

#define RECORD_SECONDS 2
#define NUM_SAMPLES (RECORD_SAMPLE_RATE * RECORD_SECONDS)

static uint16_t sample_buffer[MAX_SAMPLES][NUM_SAMPLES];
volatile int current_sample_index = 0;
volatile bool recording = false;
volatile bool playing = false;
volatile bool button_pressed = false;
volatile bool next_note = false;

int dma_chan_adc;
int dma_chan_pwm;

repeating_timer_t timer;

// --- Button interrupt handler ---
void button_irq(uint gpio, uint32_t events) {
    button_pressed = true;
    gpio_set_irq_enabled(BUTTON_PIN, GPIO_IRQ_EDGE_FALL, false);
}

// --- ADC DMA setup ---
void start_adc_dma() {
    adc_gpio_init(MIC_PIN);
    adc_init();
    adc_select_input(0); // ADC0 is GP26

    // Configure DMA channel to transfer from ADC FIFO to buffer
    dma_chan_adc = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(dma_chan_adc);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, DREQ_ADC);
    dma_channel_configure(dma_chan_adc, &c, sample_buffer, &adc_hw->fifo, NUM_SAMPLES, false);

    // Configure ADC
    adc_fifo_setup(true, true, 1, false, false);
    adc_set_clkdiv((48000000 / RECORD_SAMPLE_RATE) - 1); // 48 MHz / SAMPLE_RATE
}

// --- PWM setup ---
uint pwm_slice;

void pwm_setup() {
    gpio_set_function(PWM_PIN, GPIO_FUNC_PWM);
    pwm_slice = pwm_gpio_to_slice_num(PWM_PIN);

    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv(&config, 1.0f); // full speed
    pwm_init(pwm_slice, &config, true);

    pwm_set_wrap(pwm_slice, 255); // 8-bit resolution
}

void shiftreg_init(void) {
    gpio_init(DATA_PIN);
    gpio_init(LATCH_PIN);
    gpio_init(CLOCK_PIN);

    gpio_set_dir(DATA_PIN, GPIO_OUT);
    gpio_set_dir(LATCH_PIN, GPIO_OUT);
    gpio_set_dir(CLOCK_PIN, GPIO_OUT);

    gpio_put(DATA_PIN, 0);
    gpio_put(LATCH_PIN, 0);
    gpio_put(CLOCK_PIN, 0);
}

// Send one byte to the 74HC595
void shiftreg_send(uint8_t data) {
    gpio_put(LATCH_PIN, 0);
    for (int i = 7; i >= 0; i--) {
        gpio_put(CLOCK_PIN, 0);
        gpio_put(DATA_PIN, (data >> i) & 1);
        sleep_us(1); // Short delay for setup time
        gpio_put(CLOCK_PIN, 1);
        sleep_us(1); // Short delay for setup time
    }
    gpio_put(LATCH_PIN, 1);
    sleep_us(1);
    gpio_put(LATCH_PIN, 0);
}

// --- Playback using timer callback ---
volatile size_t play_index = 0;

bool melody_timer_callback(repeating_timer_t *rt) {
  next_note = true;
  return true;
}

bool playback_timer_callback(repeating_timer_t *rt) {
    if (playing) {
        uint16_t sample = sample_buffer[current_sample_index][play_index++];
        pwm_set_gpio_level(PWM_PIN, sample >> 4); // scale 12-bit to 8-bit
        if (play_index >= NUM_SAMPLES) {
            playing = false;
            return false; // stop repeating
        }
    }
    return true; // keep repeating
}

void stop_playback() {
    if (playing) {
        cancel_repeating_timer(&timer);
        playing = false;
    }
}

// --- Record function ---
void record_audio(int sample_index) {
    stop_playback();
    recording = true;
    adc_fifo_drain();
    dma_channel_set_write_addr(dma_chan_adc, sample_buffer[sample_index], true);
    adc_run(true);
    dma_channel_wait_for_finish_blocking(dma_chan_adc);
    adc_run(false);
    recording = false;
}

// Wait until button is released, then wait a bit longer
void wait_for_button_release(uint gpio, uint32_t debounce_ms, uint32_t settle_ms) {
    // First: wait until button goes high again (released)
    while (gpio_get(gpio) == 0) {
        sleep_ms(1);
    }

    // Debounce: give some time for switch contacts to settle
    sleep_ms(debounce_ms);

    // Extra settle time for mechanical noise / finger noise
    sleep_ms(settle_ms);
}

void playback(int sample_index, int note) {
    if (note < -12) note = -12;
    if (note > 12) note = 12;
    if (playing) {
        cancel_repeating_timer(&timer);
    }
    current_sample_index = sample_index;
    float frequency_factor = powf(2.0f, (float)note / 12.0f);
    float new_sample_rate = (float)PLAYBACK_SAMPLE_RATE * frequency_factor;
    int64_t delay_us = -(int64_t)(1000000.0f / new_sample_rate);
    play_index = 0;
    playing = add_repeating_timer_us(delay_us, playback_timer_callback, nullptr, &timer);
}

// Wait until ambient noise rises above threshold before starting recording
void wait_for_sound_trigger(uint adc_input, uint16_t threshold, uint32_t timeout_ms) {
    adc_select_input(adc_input);
    uint32_t start = to_ms_since_boot(get_absolute_time());

    // Take an initial baseline
    const int baseline_samples = 64;
    uint32_t baseline_sum = 0;
    for (int i = 0; i < baseline_samples; i++) {
        baseline_sum += adc_read();
        sleep_us(100);
    }
    uint16_t baseline = baseline_sum / baseline_samples;

    while (true) {
        uint16_t val = adc_read();
        uint16_t diff = (val > baseline) ? val - baseline : baseline - val;

        if (diff > threshold) {
            // Sound detected
            break;
        }

        // Optionally slowly adapt baseline (so it tracks ambient changes)
        baseline = (baseline * 15 + val) / 16;

        if (to_ms_since_boot(get_absolute_time()) - start > timeout_ms) {
            // Timeout: give up waiting
            break;
        }
        sleep_us(100);
    }
}

// --- Main ---
int main() {
    repeating_timer_t melody_timer;
    int current_note = 0;
    const int8_t melody[] = { 0, 2, 4, 0, 0, 2, 4, 0, 4, 5, 7, 127, 4, 5, 7, 127, 7, 9, 7, 5, 4, 0, 127, 7, 9, 7, 5, 4, 0, 127, 0, -5, 0, 127, 0, -5, 0, 127 };

    stdio_init_all();

    gpio_init(BUTTON_PIN);
    gpio_set_dir(BUTTON_PIN, GPIO_IN);
    gpio_pull_up(BUTTON_PIN);
    gpio_set_irq_enabled_with_callback(BUTTON_PIN, GPIO_IRQ_EDGE_FALL, true, &button_irq);
    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);
    start_adc_dma();
    pwm_setup();
    shiftreg_init();
    shiftreg_send(0);

    // 1. Initialize the GPIO pin
    gpio_init(SMPS_MODE_PIN);   
    // 2. Set the GPIO pin to output mode
    gpio_set_dir(SMPS_MODE_PIN, GPIO_OUT);
     // 3. Drive the pin HIGH to force SMPS into PWM mode
     // This is the step that reduces the ADC ripple noise.
     gpio_put(SMPS_MODE_PIN, 1);

    add_repeating_timer_us(
        500000, 
        melody_timer_callback, 
        nullptr, 
        &melody_timer
    );

    for (int i = 0; i < MAX_SAMPLES; i++) {
        load_sample_from_flash(i, (uint8_t*)sample_buffer[i], sizeof(sample_buffer[i]));
    }

    while (true) {
        if (button_pressed) {
            button_pressed = false;
      
            wait_for_button_release(BUTTON_PIN, 20, 100); // 20 ms debounce + 100 ms settle
            current_sample_index = (current_sample_index + 1) % MAX_SAMPLES;
            // Wait for sound to start (threshold ~20–50 counts works well)
            gpio_put(LED_PIN, 1);  // LED on
            wait_for_sound_trigger(0, 120, 3000); // 3 s timeout
            gpio_put(LED_PIN, 0);  // LED off
            record_audio(current_sample_index);
            //iir_smooth_inplace(sample_buffer[current_sample_index], NUM_SAMPLES, 0.06f);
            normalize_samples(sample_buffer[current_sample_index], NUM_SAMPLES);
            //average_samples(sample_buffer[current_sample_index], NUM_SAMPLES, RECORD_SAMPLE_RATE / PLAYBACK_SAMPLE_RATE);
            // After recording, start playback
            save_sample_to_flash(current_sample_index, (uint8_t*)sample_buffer[current_sample_index], sizeof(sample_buffer[current_sample_index]));

            // Clear any pending interrupts and re-enable for next press
            gpio_clear_irq(BUTTON_PIN, GPIO_IRQ_EDGE_FALL);
            gpio_set_irq_enabled(BUTTON_PIN, GPIO_IRQ_EDGE_FALL, true);
        }
        if (next_note) {
            shiftreg_send(current_note);
            next_note = false;
            if (melody[current_note] != 127) playback(current_sample_index, melody[current_note]);
            current_note = (current_note + 1) % (sizeof(melody) / sizeof(melody[0]));
        }
        sleep_ms(10);
    }
}
