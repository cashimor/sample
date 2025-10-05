#include <math.h> // Required for powf()

#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/pwm.h"
#include "hardware/irq.h"
#include "hardware/timer.h"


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

static uint16_t sample_buffer[NUM_SAMPLES];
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

    dma_channel_configure(
        dma_chan_adc,
        &c,
        sample_buffer,   // destination
        &adc_hw->fifo,   // source
        NUM_SAMPLES,     // number of transfers
        false
    );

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
    // Prepare to shift
    gpio_put(LATCH_PIN, 0);

    // Shift 8 bits, MSB first
    for (int i = 7; i >= 0; i--) {
        gpio_put(CLOCK_PIN, 0);
        gpio_put(DATA_PIN, (data >> i) & 1);
        sleep_us(1); // Short delay for setup time
        gpio_put(CLOCK_PIN, 1);
        sleep_us(1); // Short delay for setup time

    }

    // Latch to outputs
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
        uint16_t sample = sample_buffer[play_index++];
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
void record_audio() {
    stop_playback();
    recording = true;

    // Clear buffer and FIFO
    adc_fifo_drain();

    // Start DMA
    dma_channel_set_write_addr(dma_chan_adc, sample_buffer, true);

    // Start ADC
    adc_run(true);

    // Wait until DMA complete
    dma_channel_wait_for_finish_blocking(dma_chan_adc);

    // Stop ADC
    adc_run(false);

    recording = false;
}

void empty_samples(uint16_t *buffer, size_t length) {
    for (size_t i = 0; i < length; i++) {
        buffer[i] = 2048; // Midpoint for 12-bit audio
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

void playback(int note) {
    // 1. Input Safety Check (optional but recommended)
    if (note < -12) note = -12;
    if (note > 12) note = 12;

    // 2. Safely Cancel the Existing Timer
    if (playing) {
        cancel_repeating_timer(&timer);
    }

    // 3. Calculate the New Timer Delay
    
    // Calculate the frequency factor using the well-tempered scale formula: 2^(note/12)
    float frequency_factor = powf(2.0f, (float)note / 12.0f);
    
    // Calculate the new effective sample rate
    float new_sample_rate = (float)PLAYBACK_SAMPLE_RATE * frequency_factor;
    
    // Calculate the delay in microseconds (1,000,000 / rate)
    // The SDK requires a negative value for the delay when using the default alarm pool.
    int64_t delay_us = -(int64_t)(1000000.0f / new_sample_rate);
    
    // 4. Reset State Variables
    play_index = 0;
    
    // 5. Start the New Timer
    playing = add_repeating_timer_us(
        delay_us, 
        playback_timer_callback, 
        nullptr, 
        &timer
    );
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

void iir_smooth_inplace(uint16_t *buf, size_t len, float alpha) {
    if (len == 0) return;
    float state = (float)buf[0];
    for (size_t i = 0; i < len; ++i) {
        state = state + alpha * ((float)buf[i] - state);
        buf[i] = (uint16_t)state;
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

    while (true) {
        if (button_pressed) {
            button_pressed = false;
      
            wait_for_button_release(BUTTON_PIN, 20, 100); // 20 ms debounce + 100 ms settle
            // Wait for sound to start (threshold ~20–50 counts works well)
            gpio_put(LED_PIN, 1);  // LED on
            wait_for_sound_trigger(0, 120, 3000); // 3 s timeout
            gpio_put(LED_PIN, 0);  // LED off
            record_audio();
            iir_smooth_inplace(sample_buffer, NUM_SAMPLES, 0.06f);
            normalize_samples(sample_buffer, NUM_SAMPLES);
            //average_samples(sample_buffer, NUM_SAMPLES, RECORD_SAMPLE_RATE / PLAYBACK_SAMPLE_RATE);
            // After recording, start playback
        }
        if (next_note) {
            shiftreg_send(current_note);
            next_note = false;
            if (melody[current_note] != 127) playback(melody[current_note]);
            current_note = (current_note + 1) % (sizeof(melody) / sizeof(melody[0]));
        }
        sleep_ms(10);
    }
}
