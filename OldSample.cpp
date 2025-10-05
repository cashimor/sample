#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/adc.h"

// UART defines
// By default the stdout UART is `uart0`, so we will use the second one
#define UART_ID uart1
#define BAUD_RATE 115200

// Use pins 4 and 5 for UART1
// Pins can be changed, see the GPIO function select table in the datasheet for information on GPIO assignments
#define UART_TX_PIN 4
#define UART_RX_PIN 5

int main() {
    stdio_init_all(); // Initialize serial communication for output

    adc_init();
    adc_gpio_init(26); // Initialize GPIO 26 for ADC input
    adc_select_input(0); // Select ADC channel 0 (corresponding to GP26)

    while (true) {
        uint16_t raw_value = adc_read();
        const float conversion_factor = 3.3f / (1 << 12);
        float voltage = raw_value * conversion_factor;

        printf("Raw ADC value: %d, Voltage: %.2fV\n", raw_value, voltage);
        sleep_ms(500); // Wait for 500 milliseconds
    }
    return 0;
}