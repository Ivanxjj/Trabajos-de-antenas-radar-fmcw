#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "pico/stdio_usb.h" // <--- NECESARIA PARA LA CONFIGURACION USB

// --- CONFIGURACIÓN ---
#define SAMPLE_RATE 25000       
#define SAMPLES 256             
#define ADC_PIN 26
#define ADC_NUM 0
#define SYNC_PIN 14
#define LED_PIN 25

uint16_t bufferUp[SAMPLES];
uint16_t bufferDown[SAMPLES];

volatile int sample_index = 0;
volatile bool buffer_full = false; 
volatile int current_state = 0; 

// Marcador de sincronización
const uint16_t SYNC_MARKER = 0xFFFF;

bool sampling_callback(struct repeating_timer *t) {
    if (current_state == 1) {
        if (sample_index < SAMPLES) bufferUp[sample_index++] = adc_read();
        else current_state = 0;
    } 
    else if (current_state == 2) {
        if (sample_index < SAMPLES) bufferDown[sample_index++] = adc_read();
        else {
            current_state = 0;
            buffer_full = true;
        }
    }
    return true;
}

void gpio_callback(uint gpio, uint32_t events) {
    if (buffer_full) return; 
    if (events & GPIO_IRQ_EDGE_FALL) {
        sample_index = 0;
        current_state = 1; 
    } 
    else if (events & GPIO_IRQ_EDGE_RISE) {
        sample_index = 0;
        current_state = 2; 
    }
}

int main() {
    stdio_init_all();

    // --- ¡¡ESTA ES LA LÍNEA MÁGICA!! ---
    // Evita que el valor 10 se convierta en 13,10 y rompa los datos
    stdio_set_translate_crlf(&stdio_usb, false); 
    
    adc_init();
    adc_gpio_init(ADC_PIN);
    adc_select_input(ADC_NUM);

    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);

    gpio_init(SYNC_PIN);
    gpio_set_dir(SYNC_PIN, GPIO_IN);
    gpio_pull_up(SYNC_PIN);
    
    gpio_set_irq_enabled_with_callback(SYNC_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, &gpio_callback);

    struct repeating_timer timer;
    add_repeating_timer_us(-(1000000 / SAMPLE_RATE), sampling_callback, NULL, &timer);

    while (!stdio_usb_connected()) { sleep_ms(100); }
    sleep_ms(1000);

    while (true) {
        if (buffer_full) {
            gpio_put(LED_PIN, 1);

            // 1. Enviar Encabezado
            for(int i=0; i<4; i++) fwrite(&SYNC_MARKER, sizeof(uint16_t), 1, stdout);

            // 2. Enviar Datos
            fwrite(bufferUp, sizeof(uint16_t), SAMPLES, stdout);
            fwrite(bufferDown, sizeof(uint16_t), SAMPLES, stdout);
            
            fflush(stdout);
            
            buffer_full = false;
            gpio_put(LED_PIN, 0); 
        }
        tight_loop_contents();
    }
    return 0;
}