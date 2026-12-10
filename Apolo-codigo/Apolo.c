#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"

typedef struct {
    uint gpio;
    uint32_t min_pulse_us;
    uint32_t neutral_pulse_us;
    uint32_t max_pulse_us;
} servo_config_t;

#define SERVO_COUNT 6u
static const servo_config_t servos[SERVO_COUNT] = {
    {0, 500u, 1510u, 2500u},
    {2, 500u, 1510u, 2500u},
    {4, 500u, 1510u, 2500u},
    {6, 500u, 1510u, 2500u},
    {8, 500u, 1510u, 2500u},
    {10, 500u, 1510u, 2500u}
};

#define SERVO_FREQUENCY_HZ 50u
#define SERVO_FRAME_US (1000000u / SERVO_FREQUENCY_HZ)

#define EMG_ADC_GPIO 26u
#define EMG_ADC_INPUT 0u
#define EMG_SAMPLE_PERIOD_MS 5u
#define EMG_LOG_INTERVAL_MS 250u
#define EMG_BASELINE_SAMPLES 100u
#define EMG_REFRACTORY_MS 300u

// Umbrales iniciales en cuentas ADC (0-4095); calibrar con muestras reales
// en reposo y durante contracciones. El umbral de liberacion debe ser menor.
#define EMG_THRESHOLD 120u
#define EMG_RELEASE_THRESHOLD 60u

#if EMG_RELEASE_THRESHOLD >= EMG_THRESHOLD
#error "EMG_RELEASE_THRESHOLD must be lower than EMG_THRESHOLD"
#endif

#define EMG_ENVELOPE_DIVISOR 4u
#define EMG_BASELINE_DIVISOR 64u

static const uint32_t finger_open_angle[5] = {170u, 170u, 170u, 170u, 110u};
static const uint32_t finger_close_angle[5] = {0u, 0u, 0u, 0u, 0u};

static inline uint32_t servo_pulse_to_level(uint32_t pulse_us) {
    return pulse_us;
}

static uint32_t map_angle_to_pulse(uint32_t servo_index, uint32_t angle_deg) {
    if (angle_deg > 180u) {
        angle_deg = 180u;
    }

    uint32_t min_pulse = servos[servo_index].min_pulse_us;
    uint32_t max_pulse = servos[servo_index].max_pulse_us;
    return min_pulse + ((angle_deg * (max_pulse - min_pulse)) / 180u);
}

static void set_servo_angle(uint32_t servo_index, uint32_t angle_deg, uint32_t *pulse_us) {
    pulse_us[servo_index] = map_angle_to_pulse(servo_index, angle_deg);
    pwm_set_gpio_level(servos[servo_index].gpio, servo_pulse_to_level(pulse_us[servo_index]));
}

static void inicializar_servos(uint32_t *pulse_us) {
    for (uint i = 0; i < SERVO_COUNT; ++i) {
        pulse_us[i] = servos[i].max_pulse_us;
        pwm_set_gpio_level(servos[i].gpio, servo_pulse_to_level(pulse_us[i]));
        sleep_ms(1000);

        pulse_us[i] = servos[i].neutral_pulse_us;
        pwm_set_gpio_level(servos[i].gpio, servo_pulse_to_level(pulse_us[i]));
    }

    for (uint i = 0; i < SERVO_COUNT; ++i) {
        pulse_us[i] = servos[i].max_pulse_us;
        pwm_set_gpio_level(servos[i].gpio, servo_pulse_to_level(pulse_us[i]));
    }
    sleep_ms(1000);

    for (uint i = 0; i < SERVO_COUNT; ++i) {
        pulse_us[i] = servos[i].neutral_pulse_us;
        pwm_set_gpio_level(servos[i].gpio, servo_pulse_to_level(pulse_us[i]));
    }
}

static void open_hand(uint32_t *pulse_us) {
    for (uint i = 0; i < 5; ++i) {
        set_servo_angle(i, finger_open_angle[i], pulse_us);
    }
}

static void close_hand(uint32_t *pulse_us) {
    for (uint i = 0; i < 5; ++i) {
        set_servo_angle(i, finger_close_angle[i], pulse_us);
    }
}

static uint16_t calibrar_nivel_reposo(void) {
    uint32_t suma = 0;
    for (uint i = 0; i < EMG_BASELINE_SAMPLES; ++i) {
        suma += adc_read();
        sleep_ms(EMG_SAMPLE_PERIOD_MS);
    }
    return (uint16_t)(suma / EMG_BASELINE_SAMPLES);
}

int main(void) {
    stdio_init_all();

    uint32_t pulse_us[SERVO_COUNT];

    pwm_config config = pwm_get_default_config();
    float clock_divider = (float)clock_get_hz(clk_sys) / 1000000.0f;
    if (clock_divider < 1.0f) {
        clock_divider = 1.0f;
    }
    pwm_config_set_clkdiv(&config, clock_divider);
    pwm_config_set_wrap(&config, SERVO_FRAME_US - 1u);

    for (uint i = 0; i < SERVO_COUNT; ++i) {
        gpio_set_function(servos[i].gpio, GPIO_FUNC_PWM);
        uint slice_num = pwm_gpio_to_slice_num(servos[i].gpio);
        pwm_init(slice_num, &config, true);
        pulse_us[i] = servos[i].neutral_pulse_us;
        pwm_set_gpio_level(servos[i].gpio, servo_pulse_to_level(pulse_us[i]));
    }
    inicializar_servos(pulse_us);

    adc_init();
    adc_gpio_init(EMG_ADC_GPIO);
    adc_select_input(EMG_ADC_INPUT);

    bool mano_cerrada = false;
    open_hand(pulse_us);

    printf("Control EMG listo: GP%u/ADC%u, ADC RP2040 de 12 bits (adc_read(): 0-4095).\n",
        EMG_ADC_GPIO, EMG_ADC_INPUT);
    printf("Mantenga el musculo relajado para calibrar el nivel de reposo.\n");
    uint16_t nivel_reposo = calibrar_nivel_reposo();
    printf("Nivel de reposo calibrado: %u. Umbrales (envolvente): activar=%u, liberar=%u.\n",
        nivel_reposo, EMG_THRESHOLD, EMG_RELEASE_THRESHOLD);

    uint32_t envolvente = 0;
    uint32_t ultima_activacion_ms = 0;
    uint32_t ultimo_log_ms = 0;
    bool armado = true;

    while (true) {
        uint16_t adc_value = adc_read();
        int32_t diferencia = (int32_t)adc_value - (int32_t)nivel_reposo;
        uint32_t rectificada = (uint32_t)(diferencia < 0 ? -diferencia : diferencia);
        envolvente = ((EMG_ENVELOPE_DIVISOR - 1u) * envolvente + rectificada)
            / EMG_ENVELOPE_DIVISOR;

        if (envolvente <= EMG_RELEASE_THRESHOLD) {
            int32_t ajuste_reposo = ((int32_t)adc_value - (int32_t)nivel_reposo)
                / (int32_t)EMG_BASELINE_DIVISOR;
            if (ajuste_reposo == 0 && adc_value != nivel_reposo) {
                ajuste_reposo = adc_value > nivel_reposo ? 1 : -1;
            }
            nivel_reposo = (uint16_t)((int32_t)nivel_reposo + ajuste_reposo);
        }

        uint32_t ahora_ms = to_ms_since_boot(get_absolute_time());
        if (!armado && envolvente <= EMG_RELEASE_THRESHOLD
                && ahora_ms - ultima_activacion_ms >= EMG_REFRACTORY_MS) {
            armado = true;
        }

        if (armado && envolvente >= EMG_THRESHOLD) {
            mano_cerrada = !mano_cerrada;
            armado = false;
            ultima_activacion_ms = ahora_ms;

            if (mano_cerrada) {
                close_hand(pulse_us);
            } else {
                open_hand(pulse_us);
            }

            printf("Activacion EMG: ADC=%u, envolvente=%lu, mano=%s\n",
                adc_value, (unsigned long)envolvente, mano_cerrada ? "cerrada" : "abierta");
        }

        if (ahora_ms - ultimo_log_ms >= EMG_LOG_INTERVAL_MS) {
            printf("ADC=%u, envolvente=%lu, mano=%s\n",
                adc_value, (unsigned long)envolvente, mano_cerrada ? "cerrada" : "abierta");
            ultimo_log_ms = ahora_ms;
        }

        sleep_ms(EMG_SAMPLE_PERIOD_MS);
    }
}
