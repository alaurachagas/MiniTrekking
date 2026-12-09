#include motors.h

// --- PINOS DA PONTE H ---
const uint PWM_A_PIN = 1;  // Motor Esquerda (A)
const uint DIR_A_PIN1 = 3;
const uint DIR_A_PIN2 = 2;

const uint PWM_B_PIN = 10; // Motor Direita (B)
const uint DIR_B_PIN1 = 8;
const uint DIR_B_PIN2 = 9;

static PIO pio_global;
static uint sm_dir, sm_esq;

void motores_init() 
{
    gpio_init(DIR_A_PIN1); gpio_set_dir(DIR_A_PIN1, GPIO_OUT);
    gpio_init(DIR_A_PIN2); gpio_set_dir(DIR_A_PIN2, GPIO_OUT);
    gpio_init(DIR_B_PIN1); gpio_set_dir(DIR_B_PIN1, GPIO_OUT);
    gpio_init(DIR_B_PIN2); gpio_set_dir(DIR_B_PIN2, GPIO_OUT);

    gpio_set_function(PWM_A_PIN, GPIO_FUNC_PWM);
    gpio_set_function(PWM_B_PIN, GPIO_FUNC_PWM);

    uint slice_a = pwm_gpio_to_slice_num(PWM_A_PIN);
    uint slice_b = pwm_gpio_to_slice_num(PWM_B_PIN);

    pwm_config config = pwm_get_default_config();
    pwm_config_set_wrap(&config, 255); 
    pwm_config_set_clkdiv(&config, 100.0f); 
    
    pwm_init(slice_a, &config, true);
    pwm_init(slice_b, &config, true);
    
    pwm_set_gpio_level(PWM_A_PIN, 0);
    pwm_set_gpio_level(PWM_B_PIN, 0);
}


void set_motores(int pwm_esq, int pwm_dir) 
{
    if (pwm_esq >= 0) {
        gpio_put(DIR_A_PIN1, 1);
        gpio_put(DIR_A_PIN2, 0);
    } else {
        gpio_put(DIR_A_PIN1, 0);
        gpio_put(DIR_A_PIN2, 1);
    }
    pwm_set_gpio_level(PWM_A_PIN, fabsf(pwm_esq));

    if (pwm_dir >= 0) {
        gpio_put(DIR_B_PIN1, 1);
        gpio_put(DIR_B_PIN2, 0);
    } else {
        gpio_put(DIR_B_PIN1, 0);
        gpio_put(DIR_B_PIN2, 1);
    }
    pwm_set_gpio_level(PWM_B_PIN, fabsf(pwm_dir));
}