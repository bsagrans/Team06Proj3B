/*****************************************************************
* TEAM 06: B. SAGRANS and E. ARMSTEAD
* CPEG222 Project3B, 10/22/25
* NucleoF446RE CMSIS Ultrasonic Radar with Servo Sweep, 
7-Segment Display, and Unit Toggle/Reset Button Control
****************************************************************/

#include "stm32f4xx.h"
#include "SSD_Array.h"

//Pin mapping....
#define TRIG_PORT GPIOA
#define TRIG_PIN  4
#define ECHO_PORT GPIOB
#define ECHO_PIN  0
#define USERBTN_PORT GPIOC
#define USERBTN_PIN 13
#define SERVO_CENTER 1510   // PWM for true 0°
#define SERVO_RANGE   490   // max ± from center
#define SERVO_PIN 6
#define SERVO_FREQ 16000000UL


//Global variables....
volatile uint32_t echo_rise_us = 0;
volatile uint32_t echo_fall_us = 0;
volatile uint32_t echo_width_us = 0;
volatile uint8_t  echo_new = 0;

volatile uint8_t  show_inches = 0;
volatile uint16_t display_value = 0;
volatile uint8_t  display_dp = 2;
volatile uint8_t  ssd_digit = 0;
volatile uint32_t last_usart_print = 0;
volatile int current_angle = 0;

//USART helper functions.. (replacing separate USART.c)
static void usart2_write_char(char c) {
    while (!(USART2->SR & USART_SR_TXE)); //wait until transmit data register is empty so USART2 can send a new character
    USART2->DR = (uint16_t)c; //write the character `c` to the data register to transmit it
}

static void usart2_write_str(const char *s) {
    while (*s) usart2_write_char(*s++); // Loop through each character of the string `s` until null terminator
                                        // Send each character using usart2_write_char()
}

static void usart2_write_uint(uint32_t v) {
    char buf[12]; int i = 11; buf[i] = '\0'; //Prepare a buffer to hold the ASCII digits of the number (max 10 digits + '\0')

    if (v == 0) { usart2_write_char('0'); return; } //if the number is 0, just send '0' and return

    while (v && i) { buf[--i] = '0' + (v % 10); v /= 10; } //convert number `v` into ASCII digits in reverse order
                                                           //start filling the buffer from the end, taking modulo 10 each time

    usart2_write_str(&buf[i]); //send the resulting string representation of the number
}


//Timers....
static void TIM5_init_us_counter(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM5EN; //Enable the clock for TIM5 peripheral.
    TIM5->CR1 = 0; //Reset the control register to default (stop the timer, disable features)

    uint32_t tim_clk_hz = SystemCoreClock; // Store the system clock frequency (e.g., 16 MHz or 168 MHz) in tim_clk_hz
    
    TIM5->PSC = (tim_clk_hz / 1000000UL) - 1; // 1 µs ticks, set prescaler so that the timer increments every 1 microsecond

    TIM5->ARR = 0xFFFFFFFF; //Set the auto-reload register to the maximum 32-bit value, timer counts to 0xFFFFFFFF before rolling over

    TIM5->CR1 |= TIM_CR1_CEN; //Enable the timer (start counting)
}

static void delay_us(uint32_t us) {
    uint32_t start = TIM5->CNT; //Record the current timer count as the start time.

    while ((uint32_t)(TIM5->CNT - start) < us) { __NOP(); } //Wait in loop until the ˝desired number of microseconds has elapsed.
                                                            // __NOP() to prevent the compiler from optimizing the empty loop
}


//Init functions...
static void GPIO_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN |
                    RCC_AHB1ENR_GPIOBEN | // Enable the clock for GPIO ports A, B, and C
                    RCC_AHB1ENR_GPIOCEN;
    //TRIG output (PA4)
    TRIG_PORT->MODER &= ~(3U << (TRIG_PIN * 2));
    TRIG_PORT->MODER |=  (1U << (TRIG_PIN * 2)); // Set PA4 as general-purpose output (01b)
    //ECHO input (PB0)
    ECHO_PORT->MODER &= ~(3U << (ECHO_PIN * 2));
    //Set PB0 as input (00b)
    ECHO_PORT->PUPDR &= ~(3U << (ECHO_PIN * 2));
    ECHO_PORT->PUPDR |=  (1U << (ECHO_PIN * 2)); // pull-up
    //Enable pull-up resistor for PB0

    //Button input (PC13)
    USERBTN_PORT->MODER &= ~(3U << (USERBTN_PIN * 2));
    //Set PC13 as input
    USERBTN_PORT->PUPDR &= ~(3U << (USERBTN_PIN * 2));
    USERBTN_PORT->PUPDR |=  (2U << (USERBTN_PIN * 2)); // pull-down
    //Enable pull-down resistor for PC13.
}

static void EXTI_init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN; //Enable system configuration controller for EXTI

    // PB0 -> EXTI0
    SYSCFG->EXTICR[0] &= ~SYSCFG_EXTICR1_EXTI0;
    SYSCFG->EXTICR[0] |=  SYSCFG_EXTICR1_EXTI0_PB; // Map EXTI0 line to PB0

    EXTI->RTSR |= EXTI_RTSR_TR0;
    EXTI->FTSR |= EXTI_FTSR_TR0; // Enable both rising and falling edge triggers for EXTI0

    EXTI->IMR  |= EXTI_IMR_IM0; // Unmask EXTI0 interrupt

    NVIC_SetPriority(EXTI0_IRQn, 1);
    NVIC_EnableIRQ(EXTI0_IRQn); // Set priority and enable EXTI0 interrupt in NVIC

    // PC13 -> EXTI13
    SYSCFG->EXTICR[3] &= ~SYSCFG_EXTICR4_EXTI13;
    SYSCFG->EXTICR[3] |=  SYSCFG_EXTICR4_EXTI13_PC; //Map EXTI13 line to PC13

    EXTI->RTSR |= EXTI_RTSR_TR13;  //Enable rising edge trigger (button press) for EXTI13

    EXTI->IMR  |= EXTI_IMR_IM13; //Unmask EXTI13 interrupt

    NVIC_SetPriority(EXTI15_10_IRQn, 2);
    NVIC_EnableIRQ(EXTI15_10_IRQn); //Set priority and enable EXTI15_10 interrupt - EXTI10-15 lines
}

static void USART2_init_115200(void) {
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN; //Enable USART2 peripheral clock

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; //Ensure GPIOA clock is enabled for TX/RX pins

    GPIOA->MODER &= ~((3U<<(2*2)) | (3U<<(3*2)));
    GPIOA->MODER |=  ((2U<<(2*2)) | (2U<<(3*2))); //Set PA2 (TX) and PA3 (RX) to alternate function mode (10b)

    GPIOA->AFR[0] &= ~((0xFU<<(2*4)) | (0xFU<<(3*4)));
    GPIOA->AFR[0] |=  ((7U<<(2*4)) | (7U<<(3*4))); // Select AF7 for USART2 on PA2/PA3

    USART2->CR1 = 0; // Reset USART2 control register

    uint32_t pclk = SystemCoreClock / 2;
    USART2->BRR = (pclk + 57600) / 115200; //Set baud rate to 115200 
    USART2->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE; //Enable transmitter, receiver, and USART2 peripheral
}


//Servo PWM functions (PC6, TIM3_CH1)....
void PWM_Output_PC6_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; // Enable the clock for GPIOC (needed for PC6 pin)
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN; // Enable TIM3 peripheral clock for PWM generation

    // AF2 = TIM3_CH1
    GPIOC->MODER &= ~(3U << (SERVO_PIN * 2));
    GPIOC->MODER |=  (2U << (SERVO_PIN * 2)); // Set PC6 to alternate function mode (10b)

    GPIOC->AFR[0] &= ~(0xF << (SERVO_PIN * 4));
    GPIOC->AFR[0] |=  (0x2 << (SERVO_PIN * 4)); // Select AF2 (TIM3_CH1) for PC6

    TIM3->PSC = (SERVO_FREQ / 1000000UL) - 1; // Prescaler to convert system clock to 1 MHz timer clock (1 µs per tick)

    TIM3->ARR = 20000 - 1; // 20 ms period
    // Set auto-reload for 20 ms period (50 Hz, standard servo PWM)

    TIM3->CCR1 = 1500; // center for sonar
    //Initialize duty cycle to 1.5 ms (center position)

    TIM3->CCMR1 &= ~TIM_CCMR1_OC1M;
    TIM3->CCMR1 |= (6 << TIM_CCMR1_OC1M_Pos); // Configure output compare 1 in PWM mode 1

    TIM3->CCMR1 |= TIM_CCMR1_OC1PE; // Enable preload for CCR1 (update occurs on next ARR reload)
    TIM3->CCER  |= TIM_CCER_CC1E; // Enable output for channel 1
    TIM3->CR1   |= TIM_CR1_ARPE; // Enable auto-reload preload (ARR updates buffered)

    TIM3->EGR    = TIM_EGR_UG; // Generate an update event to load registers immediately

    TIM3->CR1   |= TIM_CR1_CEN; // Start TIM3
}

void servo_angle_set(int angle) {
    // Clamp angle to ±45°
    if (angle > 45) angle = 45;
    if (angle < -45) angle = -45;

    // Compute PWM pulse based on center and range
    uint32_t pulse = SERVO_CENTER + ((angle * SERVO_RANGE) / 45);

    TIM3->CCR1 = pulse; //Update duty cycle for desired angle
}



//Servo Calibration Routine... (added this because of centering issues)
void servo_calibration(void) {
    usart2_write_str("\r\nStarting Servo Calibration...\r\n");

    // Sweep from -45 to +45 in 5° increments
    for (int angle = -45; angle <= 45; angle += 5) {
        // Integer math to compute PWM pulse
        uint32_t pulse = 1500 + ((angle * 500) / 45);
        TIM3->CCR1 = pulse;

        // Print angle and pulse for observation
        usart2_write_str("Angle: ");
        usart2_write_uint(angle);
        usart2_write_str(" deg\tPulse: ");
        usart2_write_uint(pulse);
        usart2_write_str(" us\r\n");

        delay_us(500000); // 0.5 s delay to allow servo to move
    }

    // Sweep back from +45 to -45
    for (int angle = 45; angle >= -45; angle -= 5) {
        uint32_t pulse = 1500 + ((angle * 500) / 45);
        TIM3->CCR1 = pulse;

        usart2_write_str("Angle: ");
        usart2_write_uint(angle);
        usart2_write_str(" deg\tPulse: ");
        usart2_write_uint(pulse);
        usart2_write_str(" us\r\n");

        delay_us(500000);
    }

    usart2_write_str("Servo Calibration Complete.\r\n");
}

//pulse trigger
void trigger_hcsr04(void) {
    TRIG_PORT->ODR |= (1U << TRIG_PIN); // Set TRIG pin high to start the ultrasonic pulse - 10 µs pulse
    delay_us(10);  // Keep it high for 10 microseconds - minimum pulse width required by HC-SR04
    TRIG_PORT->ODR &= ~(1U << TRIG_PIN); // Set TRIG pin low to end the pulse
}


//Distance scaling...
static void update_display_from_echo(void) {
    uint32_t hundredths = 0;
    if (show_inches)
        hundredths = (uint32_t)(echo_width_us * 0.0675f); // (inches * 100)
    else
        hundredths = (uint32_t)(echo_width_us * 0.1715f); // (cm * 100)
    if (hundredths > 9999U) hundredths = 9999U;
    display_value = (uint16_t)hundredths;
    display_dp = 2;
}


//Interrupts..
void EXTI0_IRQHandler(void) {
    if (EXTI->PR & EXTI_PR_PR0) // Check if an interrupt is pending on EXTI line 0 (PB0, echo pin)
    {
        if (ECHO_PORT->IDR & (1U << ECHO_PIN))
            echo_rise_us = TIM5->CNT; // If pin is high, record the timer value as the rising edge
        else {
            echo_fall_us = TIM5->CNT; // If pin is low, record the timer value as the falling edge
            echo_width_us = (uint32_t)(echo_fall_us - echo_rise_us); // Compute pulse width in microseconds
            echo_new = 1; //Set flag to indicate a new measurement is ready
        }
        EXTI->PR = EXTI_PR_PR0; // Clear pending interrupt flag for EXTI0
    }
}


//Interrupt handler for external interrupts (lines 10 to 15) -> PC13 in here
void EXTI15_10_IRQHandler(void) {
    if (EXTI->PR & EXTI_PR_PR13) { //Check if interrupt was triggered by EXTI line 13 - user button  

        static uint32_t last = 0;  //Static variable to store last time the button was pressed

        uint32_t now = TIM5->CNT;//Read current value of TIM5 microsecond counter to measure time elapsed

        if ((now - last) > 200000) {  //debounce -> toggle if more than 200,000 µs/0.2 s has passed since 
            
            show_inches ^= 1; //toggle display unit between inches and cm
            
            update_display_from_echo(); //refresh the SSD right after toggle, update SSD immediately with the new unit
        }
        last = now; // update 'last' to the current time for next debounce check.
        EXTI->PR = EXTI_PR_PR13; //clear the pending interrupt flag for EXTI line 13 (allow next interrupts)
    }
}


void SysTick_Handler(void) { //Interrupt handler called by SysTick timer (every 1ms)
    
    SSD_update(ssd_digit, (int)display_value, display_dp); //Update one ssd_digit with the current display value
                                                           //and the position of the decimal point (display_dp)

    ssd_digit = (ssd_digit + 1) & 0x3;   // Move to the next digit for the next refresh, '& 0x3' for index wrap around 0–3 
}



//Main function
int main(void) {
    GPIO_init();
    TIM5_init_us_counter();
    USART2_init_115200();
    EXTI_init();
    SSD_init();
    PWM_Output_PC6_Init();

    // SysTick init for 1 ms tick
    SysTick_Config(SystemCoreClock / 1000);


    usart2_write_str("\r\nCPEG222 Project 3B – HC-SR04 Radar Sweep\r\n");

    while (1) {
        // Sweep forward
        for (int angle = -45; angle <= 45; angle += 5) {
            servo_angle_set(angle);
            current_angle = angle;
            delay_us(8000000); // let servo move
            echo_new = 0;
            trigger_hcsr04();
            uint32_t start = TIM5->CNT;
            while (!echo_new && (TIM5->CNT - start) < 50000);
            if (echo_new) {
                echo_new = 0;
                update_display_from_echo();
                uint16_t val = display_value;
                usart2_write_str("Angle ");
                if (angle < 0) {
                    usart2_write_char('-');
                    usart2_write_uint((uint32_t)(-angle));
                } else {
                    usart2_write_uint((uint32_t)angle);
                }
                usart2_write_str(" deg\tEcho ");
                usart2_write_uint(echo_width_us);
                usart2_write_str(" us\tRange ");
                usart2_write_uint(val / 100);
                usart2_write_char('.');
                uint16_t frac = val % 100;
                if (frac < 10) usart2_write_char('0');
                usart2_write_uint(frac);
                usart2_write_str(show_inches ? " in\r\n" : " cm\r\n");
            }
        }
        // Sweep backward
        for (int angle = 45; angle >= -45; angle -= 5) {
            current_angle = angle;
            servo_angle_set(angle);
            delay_us(8000000);
            echo_new = 0;
            trigger_hcsr04();
            uint32_t start = TIM5->CNT;
            while (!echo_new && (TIM5->CNT - start) < 50000);
            if (echo_new) {
                echo_new = 0;
                update_display_from_echo();
                uint16_t val = display_value;
                usart2_write_str("Angle ");
                if (angle < 0) {
                    usart2_write_char('-');
                    usart2_write_uint((uint32_t)(-angle));
                } else {
                    usart2_write_uint((uint32_t)angle);
                }
                usart2_write_str(" deg\tEcho ");
                usart2_write_uint(echo_width_us);
                usart2_write_str(" us\tRange ");
                usart2_write_uint(val / 100);
                usart2_write_char('.');
                uint16_t frac = val % 100;
                if (frac < 10) usart2_write_char('0');
                usart2_write_uint(frac);
                usart2_write_str(show_inches ? " in\r\n" : " cm\r\n");
            }
        }
    }
}