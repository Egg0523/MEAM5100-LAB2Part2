/* Name: IR Frequency Detection System
 * Author: Qihan Shan 
 * 
 * Detects IR signals at 25Hz and 662Hz frequencies and indicates with LEDs.
 * Uses Timer3 input capture for frequency measurement.
 * 
 * Pin Assignments:
 * - PC7: Phototransistor input (ICP3)
 * - PB5: Red LED (25Hz detection)
 * - PB6: Green LED (662Hz detection)
 */

#include "MEAM_general.h"

// Pin mode definitions
#define INPUT         1
#define INPUT_PULLUP  2
#define OUTPUT        3

// Pin assignments
#define PHOTO_INPUT_PIN  7  // PC7 - Phototransistor input (ICP3)
#define RED_LED_PIN      5  // PB5 - Red LED (22Hz detection)
#define GREEN_LED_PIN    6  // PB6 - Green LED (770Hz detection)

// Frequency definitions and detection ranges
#define TARGET_FREQ_22HZ     22
#define TARGET_FREQ_770HZ    770

// Timer3 settings for input capture (16MHz system clock)
#define TIMER3_PRESCALER     64  // 16MHz / 64 = 250kHz timer frequency
#define TIMER3_TICKS_PER_MS  250 // 250kHz / 1000 = 250 ticks per millisecond

// Frequency detection ranges (±10% tolerance)
#define PERIOD_22HZ_MIN      (1000 / (TARGET_FREQ_22HZ * 1.1) * TIMER3_TICKS_PER_MS)   // 41.32ms
#define PERIOD_22HZ_MAX      (1000 / (TARGET_FREQ_22HZ * 0.9) * TIMER3_TICKS_PER_MS)   // 50.51ms
#define PERIOD_770HZ_MIN     (1000 / (TARGET_FREQ_770HZ * 1.1) * TIMER3_TICKS_PER_MS)  // 1.18ms
#define PERIOD_770HZ_MAX     (1000 / (TARGET_FREQ_770HZ * 0.9) * TIMER3_TICKS_PER_MS)  // 1.44ms

// Detection parameters
#define MIN_CONSECUTIVE_READINGS  1  // Require 1 consecutive reading for detection
#define MAX_PERIOD_MS            100 // Maximum period to consider (10Hz minimum)
#define NO_SIGNAL_TIMEOUT_MS     0   // Timeout to detect no IR signal (0ms - immediate)
#define ZERO_HZ_TIMEOUT_MS       0   // Timeout to detect 0Hz input (0ms - immediate)

// Global variables
volatile uint16_t last_capture = 0;
volatile uint16_t current_period = 0;
volatile uint8_t consecutive_22hz = 0;
volatile uint8_t consecutive_770hz = 0;
volatile uint8_t current_detection = 0; // 0=none, 1=22Hz, 2=770Hz
volatile uint32_t last_signal_time = 0; // Timestamp of last valid signal
volatile uint8_t zero_hz_detected = 0;  // Flag for 0Hz detection

// Pin mode macro
#define pinMode(register, bit, mode) \
    do { \
        if (mode == OUTPUT) { \
            /* Set as output: DDR bit = 1, PORT bit = 0 (start low) */ \
            DDR##register |= (1 << (bit)); \
            PORT##register &= ~(1 << (bit)); \
        } \
        else if (mode == INPUT_PULLUP) { \
            /* Set as input with pullup: DDR bit = 0, PORT bit = 1 */ \
            DDR##register &= ~(1 << (bit)); \
            PORT##register |= (1 << (bit)); \
        } \
        else if (mode == INPUT) { \
            /* Set as input without pullup: DDR bit = 0, PORT bit = 0 */ \
            DDR##register &= ~(1 << (bit)); \
            PORT##register &= ~(1 << (bit)); \
        } \
    } while(0)

// Function prototypes
void init_timer0_millis(void);
void init_timer3_input_capture(void);
void init_leds(void);
void update_leds(uint8_t detection);
void process_frequency_detection(uint16_t period);
void check_signal_timeout(void);
void check_zero_hz_detection(void);
uint32_t millis(void);

int main(void) {
    // Initialize system
    _disableJTAG(); // Allow access to F4-F7 pins
    
    // Configure pins
    pinMode(C, PHOTO_INPUT_PIN, INPUT);  // Phototransistor input (ICP3)
    pinMode(B, RED_LED_PIN, OUTPUT);     // Red LED (25Hz detection)
    pinMode(B, GREEN_LED_PIN, OUTPUT);   // Green LED (662Hz detection)
    
    // Initialize peripherals
    init_timer0_millis();
    init_timer3_input_capture();
    init_leds();
    
    // Enable global interrupts
    sei();
    
    // Main loop
    while(1) {
        // Check for signal timeout
        check_signal_timeout();
        
        // Check for 0Hz detection
        check_zero_hz_detection();
        
        _delay_ms(1);
    }
    
    return 0;
}

// Timer3 Input Capture Interrupt Service Routine
ISR(TIMER3_CAPT_vect) {
    uint16_t capture_value = ICR3;
    uint16_t period;
    
    if (last_capture != 0) {
        // Calculate period (handle timer overflow)
        if (capture_value >= last_capture) {
            period = capture_value - last_capture;
        } else {
            period = (65535 - last_capture) + capture_value + 1;
        }
        
        // Only process reasonable periods (reject noise)
        if (period > 0 && period < (MAX_PERIOD_MS * TIMER3_TICKS_PER_MS)) {
            current_period = period;
            last_signal_time = millis(); // Update last signal time
            process_frequency_detection(period);
        }
    }
    
    last_capture = capture_value;
}

// Initialize Timer0 for millis() function
void init_timer0_millis(void) {
    // Configure Timer0 for millis() function
    // Prescaler /64: 16MHz / 64 = 250kHz
    TCCR0B = (1 << CS01) | (1 << CS00); // Prescaler /64
    TCNT0 = 0; // Reset counter
}

// Initialize Timer3 for input capture on PC7 (ICP3)
void init_timer3_input_capture(void) {
    // Configure Timer3 for input capture
    TCCR3B = (1 << ICES3) | (1 << CS31) | (1 << CS30); // Rising edge capture, prescaler /64
    TCNT3 = 0; // Reset counter
    last_capture = 0;
    
    // Enable input capture interrupt
    TIMSK3 = (1 << ICIE3);
}

// Initialize LEDs (all off initially)
void init_leds(void) {
    clear(PORTB, RED_LED_PIN);    // Red LED off
    clear(PORTB, GREEN_LED_PIN);  // Green LED off
}

// Update LED states based on detection
void update_leds(uint8_t detection) {
    // Turn off all LEDs first
    clear(PORTB, RED_LED_PIN);
    clear(PORTB, GREEN_LED_PIN);
    
    // Turn on appropriate LED
    switch (detection) {
        case 1: // 22Hz detected
            set(PORTB, RED_LED_PIN);
            break;
        case 2: // 770Hz detected
            set(PORTB, GREEN_LED_PIN);
            break;
        default: // No detection or invalid
            // LEDs already off
            break;
    }
}

// Process frequency detection based on measured period
void process_frequency_detection(uint16_t period) {
    // Check for 22Hz detection (41.32ms - 50.51ms period)
    if (period >= PERIOD_22HZ_MIN && period <= PERIOD_22HZ_MAX) {
        consecutive_22hz++;
        consecutive_770hz = 0; // Reset other frequency counter
        
        if (consecutive_22hz >= MIN_CONSECUTIVE_READINGS) {
            if (current_detection != 1) {
                current_detection = 1;
                update_leds(1);
            }
        }
    }
    // Check for 770Hz detection (1.18ms - 1.44ms period)
    else if (period >= PERIOD_770HZ_MIN && period <= PERIOD_770HZ_MAX) {
        consecutive_770hz++;
        consecutive_22hz = 0; // Reset other frequency counter
        
        if (consecutive_770hz >= MIN_CONSECUTIVE_READINGS) {
            if (current_detection != 2) {
                current_detection = 2;
                update_leds(2);
            }
        }
    }
    // No valid frequency detected - IMMEDIATE LED extinguishing
    else {
        consecutive_22hz = 0;
        consecutive_770hz = 0;
        
        // IMMEDIATE extinguishing for any invalid frequency
        if (current_detection != 0) {
            current_detection = 0;
            update_leds(0);
        }
    }
}

// Simple millis() function using Timer0 (8-bit timer)
uint32_t millis(void) {
    static uint32_t timer0_overflow_count = 0;
    static uint8_t last_tcnt0 = 0;
    
    uint8_t tcnt0 = TCNT0;
    
    // Check for overflow
    if (tcnt0 < last_tcnt0) {
        timer0_overflow_count++;
    }
    last_tcnt0 = tcnt0;
    
    // Timer0 runs at 16MHz/64 = 250kHz, so 1ms = 250 counts
    return (timer0_overflow_count * 256 + tcnt0) / 250;
}

// Check if signal has timed out and extinguish LEDs if needed
void check_signal_timeout(void) {
    static uint32_t last_check_time = 0;
    uint32_t current_time = millis();
    
    // Check every 1ms for immediate response
    if (current_time - last_check_time >= 1) {
        last_check_time = current_time;
        
        // If we have a detection but no signal for timeout period, extinguish LEDs
        if (current_detection != 0 && 
            last_signal_time != 0 && 
            (current_time - last_signal_time) >= NO_SIGNAL_TIMEOUT_MS) {
            
            current_detection = 0;
            consecutive_22hz = 0;
            consecutive_770hz = 0;
            update_leds(0);
        }
    }
}

// Check for 0Hz input detection
void check_zero_hz_detection(void) {
    static uint32_t last_zero_check_time = 0;
    uint32_t current_time = millis();
    
    // Check every 1ms for immediate response
    if (current_time - last_zero_check_time >= 1) {
        last_zero_check_time = current_time;
        
        // Check if no signal has been received for the 0Hz timeout period
        if (last_signal_time != 0 && 
            (current_time - last_signal_time) >= ZERO_HZ_TIMEOUT_MS) {
            
            // IMMEDIATE 0Hz detection and LED extinguishing
            if (!zero_hz_detected) {
                zero_hz_detected = 1;
                current_detection = 0;
                consecutive_22hz = 0;
                consecutive_770hz = 0;
                update_leds(0);
            }
        }
        // If we have recent signal, clear 0Hz detection flag
        else if (zero_hz_detected && 
                 last_signal_time != 0 && 
                 (current_time - last_signal_time) < ZERO_HZ_TIMEOUT_MS) {
            zero_hz_detected = 0;
        }
    }
}
