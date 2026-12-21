#ifndef HALL_SENSOR_H
#define HALL_SENSOR_H
 
#include "fifo.h"
#include "stm32l4xx_hal.h"
#include "arm_math.h"
#include <stdbool.h>
#include <stdint.h>
 
#define HALL_RAW_IDLE   2050.0f
#define HALL_RAW_MAX    3090.0f
#define HALL_RELEASE_THRESHOLD  2065U
#define HALL_RELEASE_COUNT      5U
#define HALL_FILTER_SIZE        5U

// Single or Set measurement states
typedef enum{
    HALL_MODE_SINGLE,
    HALL_MODE_SET
} HallSensorMode_t;

// Godly Struct with everything in it
typedef struct{
    ADC_HandleTypeDef *hadc;
    volatile HallSensorMode_t mode;
 
    volatile bool measuring;
    volatile bool measurement_done;
 
    volatile uint16_t last_raw;
    volatile uint16_t peak_raw;
    volatile uint8_t release_count;
 
    // CMSIS-DSP FIR filter
    arm_fir_instance_f32 fir;
    float32_t fir_state[HALL_FILTER_SIZE];
    bool fir_initialized;
    volatile bool filter_enabled;
 
    // Profiling (FIR and no FIR in parallel)
    TIM_HandleTypeDef *profile_timer;
    volatile bool profiling_enabled;
    volatile uint32_t call_count;
    volatile uint16_t peak_raw_fir;
    volatile uint16_t peak_raw_no_fir;
    volatile uint32_t fir_total_ticks;
    volatile uint32_t no_fir_total_ticks;
    volatile uint16_t fir_max_ticks;
    volatile uint16_t no_fir_max_ticks;
 
    Fifo_t Last12Measurements;
} HallSensor_t;
 
void HallSensor_Init(HallSensor_t *dev, ADC_HandleTypeDef *hadc,
                     TIM_HandleTypeDef *profile_timer);
void HallSensor_Configure(HallSensor_t *dev, bool filter, bool profiling);
double HallSensor_RawToKG(uint16_t raw);
void HallSensor_WD(HallSensor_t *dev);
void HallSensor_ADCUpdate(HallSensor_t *dev, uint16_t raw);
 
#endif /* HALL_SENSOR_H */
 