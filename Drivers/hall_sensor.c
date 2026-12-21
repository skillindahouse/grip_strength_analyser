#include "hall_sensor.h"
 
// Filter coefficients
static const float32_t fir_coeffs[HALL_FILTER_SIZE] = {
    0.2f, 0.2f, 0.2f, 0.2f, 0.2f
};
 

// Initialize the Hall Sensor with some initial values
void HallSensor_Init(HallSensor_t *dev, ADC_HandleTypeDef *hadc,
                     TIM_HandleTypeDef *profile_timer){
 
    *dev = (HallSensor_t){0};   // all values 0 / false
 
    dev->hadc = hadc;
    dev->profile_timer = profile_timer;
    dev->mode = HALL_MODE_SINGLE;
    dev->filter_enabled = true;
 
    arm_fir_init_f32(&dev->fir, HALL_FILTER_SIZE, (float32_t *)fir_coeffs,
                     dev->fir_state, 1U);
 
    Fifo_Init(&dev->Last12Measurements);
}
 
 
// Toggle filter and profiling
void HallSensor_Configure(HallSensor_t *dev, bool filter, bool profiling){
 
    dev->filter_enabled = filter;
    dev->fir_initialized = false;
    dev->profiling_enabled = profiling;
}
 
// Conversion from adc value to KG (Grip Force)
double HallSensor_RawToKG(uint16_t raw){

    return (raw - HALL_RAW_IDLE)/(HALL_RAW_MAX-HALL_RAW_IDLE)*30;
}
 
// Filter
static uint16_t HallSensor_Filter(HallSensor_t *dev, uint16_t raw){
 
    float32_t input = (float32_t)raw;
    float32_t output = 0.0f;
    // some first values so that the filter works from the beginning
    if(!dev->fir_initialized){
        for(uint8_t i = 0U; i < HALL_FILTER_SIZE - 1U; i++){
            dev->fir_state[i] = input;
        }
        dev->fir_initialized = true;
    }
 
    arm_fir_f32(&dev->fir, &input, &output, 1U);
    return (uint16_t)(output + 0.5f);
}
 
 
// Called by the callback function of the watchdog 
// Initializes the dev for a measurement
void HallSensor_WD(HallSensor_t *dev){
 
    if(dev->measuring || dev->measurement_done){
        return;
    }
 
    dev->peak_raw = dev->last_raw;
    dev->release_count = 0U;
 
    dev->call_count = 0U;
    dev->peak_raw_fir = dev->last_raw;
    dev->peak_raw_no_fir = dev->last_raw;
    dev->fir_total_ticks = 0U;
    dev->no_fir_total_ticks = 0U;
    dev->fir_max_ticks = 0U;
    dev->no_fir_max_ticks = 0U;
 
    dev->measuring = true;
}
 
 
// Process one sample and measure the runtime of both paths
static uint16_t HallSensor_Profile(HallSensor_t *dev, uint16_t raw){
 
    //Get the timer counts and process the raw data
    uint16_t t0 = (uint16_t)__HAL_TIM_GET_COUNTER(dev->profile_timer);

    uint16_t filtered = HallSensor_Filter(dev, raw);
    if(filtered > dev->peak_raw_fir){
        dev->peak_raw_fir = filtered;
    }
 
    uint16_t t1 = (uint16_t)__HAL_TIM_GET_COUNTER(dev->profile_timer);
 
    if(raw > dev->peak_raw_no_fir){
        dev->peak_raw_no_fir = raw;
    }
 
    uint16_t t2 = (uint16_t)__HAL_TIM_GET_COUNTER(dev->profile_timer);
 
    //calculate # timer ticks
    uint16_t fir_time = (uint16_t)(t1 - t0);
    uint16_t no_fir_time = (uint16_t)(t2 - t1);
 
    dev->call_count++;
    dev->fir_total_ticks += fir_time;
    dev->no_fir_total_ticks += no_fir_time;
 
    if(fir_time > dev->fir_max_ticks){
        dev->fir_max_ticks = fir_time;
    }
    if(no_fir_time > dev->no_fir_max_ticks){
        dev->no_fir_max_ticks = no_fir_time;
    }
 
    return filtered;
}
 
// Get one sample and process it
// Note: different coding style in this func comes from preparing for the screenshot in the report.
void HallSensor_ADCUpdate(HallSensor_t *dev, uint16_t raw){
    // Reject ADC values outside the valid range
    if(raw < HALL_RAW_IDLE || raw > HALL_RAW_MAX) return;
    uint16_t value = raw;
    if(dev->profiling_enabled && dev->measuring)value = HallSensor_Profile(dev, raw);
    else if(dev->filter_enabled) value = HallSensor_Filter(dev, raw);

    dev->last_raw = value;
    if(!dev->measuring)return;
    if(value > dev->peak_raw) dev->peak_raw = value;
    // Release detection
    if(value > HALL_RELEASE_THRESHOLD) dev->release_count = 0U;
    else if(++dev->release_count >= HALL_RELEASE_COUNT){
        dev->release_count = 0U;
        dev->measuring = false;
        dev->measurement_done = true;
    }
}
 