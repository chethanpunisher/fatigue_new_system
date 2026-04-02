#pragma once
#include <stdint.h>

// Shared ADC sample type — produced by adc_task, consumed by loadcell_task
typedef struct {
    int32_t raw;
    float   voltage;
} sample_t;
