/*
 * cv.h - ADC scanning of all CV inputs and knobs.
 *
 * TIM3 triggers a scan of all channels at CV_TRIGGER_HZ; DMA fills a
 * circular buffer; every CV_OVERSAMPLE scans the readings are averaged and
 * cv_frame_ready() is called from the DMA interrupt (at CONTROL_HZ). The
 * saw feedback channels change much faster, so for them the highest single
 * sample of the frame is passed too.
 */
#ifndef CV_H
#define CV_H

#include <stdint.h>

/* Index = ADC channel number = rank in the scan */
enum {
    CV_PITCH1 = 0,   /* PA0 */
    CV_PITCH2,       /* PA1 */
    CV_TUNE1,        /* PA2 */
    CV_TUNE2,        /* PA3 */
    CV_PW_KNOB1,     /* PA4 */
    CV_PW_KNOB2,     /* PA5 */
    CV_PW_CV1,       /* PA6 */
    CV_PW_CV2,       /* PA7 */
    CV_SAW1,         /* PB0: ramp feedback for amplitude calibration */
    CV_SAW2,         /* PB1 */
    CV_COUNT,

    /* the same pins with the knobs behind the 74HC4051 (HW_HAS_MUX); PA5 is spare */
    CV_KNOBS = CV_TUNE1,
    CV_FM1 = CV_TUNE2,
    CV_FM2 = CV_PW_KNOB1
};

void cv_init(void);

/* Implemented by the application. raw16[i] is 0..65520 (12-bit average
 * scaled up to 16 bits); saw_max is 0..4095. Called in interrupt context. */
void cv_frame_ready(const uint16_t raw16[CV_COUNT], const uint16_t saw_max[2]);

#endif
