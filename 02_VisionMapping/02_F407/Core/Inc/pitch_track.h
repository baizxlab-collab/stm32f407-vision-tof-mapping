#ifndef PITCH_TRACK_H
#define PITCH_TRACK_H

/* Image y error -> TIM3_CH1 servo pitch. PWM keeps holding on target loss. */
void PitchTrack_Init(void);
void PitchTrack_Process(void);

#endif
