#ifndef AURON_INSTRUMENTS_H
#define AURON_INSTRUMENTS_H

enum { DASH_MAX_KMH = 80u, DASH_IDLE_RPM = 800u, DASH_MAX_RPM = 6000u };

static inline unsigned dash_rpm(unsigned speed_kmh)
{
    if (speed_kmh > DASH_MAX_KMH) speed_kmh = DASH_MAX_KMH;
    return DASH_IDLE_RPM + speed_kmh * (DASH_MAX_RPM - DASH_IDLE_RPM) / DASH_MAX_KMH;
}

#endif
