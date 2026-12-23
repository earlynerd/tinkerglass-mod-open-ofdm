// SPDX-License-Identifier: AGPL-3.0-or-later
/* load.c: loads standalone Sparrow2 Phase C/D firmware (ap_ofdm + cp_ofdm / l1c_ofdm) into RAM over USB.
 * Nothing is written to the goggles' storage, and radio_stock() restores DJI's stock firmware on exit. */
#ifndef ANALOG_LOAD_H
#define ANALOG_LOAD_H
#include <stdint.h>

uint64_t now_us(void);

/* Restarts the radio with standalone Sparrow2 Phase C/D firmware (ap_ofdm.bin + cp_ofdm.bin + stock l1c.img).
 * Exposes USB 3.0 SuperSpeed 1209:5332 with zero stock AP/CP/DSP code running. */
int radio_load_s2(const char *ap_path, const char *cp_path, const volatile int *stop);
/* Standalone L1C AMT Lite boot (ap_ofdm.bin + l1c_ofdm.bin + optional cp_ofdm.bin, zero stock l1c/cp). */
int radio_load_s2_lite_cp(const char *ap_path, const char *l1c_path, const char *cp_path, const volatile int *stop);
int radio_load_s2_lite(const char *ap_path, const char *l1c_path, const volatile int *stop);
/* Standalone LO offset relative to channel in kHz (-500..+500).
 * Default -92 kHz (wide 27 MS/s) / -58 kHz (narrow 17 MS/s) shifts the signal upwards so
 * receiver DC/LO leakage and the RXDFE DCOC notch sit at K = -3.5, centered in the
 * asymmetric empty DC hole [-8..+3] (7.5 bins from K=+4 video, 5.5 bins from K=-9 OSD). */
#define S2_LO_KHZ_DEFAULT        (-92)
#define S2_LO_KHZ_DEFAULT_NARROW (-58)
int radio_set_s2_lo_khz(int khz);
int radio_s2_lo_khz(void);
int radio_s2_lo_khz_for_band(int band_narrow);
/* Restarts the radio as the goggles do it themselves; wait: until it is back. */
int radio_stock(int wait);
#endif
