// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * The OpenOFDM reception HUD over the video picture: active antenna, channel, signal level,
 * link quality (EVM / lock), mode tag, and goggles battery, rendered by g3_analog_hud.h and
 * published via core.display's overlay card (run/display/overlay).
 */
#ifndef OFDM_OVERLAY_HUD_H
#define OFDM_OVERLAY_HUD_H

#include "g3_analog_hud.h"
#include "settings.h"
#include "tg_popup.h"

typedef struct {
    unsigned ants;          /* active antenna bit: 1u << ant (0=R0, 1=R1, 2=A2, 3=A3) */
    uint32_t ant_pwr[4];    /* live RXDFE_POWER(0..3) & 0xffffff (legacy fallback) */
    int      ant_db[4];     /* live per-antenna RF level in dBm (0=R0, 1=R1, 2=A2, 3=A3) */
    uint8_t  ant_share[4];  /* live per-antenna MRC combining share (0..255) */
    unsigned clip_mask;     /* hardware-indexed 4-bit clipping-excluded antenna mask */
    int      have_ant_telem;/* 1 when ant_db/ant_share/clip_mask came from live inline telemetry */
    int locked;             /* 1 when OFDM locked */
    int video;              /* 1 when receiving live frames */
    int signal_db;          /* RF level est_dbm(peak, gain_db) */
    int evm_db_x10;         /* OFDM EVM * 10 (e.g. -230 for -23.0 dB) */
    char channel[8];        /* e.g. "R1" */
    char mode_tag[8];       /* "720P", "540P", "1080", or "OFDM" */
    int batt_pct;           /* 0..100 or -1 */
    int batt_charging;      /* 0 or 1 */
} hud_in_t;

#define HUD_BATTERY_MISSED 7
typedef struct { int pct, charging, missed; long at; } hud_battery_t;
#define HUD_BATTERY_NONE ((hud_battery_t){ -1, 0, 0, -1 })

int  hud_battery_read(const char *path, int *soc, int *charging, long *at);
void hud_battery_look(hud_battery_t *b, const char *path);
int  hud_battery_known(void);

typedef struct { int db, evm10, ant_db[4]; } hud_shown_t;
void hud_params(const hud_in_t *in, const ofdm_settings_t *set, hud_shown_t *shown, g3h_params_t *out);

typedef struct { char path[256]; tg_popup_hdr *map; size_t len; } hud_out_t;
int  hud_publish(hud_out_t *o, const g3h_cache_t *c);

typedef void (*hud_sample_fn)(hud_in_t *in);
typedef void (*hud_settings_fn)(const ofdm_settings_t *set);

void hud_start(hud_sample_fn sample, const char *config, hud_settings_fn on_settings);
void hud_stop(void);

#endif /* OFDM_OVERLAY_HUD_H */
