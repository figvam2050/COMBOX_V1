/**
 * BMS 485 to CAN Converter for Deye Inverter (Lithium Mode 00 - Deye generic
 * CAN / Pylontech). Hardware: GD32F305 + ISO1050 (CAN) + CA-IS3080WX (RS485)
 *
 * Frame set and layout follow "PCS CAN-Bus-protocol-DY-low-voltage V3.3" and
 * "PYLON low voltage Protocol CAN Bus v2.0.6": standard frames, 500 kbit/s,
 * cycle 1 s, BMS transmits 0x351/0x355/0x356/0x359/0x35C/0x35E.
 * IDs 0x300..0x30F are reserved for the PCS downlink (0x305 is the inverter
 * heartbeat) and must never be transmitted by the battery side.
 *
 * CAN bus speed: 500 kbit/s, measured manually on real hardware (BTR = 0x030A0000).
 * The 250 kbit/s value was never confirmed and is not a valid option.
 *
 * SPDX-License-Identifier: CC-BY-NC-SA-4.0
 * Copyright (C) 2026 FigVam
 */

#include "gd32f30x.h"
#include <stdbool.h>
#include <string.h>

#define BMS_BAUDRATE 9600
#define BMS_TIMEOUT_MS 600         // 600 ms: matches slow Vision BMS turnaround during cell balancing
#define BMS_RESPONSE_LEN 83
#define BMS_POLL_PERIOD_MS 400     // 400 ms per query: matches Deye inverter polling cadence
#define BMS_POLL_GAP_MS 20         // 20 ms minimum bus quiet gap between RS485 transactions
#define BMS_RESP_GAP_MS 12         // 12 ms inter-byte silence gap for slow BMS RS485 responses
#define BMS_DEFAULT_TIMEOUT_MS 8000 // 8 s fail-closed: covers fast-poll cycles & standard sweeps
#define BMS_SEARCH_TIMEOUT_MS 80      // 80 ms: if line is silent for 80 ms during boot search, address is empty
#define BMS_SEARCH_RESPONSE_LEN 51    // 1 + 1 + 1 + 46 (model, FW, SN) + 2 CRC = 51 B

const uint8_t BMS_QUERY_TABLE[16][8] = {
    {0x01, 0x03, 0x00, 0x00, 0x00, 0x27, 0x05, 0xD0},
    {0x02, 0x03, 0x00, 0x00, 0x00, 0x27, 0x05, 0xE3},
    {0x03, 0x03, 0x00, 0x00, 0x00, 0x27, 0x04, 0x32},
    {0x04, 0x03, 0x00, 0x00, 0x00, 0x27, 0x05, 0x85},
    {0x05, 0x03, 0x00, 0x00, 0x00, 0x27, 0x04, 0x54},
    {0x06, 0x03, 0x00, 0x00, 0x00, 0x27, 0x04, 0x67},
    {0x07, 0x03, 0x00, 0x00, 0x00, 0x27, 0x05, 0xB6},
    {0x08, 0x03, 0x00, 0x00, 0x00, 0x27, 0x05, 0x49},
    {0x09, 0x03, 0x00, 0x00, 0x00, 0x27, 0x04, 0x98},
    {0x0A, 0x03, 0x00, 0x00, 0x00, 0x27, 0x04, 0xAB},
    {0x0B, 0x03, 0x00, 0x00, 0x00, 0x27, 0x05, 0x7A},
    {0x0C, 0x03, 0x00, 0x00, 0x00, 0x27, 0x04, 0xCD},
    {0x0D, 0x03, 0x00, 0x00, 0x00, 0x27, 0x05, 0x1C},
    {0x0E, 0x03, 0x00, 0x00, 0x00, 0x27, 0x05, 0x2F},
    {0x0F, 0x03, 0x00, 0x00, 0x00, 0x27, 0x04, 0xFE},
    {0x10, 0x03, 0x00, 0x00, 0x00, 0x27, 0x06, 0x91}};

// Modbus Function 0x03, Start 0x0069, Quantity 0x0017 (23 regs) for boot Plug & Play autosearch
const uint8_t BMS_SEARCH_QUERY_TABLE[16][8] = {
    {0x01, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD5, 0xD8}, // 0x01
    {0x02, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD5, 0xEB}, // 0x02
    {0x03, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD4, 0x3A}, // 0x03
    {0x04, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD5, 0x8D}, // 0x04
    {0x05, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD4, 0x5C}, // 0x05
    {0x06, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD4, 0x6F}, // 0x06
    {0x07, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD5, 0xBE}, // 0x07
    {0x08, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD5, 0x41}, // 0x08
    {0x09, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD4, 0x90}, // 0x09
    {0x0A, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD4, 0xA3}, // 0x0A
    {0x0B, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD5, 0x72}, // 0x0B
    {0x0C, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD4, 0xC5}, // 0x0C
    {0x0D, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD5, 0x14}, // 0x0D
    {0x0E, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD5, 0x27}, // 0x0E
    {0x0F, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD4, 0xF6}, // 0x0F
    {0x10, 0x03, 0x00, 0x69, 0x00, 0x17, 0xD6, 0x99}  // 0x10
};

// Modbus Function 0x06, Start 0x002A (Switch Control), Value 0x0001 (Charge MOSFET Enable/Keepalive)
// Used during active balancing sessions to prevent BMS from entering dormant Standby mode.
const uint8_t BMS_WAKEUP_QUERY_TABLE[16][8] = {
    {0x01, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x69, 0xC2}, // 0x01
    {0x02, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x69, 0xF1}, // 0x02
    {0x03, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x68, 0x20}, // 0x03
    {0x04, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x69, 0x97}, // 0x04
    {0x05, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x68, 0x46}, // 0x05
    {0x06, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x68, 0x75}, // 0x06
    {0x07, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x69, 0xA4}, // 0x07
    {0x08, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x69, 0x5B}, // 0x08
    {0x09, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x68, 0x8A}, // 0x09
    {0x0A, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x68, 0xB9}, // 0x0A
    {0x0B, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x69, 0x68}, // 0x0B
    {0x0C, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x68, 0xDF}, // 0x0C
    {0x0D, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x69, 0x0E}, // 0x0D
    {0x0E, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x69, 0x3D}, // 0x0E
    {0x0F, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x68, 0xEC}, // 0x0F
    {0x10, 0x06, 0x00, 0x2A, 0x00, 0x01, 0x6A, 0x83}  // 0x10
};

static uint16_t modbus_crc16(const volatile uint8_t *data, uint16_t len) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 0x0001)
        crc = (crc >> 1) ^ 0xA001;
      else
        crc >>= 1;
    }
  }
  return crc;
}

// No-data presentation (Q5, рішення 13.10.2026): «порожня інертна батарея».
// SOC=0 — не запрошує інвертор до розряду; T=25 — нейтральна (45 °C могла
// тригерити derating/тривоги); SOH=100 — без фейкового «старіння»; V=52.2
// залишається номіналом (V=0 лякає інвертори; при лімітах 0 А не впливає).
// Разом із CCL/DCL=0 і 0x35C=0x00 (без прапорців) — чесний стан «нема даних».
#define BATTERY_SOC_DEFAULT 0
#define BATTERY_SOH_DEFAULT 100
#define BATTERY_VOLTAGE_DEFAULT 52.2f
#define BATTERY_CURRENT_DEFAULT 0.0f
#define BATTERY_TEMP_DEFAULT 25.0f
#define CHARGE_CURRENT_LIMIT_DEFAULT 0
#define DISCHARGE_CURRENT_LIMIT_DEFAULT 0

#define CHARGE_VOLTAGE_LIMIT_VISION 540       // 54.0 V (3.600 V/cell * 15): Vision V-LFP48100 datasheet profile (DIP1 OFF, DIP2 OFF)
#define CHARGE_VOLTAGE_LIMIT_VICTRON 532      // 53.2 V (3.546 V/cell * 15): Victron/Pylontech 15S profile (DIP2 ON, overrides DIP1)
#define CHARGE_VOLTAGE_LIMIT_FLOAT 510        // 51.0 V (3.400 V/cell * 15): float/buffer profile (DIP1 ON, DIP2 OFF)
#define CHARGE_VOLTAGE_LIMIT_STATIC CHARGE_VOLTAGE_LIMIT_VISION
#define CHARGE_VOLTAGE_LIMIT_DIP90 CHARGE_VOLTAGE_LIMIT_FLOAT
#define CHARGE_VOLTAGE_LIMIT_FLOAT_HOLD 522   // 52.2 V (3.480 V/cell * 15): pulse balance anchor point for DIP5
#define CHARGE_VOLTAGE_LIMIT_WAKEUP_NUDGE 515 // 51.5 V (below BMS Quit Float 51.75 V): nudge to wake BMS from Standby

// Per-pack charge current limit, selected by DIP4 (SW4, PB15):
// OFF (default) = 50 A (battery manufacturer maximum), ON = 15 A (0.15C gentle current limit mode).
#define CHARGE_CURRENT_LIMIT_PER_PACK_DIP4_LIMIT_X10 150
#define CHARGE_CURRENT_LIMIT_PER_PACK_X10 500
#define DISCHARGE_CURRENT_LIMIT_PER_PACK_X10 1000
#define DISCHARGE_VOLTAGE_LIMIT_X10 450

// Max-cell charge taper thresholds per profile:
// 54.0 V Vision (DIP1=OFF, DIP2=OFF): taper 3.450..3.560 V, re-enable < 3.330 V
// 53.2 V Victron (DIP2=ON): taper 3.440..3.560 V, re-enable < 3.330 V
// 51.0 V Float (DIP1=ON, DIP2=OFF): taper 3.380..3.420 V, re-enable < 3.330 V
#define CELL_TAPER_START_MV 3450
#define CELL_CHARGE_STOP_MV 3560
#define CELL_CHARGE_REENABLE_MV 3330
#define CELL_TAPER_START_MV_VICTRON 3440
#define CELL_CHARGE_STOP_MV_VICTRON 3560
#define CELL_CHARGE_REENABLE_MV_VICTRON 3330
#define CELL_TAPER_START_MV_DIP90 3380
#define CELL_CHARGE_STOP_MV_DIP90 3420
#define CELL_CHARGE_REENABLE_MV_DIP90 3330

// BMS hardware Cell OV Release hysteresis (matches BMS_TOOLS 3.400V + 20mV margin):
// When a pack trips hardware OV (0x0002 or >=3650mV), BMS hardware charge FET stays
// locked until the highest cell in that pack drops <= 3420 mV.
#define CELL_OV_RELEASE_BMS_MV 3420
// DIP1 (SW1, weight 1, PB12): 51.0 V float/buffer profile when DIP2 is OFF (LED1 solid).
#define DIP_PROFILE_CODE_90 0x01
// DIP2 (SW2, weight 2, PB13): 53.2 V Victron/Pylontech 15S profile (takes priority over DIP1).
#define DIP2_PROFILE_VICTRON_MASK 0x02
// DIP3 (SW3, weight 4, PB14): PCS-485 port mode (OFF = Mirror, ON = Pure Bridge).
// Smart Plug & Play fast polling is always active regardless of DIP3.
#define DIP3_BRIDGE_MODE 0x04
// DIP4 (SW4, weight 8, PB15): per-pack charge current limit (OFF = 50 A, ON = 15 A).
#define DIP_CHARGE_CURRENT_LIMIT_30A 0x08
// DIP5 (SW5, weight 16, PC6): pulse balancing swing mode ("гойдалка", LED1 1 Hz blink).
#define DIP_FORCED_BALANCE_MASK 0x10

static inline bool dip_is_victron_profile(uint8_t code) {
  return (code & DIP2_PROFILE_VICTRON_MASK) != 0;
}

static inline bool dip_is_float_profile(uint8_t code) {
  return ((code & DIP_PROFILE_CODE_90) != 0) && !dip_is_victron_profile(code);
}
#define BG_PROBE_INTERVAL_MS 2000UL // background probe every 2 s for fast pack re-discovery

// Physical cell over-voltage threshold for BMS hardware protection confirmation (Q17).
// Independent of DIP90 taper target so that software 90% profile never generates false alarms:
#define CELL_PHYSICAL_OV_CONFIRM_MV 3600
#define CELL_PHYSICAL_OV_WARN_CONFIRM_MV 3550

// Vision V-LFP48100 cell protection thresholds with proactive inverter cut-off:
// BMS hardware thresholds (BMS_TOOLS): Warn 2800 mV, Protect 2500 mV, Release 3000 mV.
// COM-Box operates proactively ahead of BMS to prevent hard contactor cuts under load:
#define CELL_UV_WARN_MV 2900            // Soft Warning: 50% DCL + 0x359 Warning Cell UV (proactive)
#define CELL_DISCHARGE_STOP_MV 2750     // Soft Cut-off: DCL = 0 + 0x359 Protect Cell UV (250 mV before BMS 2500 mV)
#define CELL_DISCHARGE_REENABLE_MV 3000 // Release: restore discharge when recharged to 3000 mV (matches BMS)
#define CELL_MAX_DELTA_MV 400

// Inter-pack voltage imbalance protection for multi-pack banks (10 mV units):
// > 1.50 V (150): 50% current derating; >= 3.00 V (300): full inhibit (release < 2.50 V / 250).
#define PACK_V_DELTA_WARN_10MV 150
#define PACK_V_DELTA_STOP_10MV 300
#define PACK_V_DELTA_REENABLE_10MV 250

// ===== 3-режимний адаптивний розрахунок SOC (Заряд / Розряд / Спокій) =====
// Враховує електрохімічний гістерезис LiFePO4 та вплив струму на напругу:
// 1. Заряд (bms_current < -0.5A): напруга піднята струмом (50.48 В ≈ 45%).
// 2. Розряд (bms_current > +0.5A): напруга просідає під навантаженням.
// 3. Спокій (|bms_current| <= 0.5A): класична OCV-таблиця розімкнутого кола.
// Валідність: 15S LiFePO4 (Vision V-LFP48100).
struct SocPoint {
  uint16_t mv;
  uint8_t soc;
};

// Таблиця ЗАРЯДУ (під струмом ~0.05C - 0.15C, 5..15 А; відкалібровано за логом Vision V-LFP48100 11%->100%)
static const SocPoint lfp_charge_table[] = {
    {3540, 100}, // Верхня точка активного заряду (верхнє коліно)
    {3435, 98},  // Початок крутого підйому напруги перед CV
    {3410, 93},  // Верхній край полиці (~51.15 В)
    {3395, 80},  // Верхня полиця заряду (~50.93 В)
    {3380, 62},  // Середня полиця (~50.70 В)
    {3365, 45},  // 50.48 В / 15 = 3365 мВ -> ~45-50% при 0.15C
    {3350, 30},  // Нижня полиця заряду (~50.25 В)
    {3310, 20},  // 49.65 В -> ~20%
    {3200, 10},  // Початок підйому з глибокого розряду
    {2900, 0},
};

// Таблиця РОЗРЯДУ (під побутовим навантаженням ~0.1C - 0.3C, 10..30 А)
static const SocPoint lfp_discharge_table[] = {
    {3360, 100},
    {3300, 90},
    {3280, 80},
    {3250, 60},
    {3220, 40},
    {3180, 25},
    {3100, 15},
    {3000, 5},
    {2850, 0},
};

// Таблиця СПОКОЮ (Relaxed OCV, струм |I| <= 0.5 А)
static const SocPoint lfp_rest_table[] = {
    {3450, 100},
    {3380, 99},
    {3350, 90},
    {3330, 80},
    {3300, 65},
    {3280, 50},
    {3250, 35},
    {3220, 20},
    {3150, 10},
    {2900, 0},
};

static int16_t soc_ema_x8 = 0;   // SOC у 1/8 % для EMA без дробів
static bool soc_ema_valid = false;

static uint8_t interpolate_soc(const SocPoint *table, uint8_t n, uint16_t mv) {
  if (mv >= table[0].mv)
    return table[0].soc;
  if (mv <= table[n - 1].mv)
    return table[n - 1].soc;
  for (uint8_t i = 1; i < n; i++) {
    if (mv >= table[i].mv) {
      uint16_t mv_hi = table[i - 1].mv;
      uint16_t mv_lo = table[i].mv;
      uint8_t soc_hi = table[i - 1].soc;
      uint8_t soc_lo = table[i].soc;
      return (uint8_t)(soc_lo +
                       (uint16_t)(soc_hi - soc_lo) * (mv - mv_lo) /
                           (mv_hi - mv_lo));
    }
  }
  return 0;
}

static uint8_t calc_adaptive_soc(uint16_t avg_cell_mv, uint16_t min_cell_mv,
                                 uint16_t max_cell_mv, float current_a,
                                 float pack_v, float cvl_v,
                                 uint16_t stop_cell_mv) {
  uint8_t soc = 0;
  // Deye CAN: current < -0.5A is charge, current > +0.5A is discharge
  if (current_a < -0.5f) {
    uint8_t n = sizeof(lfp_charge_table) / sizeof(lfp_charge_table[0]);
    soc = interpolate_soc(lfp_charge_table, n, avg_cell_mv);
    // Tail Current Anchor adaptive to active CVL profile (e.g. >=53.5V/3550mV, >=52.7V/3510mV, >=50.5V/3370mV)
    float anchor_v = cvl_v - 0.5f;
    uint16_t anchor_cell_mv = (stop_cell_mv > 50U) ? (uint16_t)(stop_cell_mv - 50U) : stop_cell_mv;
    if (pack_v >= anchor_v && max_cell_mv >= anchor_cell_mv && current_a > -1.0f) {
      soc = 100;
    } else if (soc >= 100) {
      soc = 99; // do not jump to 100% while charge current is still strong
    }
  } else if (current_a > 0.5f) {
    uint8_t n = sizeof(lfp_discharge_table) / sizeof(lfp_discharge_table[0]);
    soc = interpolate_soc(lfp_discharge_table, n, avg_cell_mv);
    if (min_cell_mv <= CELL_DISCHARGE_STOP_MV) {
      soc = 0;
    }
  } else {
    uint8_t n = sizeof(lfp_rest_table) / sizeof(lfp_rest_table[0]);
    soc = interpolate_soc(lfp_rest_table, n, avg_cell_mv);
  }

  // Under-voltage safety floor
  if (min_cell_mv != 0xFFFF && min_cell_mv <= CELL_UV_WARN_MV && soc > 10) {
    soc = 10;
  }
  return soc;
}

// Temperature thresholds: LiFePO4 charging blocked < +2°C (lithium plating) and >= 55°C.
// Charging re-enables with hysteresis (>= +3°C and <= 50°C) to prevent chattering.
// Multi-step BYD-style thermal derating:
//   < +2°C:          CCL = 0A (freeze inhibit)
//   +2°C .. < +10°C: 20% gentle warm-up charge
//   +10°C .. +42°C:  100% nominal
//   > +42°C .. +50°C: 50% warm derating
//   > +50°C .. < +55°C: 10% critical trickle derating (max 5.0A total bank ceiling)
//   >= +55°C:        CCL = 0A (thermal stop)
#define TEMP_CHARGE_MIN_C 2.0f
#define TEMP_CHARGE_MIN_REENABLE_C 3.0f
#define TEMP_CHARGE_COLD_DERATE_C 10.0f
#define TEMP_CHARGE_COLD_DERATE_REENABLE_C 11.0f
#define TEMP_CHARGE_DERATE_C 42.0f
#define TEMP_CHARGE_DERATE_REENABLE_C 40.0f
#define TEMP_CHARGE_HOT_DERATE_C 50.0f
#define TEMP_CHARGE_MAX_C 55.0f
#define TEMP_CHARGE_MAX_REENABLE_C 50.0f
#define TEMP_DISCHARGE_MIN_C -20.0f
#define TEMP_DISCHARGE_MIN_REENABLE_C -18.0f
#define TEMP_DISCHARGE_MAX_C 60.0f
#define TEMP_DISCHARGE_MAX_REENABLE_C 58.0f
#define TEMP_PCB_WARN_C 75.0f
#define TEMP_PCB_PROTECT_C 85.0f
#define CELL_LOW_CAP_WARN_CONFIRM_MV 3120

// ===== Balance session engine (17.10.2026, updated 14.11.2026) =====
// DIP1 OFF, DIP2 OFF (Vision): CVL 54.0 V; DIP2 ON (Victron priority): CVL 53.2 V.
// DIP1 ON, DIP2 OFF (Float): CVL 51.0 V with gentle 2 A trickle from 3400 mV;
// adaptive balance Float Hold (52.2 V) runs at most once per 14 days (90 min cap).
// DIP5 ON: pulse balancing swing ("гойдалка") around 52.2 V (54.0↔52.2/51.5, 53.2↔52.2/51.5, or 52.2↔51.0).
#define BAL_AUTO_ENABLED 1 // verdict (A) 18.10.2026: weak cell #7 confirmed
#define BAL_SPREAD_HIGH_MV 100     // anomaly bucket (>= 100 mV): retry in 24 h
#define BAL_SPREAD_MED_MV 40       // regular spread bucket (40..100 mV): retry in 72 h
#define BAL_SPREAD_EXIT_MV 40      // session success target (spread <= 40 mV, matches hardware BMS 40 mV comparator threshold)
#define BAL_TREND_DELTA_MV_12H 5   // 5 mV over 12 h == 10 mV/24 h -> HIGH
#define BAL_INTERVAL_HIGH_MS (24UL * 3600UL * 1000UL)
#define BAL_INTERVAL_MED_MS (72UL * 3600UL * 1000UL)
#define BAL_INTERVAL_OK_MS (30UL * 24UL * 3600UL * 1000UL)
#define BAL_INTERVAL_DIP1_MS (14UL * 24UL * 3600UL * 1000UL) // DIP1 51.0V Float mode: balance sessions at most once every 14 days
#define BAL_COOLDOWN_TRY_MS (12UL * 3600UL * 1000UL)
#define BAL_COOLDOWN_DIP1_MS (7UL * 24UL * 3600UL * 1000UL)   // DIP1 Float mode: 7 days cooldown after unreached spread
#define BAL_COOLDOWN_OUTAGE_MS (1UL * 3600UL * 1000UL)
#define BAL_MIN_SOC_START 85
#define BAL_TRICKLE_CELL_MV 3400   // ~90% -> 2 A per pack phase
#define BAL_TRICKLE_A_X10 20       // 2.0 A per pack cap
#define BAL_PRE_TAPER_CELL_MV 3420 // Soft Pre-taper: start throttling before steep LiFePO4 knee
#define BAL_HOLD_CELL_MV 3560      // Float hold trigger: max cell reaches 3.56 V
#define BAL_HOLD_RELEASE_MV 3530   // Float hold release: max cell relaxes below 3.53 V
#define BAL_HOLD_A_X10 50          // 5.0 A per pack holding cap during float hold (< 3.55 V)
#define BAL_HOLD_FINE_CELL_MV 3550 // Fine float hold threshold (>= 3.55 V -> 2.0 A per pack)
#define BAL_HOLD_FINE_A_X10 20     // 2.0 A per pack fine trickle during float hold
#define BAL_BANK_MAX_TOTAL_CCL_X10 50 // 5.0 A max total bank charge current during Float Hold
#define BAL_BANK_FINE_TOTAL_CCL_X10 20 // 2.0 A max total bank charge current when max cell >= 3.55 V
#define BANK_PROTECT_ASYMMETRY_CCL_X10 50 // 5.0 A absolute total bank limit when >= 1 pack in bank has charge protect
#define CELL_EMERGENCY_OV_MV 3620  // Hard emergency cutoff during balance session
#define BAL_NO_PROGRESS_MS (90UL * 60UL * 1000UL)
#define BAL_SESSION_MAX_MS (8UL * 3600UL * 1000UL)
#define BAL_SESSION_DIP1_MAX_MS (90UL * 60UL * 1000UL) // DIP1 Float mode: strict 90 min max balance window before returning to 51.0V
#define BAL_START_I_MAX_A 1.0f     // start only when not discharging
#define BAL_OUTAGE_I_MIN_A 1.5f    // sustained discharge -> pause/abort session
#define BAL_OUTAGE_CONFIRM_MS 60000UL // 60 s sustained discharge before pausing session
#define BAL_PAUSE_MAX_MS (30UL * 60UL * 1000UL) // 30 min max Smart Pause window
#define BAL_PAUSE_MIN_SOC 85       // keep paused session alive only if SOC >= 85% (matches BAL_MIN_SOC_START)
#define BAL_EXIT_STREAK 3          // consecutive aggregates with spread <= exit
#define BAL_TEMP_MIN_C TEMP_CHARGE_MIN_C
#define BAL_TEMP_MAX_C 45.0f
#define BAL_HIST_HOURS 24          // hourly spread history for trend

// 0x359 Pylontech v2.0.6 Protection & Alarm bit definitions
// Byte 0 bit 0 (0x01) is Reserved; bit 1 (0x02) = Cell/Module Over-Voltage
#define CAN_PROT_CELL_OV       0x02
#define CAN_PROT_PACK_OV       0x02
#define CAN_PROT_CELL_UV       0x04
#define CAN_PROT_OT            0x08
#define CAN_PROT_UT            0x10
#define CAN_PROT_DISCHARGE_OC  0x80

#define CAN_PROT_CHARGE_OC     0x01
#define CAN_PROT_SYSTEM_ERROR  0x08

// RS485 register units -> physical units. Confirm against the battery model.
// reg1 current: 1 = BMS reports charge as positive (negated for Deye CAN),
//               0 = BMS reports discharge as positive (passed through).
#define BMS_CURRENT_CHARGE_IS_POSITIVE 1
// reg19 temperature raw divisor: 1 = reg 0x13 holds whole C (dump 08.10.2026).
#define BMS_TEMP_RAW_DIV 1.0f

// 1 = Deye PCS CAN V3.3 / DY001 ("DY001", 0x359 Tables 1-7, 0x361/0x363/0x364/0x371 + per-pack 0x11x..0x65x)
// 0 = Pylontech CAN v2.0.6 ("PYLON", 0x359 b0..b1 protect, b2..b3 alarm, b4 count, 'P','N')
#define CAN_PROTOCOL_DEYE_V33 1

#define CAN_ID_LIMITS 0x351
#define CAN_ID_SOC 0x355
#define CAN_ID_STATUS 0x356
#define CAN_ID_PROTECT 0x359
#define CAN_ID_FLAGS 0x35C
#define CAN_ID_BRAND 0x35E
#define CAN_ID_CELL_EXTREMES 0x361
#define CAN_ID_DEYE_CFG 0x363
#define CAN_ID_DEYE_PACK_COUNT 0x364
#define CAN_ID_GRID_LIMITS 0x371
#define CAN_ID_DEYE_PACK_STATUS_BASE 0x110
#define CAN_ID_DEYE_PACK_VI_BASE 0x150
#define CAN_ID_DEYE_PACK_CELL_BASE 0x200
#define CAN_ID_DEYE_PACK_CYCLES_BASE 0x400
#define CAN_ID_DEYE_PACK_FW_BASE 0x500
#define CAN_ID_DEYE_PACK_MODEL_BASE 0x600
#define CAN_ID_DEYE_PACK_SER_BASE 0x650

#define UART_BMS USART0
#define UART_BMS_RCU RCU_USART0
#define UART_BMS_GPIO_PORT GPIOA
#define UART_BMS_GPIO_RCU RCU_GPIOA
#define UART_BMS_TX_PIN GPIO_PIN_9
#define UART_BMS_RX_PIN GPIO_PIN_10

// PCS-485 port (UART4, PC12/PD2 — PORT_MAPPING.md §3/§5; no UART5 on GD32F30x)
#define PCS_UART UART4
#define PCS_UART_RCU RCU_UART4
#define PCS_TX_PORT GPIOC
#define PCS_TX_RCU RCU_GPIOC
#define PCS_TX_PIN GPIO_PIN_12
#define PCS_RX_PORT GPIOD
#define PCS_RX_RCU RCU_GPIOD
#define PCS_RX_PIN GPIO_PIN_2

#define DEYE_CAN CAN0
#define DEYE_CAN_RCU RCU_CAN0
#define DEYE_CAN_GPIO_PORT GPIOB
#define DEYE_CAN_GPIO_RCU RCU_GPIOB
#define DEYE_CAN_RX_PIN GPIO_PIN_8
#define DEYE_CAN_TX_PIN GPIO_PIN_9

// LED assignment per PORT_MAPPING.md §4 (factory panel labels, 17.10.2026):
//   LED5 (PB0)  = system running (program alive) — steady ON after init;
//   LED6 (PB1)  = BMS RS485 exchange — blinks on TX/RX with battery;
//   LED4 (PC5)  = CAN to inverter — blinks on TX bursts;
//   LED3 (PC4)  = PCS-485 port (UART4, Q23): blinks on TX/RX — mirror mode
//                 (DIP3 OFF) or inverter bridge traffic (DIP3 ON);
//   LED1 (PC13) = internal status/diagnostic LED: fault blink codes (2..5),
//                 1 Hz blink on balance session / DIP5 swing, solid on DIP1 Float 51.0 V mode;
//   LED2 (VDDA) = power — wired to rail, not MCU-controlled.
// PC5 is NOT an RS485 direction pin (PC5=DE disproven, RS485 has
// auto-direction transceivers — ORIGINAL_FIRMWARE.md §14.3).
#define LED_RUNNING_PORT GPIOB
#define LED_RUNNING_PIN GPIO_PIN_0
#define LED_BMS485_PORT GPIOB
#define LED_BMS485_PIN GPIO_PIN_1
#define LED_PCSCAN_PORT GPIOC
#define LED_PCSCAN_PIN GPIO_PIN_5
#define LED_INV485_PORT GPIOC
#define LED_INV485_PIN GPIO_PIN_4
#define LED1_DEBUG_PORT GPIOC
#define LED1_DEBUG_PIN GPIO_PIN_13

// Stock boot state for PB10 (PP HIGH) and PB11 (OD HIGH) — likely transceiver
// enables (ORIGINAL_FIRMWARE.md §14.4); released HIGH like the factory firmware.
#define TRANSCEIVER_ENA_PORT GPIOB
#define TRANSCEIVER_ENA_PIN GPIO_PIN_10
#define TRANSCEIVER_ENB_PORT GPIOB
#define TRANSCEIVER_ENB_PIN GPIO_PIN_11

#define DIP_GPIO_PORT GPIOB
#define DIP_GPIO_RCU RCU_GPIOB
#define DIP_GPIO_PINS (GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15)
#define DIP5_GPIO_PORT GPIOC
#define DIP5_GPIO_RCU RCU_GPIOC
#define DIP5_GPIO_PIN GPIO_PIN_6

static volatile uint32_t g_systick_ms = 0;
static volatile uint8_t uart_rx_buffer[256];
static volatile uint16_t uart_rx_index = 0;

static float bms_voltage = BATTERY_VOLTAGE_DEFAULT;
static float bms_current = BATTERY_CURRENT_DEFAULT;
static inline bool bms_is_discharging(float thresh_a) { return bms_current > thresh_a; }
static inline bool bms_is_charging(float thresh_a) { return bms_current < -thresh_a; }
static uint8_t bms_soc = BATTERY_SOC_DEFAULT;
static float bms_temp = BATTERY_TEMP_DEFAULT;
static uint8_t bms_soh = BATTERY_SOH_DEFAULT;
// Packs seen in the last full cycle; clamped to minimum 1 on comm loss so
// 0x359 byte 4 never sends 0 modules to the inverter.
static uint8_t bms_pack_count = 1;
static uint32_t last_inverter_can_rx_ms = 0;
static bool inverter_can_alive = false;
#define CAN_ID_INV_HEARTBEAT 0x305U
#define INVERTER_CAN_TIMEOUT_MS 5000UL

static float agg_voltage_sum = 0.0f;
static float agg_current_sum = 0.0f;
static uint32_t agg_soh_sum = 0;
static uint32_t agg_soc_sum = 0;
static uint8_t agg_soc_count = 0;
static float agg_temp_max = -1000.0f;
static float agg_temp_min = 1000.0f;
static uint8_t agg_count = 0;
static uint8_t agg_charge_capable_count = 0;
static uint8_t agg_discharge_capable_count = 0;
static uint16_t agg_max_cell_mv = 0;
static uint16_t agg_min_cell_mv = 0xFFFF;
static uint16_t agg_max_pack_v = 0;
static uint16_t agg_min_pack_v = 0xFFFF;
static uint16_t bank_max_cell_mv = 0;
static uint16_t bank_min_cell_mv = 0xFFFF;
static float bank_temp_max = BATTERY_TEMP_DEFAULT;
static float bank_temp_min = BATTERY_TEMP_DEFAULT;
static uint16_t bank_pack_v_delta_10mv = 0;
static bool charge_cell_ov_inhibit = false;
static bool charge_temp_inhibit = false;
static bool charge_temp_derate = false;
static bool discharge_cell_uv_inhibit = false;
static bool discharge_temp_inhibit = false;
static bool pack_imbalance_inhibit = false;
static bool bank_any_pack_protect = false;
static bool sweep_any_pack_protect = false;
static bool bank_charge_asymmetry_clamp = false;
static bool sweep_charge_asymmetry_clamp = false;
static bool bank_mos_ot_protect = false;
static bool sweep_mos_ot_protect = false;
static bool bank_sc_protect = false;
static bool sweep_sc_protect = false;
static bool bank_low_capacity_warn = false;
static bool sweep_low_capacity_warn = false;
static bool bank_all_packs_standby = false;

// Per-pack hardware Cell OV latch: set on 0x0002 or >=3650 mV, released at <= CELL_OV_RELEASE_BMS_MV (3420 mV)
static bool pack_ov_protect_latched[16] = {false};

// Asymmetry clamp debounce & CCL Slew Rate Limiter:
#define ASYMMETRY_DEBOUNCE_SWEEPS 3
static uint8_t asymmetry_streak_count = 0;
static uint8_t asymmetry_clean_count = 0;
#define CCL_RAMP_DOWN_STEP_X10 50 // max 5.0 A drop per sweep
#define CCL_RAMP_UP_STEP_X10 25   // max 2.5 A rise per sweep

// 0x359 CAN protection and alarm flags (active state and sweep accumulators)
static uint8_t can_protect_b0 = 0;
static uint8_t can_protect_b1 = 0;
static uint8_t can_alarm_b2 = 0;
static uint8_t can_alarm_b3 = 0;
static uint8_t sweep_protect_b0 = 0;
static uint8_t sweep_protect_b1 = 0;
static uint8_t sweep_alarm_b2 = 0;
static uint8_t sweep_alarm_b3 = 0;

// 0x359 Deye PCS CAN V3.3 Tables 1-7 active bytes and sweep accumulators
static uint8_t can_dy_p0 = 0, can_dy_p1 = 0, can_dy_p2 = 0, can_dy_p3 = 0;
static uint8_t can_dy_a4 = 0, can_dy_a5 = 0, can_dy_e6 = 0;
static uint8_t sweep_dy_p0 = 0, sweep_dy_p1 = 0, sweep_dy_p2 = 0, sweep_dy_p3 = 0;
static uint8_t sweep_dy_a4 = 0, sweep_dy_a5 = 0, sweep_dy_e6 = 0;

// Multi-pack debounce (Q21): tolerate 10-20% RS485 packet loss without flapping limits
static uint8_t pack_miss_count[16] = {0};
static uint16_t pack_ever_seen_mask = 0;
static uint16_t sweep_seen_mask = 0;

typedef struct {
  bool online;
  bool protect_active;
  bool charge_ok;
  bool discharge_ok;
  uint16_t voltage_10mv;
  int16_t current_10ma;
  uint8_t soc;
  uint8_t soh;
  uint16_t cell_max_mv;
  uint16_t cell_min_mv;
  int16_t temp_max_01c;
  int16_t temp_min_01c;
  uint16_t cycles;
  uint16_t designed_cap_01ah;
} PackTelemetry;
static PackTelemetry pack_telem[16];

static uint16_t charge_voltage_limit = CHARGE_VOLTAGE_LIMIT_STATIC;
static uint16_t charge_current_limit = CHARGE_CURRENT_LIMIT_DEFAULT;
static uint16_t discharge_current_limit = DISCHARGE_CURRENT_LIMIT_DEFAULT;

static uint16_t profile_charge_voltage_limit = CHARGE_VOLTAGE_LIMIT_STATIC;
static uint16_t profile_taper_start_mv = CELL_TAPER_START_MV;
static uint16_t profile_charge_stop_mv = CELL_CHARGE_STOP_MV;
static uint16_t profile_charge_reenable_mv = CELL_CHARGE_REENABLE_MV;
static uint16_t profile_charge_current_per_pack_x10 = CHARGE_CURRENT_LIMIT_PER_PACK_X10;

// Active thresholds seen by calculate_charge_limit(): a running balance
// session swaps the 90% profile taper for the full-charge triple, otherwise
// they mirror the current DIP profile.
static uint16_t calc_taper_start_mv = CELL_TAPER_START_MV;
static uint16_t calc_charge_stop_mv = CELL_CHARGE_STOP_MV;
static uint16_t calc_charge_reenable_mv = CELL_CHARGE_REENABLE_MV;

// Balance session engine state
static bool bal_session_active = false;
static bool bal_session_forced = false;
static bool bal_trickle = false;
static bool bal_float_hold = false;
static bool bal_swing_discharge_phase = false;
static uint32_t bal_swing_phase_start_ms = 0;
static uint16_t sweep_balance_mask = 0;
static bool bal_manual_prev = false;
static bool bal_forced_prev = false;
static uint32_t bal_last_success_ms = 0;
static uint32_t bal_cooldown_until_ms = 0;
static uint32_t bal_session_start_ms = 0;
static uint32_t bal_last_improve_ms = 0;
static uint16_t bal_best_spread_mv = 0xFFFF;
static uint8_t bal_exit_streak = 0;
static uint32_t bal_outage_start_ms = 0;
static bool bal_session_paused = false;
static uint32_t bal_pause_start_ms = 0;
static uint8_t bal_prev_packs = 0;
static uint16_t bal_hist_mv[BAL_HIST_HOURS];
static uint8_t bal_hist_n = 0;
static uint32_t bal_last_hist_ms = 0;

// Fast polling state (Smart Plug & Play always active)
static bool fast_poll_enabled = true;
static uint16_t fast_poll_mask = 0;
static uint16_t lost_pack_mask = 0;
static uint32_t last_bg_probe_ms = 0;
static uint8_t bg_probe_candidate = 0;
static uint8_t lost_probe_cursor = 0;
static bool bg_probe_in_flight = false;
static uint8_t current_addr_index = 0;
static uint32_t last_wakeup_send_ms = 0; // Throttle BMS keepalive/wakeup FC06 frames

// Non-blocking RS-485 BMS polling FSM state
enum {
  BMS_FSM_BOOT_SEARCH_SEND = 0,
  BMS_FSM_BOOT_SEARCH_WAIT,
  BMS_FSM_IDLE,
  BMS_FSM_WAIT_RESP,
  BMS_FSM_WAIT_WAKEUP_RESP
};
static uint8_t bms_fsm_state = BMS_FSM_BOOT_SEARCH_SEND;
static uint32_t bms_fsm_query_ms = 0;
static uint32_t bms_fsm_last_byte_ms = 0;
static uint32_t last_bms_start = 0;
static uint32_t last_bms_finish = 0;
static uint8_t search_addr_index = 0;
static uint16_t search_found_mask = 0;
static uint32_t last_search_retry_ms = 0;

static uint8_t dip_applied_code = 0xFF;
static uint8_t dip_last_code = 0;
static uint8_t dip_stable_reads = 0;

static volatile uint32_t last_bms_response_ms = 0;
// True while BMS answers are fresh (< BMS_DEFAULT_TIMEOUT_MS): drives the
// 0x35C request flags (Q5). False at boot and on comm loss.
static bool bms_data_valid = false;
static uint32_t can_led_off_ms = 0;

extern "C" void osSystickHandler(void) { g_systick_ms++; }
static uint32_t millis(void) { return g_systick_ms; }

static void leds_init(void) {
  rcu_periph_clock_enable(RCU_GPIOB);
  rcu_periph_clock_enable(RCU_GPIOC);
  // LED5 (PB0): system running — steady ON (program alive).
  gpio_init(LED_RUNNING_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ,
            LED_RUNNING_PIN);
  gpio_bit_set(LED_RUNNING_PORT, LED_RUNNING_PIN);
  // LED6 (PB1): BMS RS485 exchange — blinks on TX/RX (set at poll TX,
  // cleared when the response window closes).
  gpio_init(LED_BMS485_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ,
            LED_BMS485_PIN);
  gpio_bit_reset(LED_BMS485_PORT, LED_BMS485_PIN);
  // LED4 (PC5): CAN to inverter — blinks on TX bursts.
  gpio_init(LED_PCSCAN_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ,
            LED_PCSCAN_PIN);
  gpio_bit_reset(LED_PCSCAN_PORT, LED_PCSCAN_PIN);
  // LED3 (PC4): PCS-485 (UART4) activity — mirror/bridge, see pcs_poll_service().
  gpio_init(LED_INV485_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ,
            LED_INV485_PIN);
  gpio_bit_reset(LED_INV485_PORT, LED_INV485_PIN);
  // LED1 (PC13): internal status/diagnostic indicator (DIP1 90%, balance 1 Hz, fault blink codes).
  gpio_init(LED1_DEBUG_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ,
            LED1_DEBUG_PIN);
  gpio_bit_reset(LED1_DEBUG_PORT, LED1_DEBUG_PIN);
  // Transceiver enables: match factory boot state.
  gpio_init(TRANSCEIVER_ENA_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ,
            TRANSCEIVER_ENA_PIN);
  gpio_bit_set(TRANSCEIVER_ENA_PORT, TRANSCEIVER_ENA_PIN);
  gpio_init(TRANSCEIVER_ENB_PORT, GPIO_MODE_OUT_OD, GPIO_OSPEED_2MHZ,
            TRANSCEIVER_ENB_PIN);
  gpio_bit_set(TRANSCEIVER_ENB_PORT, TRANSCEIVER_ENB_PIN);
}

static void rs485_init(void) {
  rcu_periph_clock_enable(RCU_AF);
  rcu_periph_clock_enable(UART_BMS_GPIO_RCU);
  rcu_periph_clock_enable(UART_BMS_RCU);
  gpio_init(UART_BMS_GPIO_PORT, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ,
            UART_BMS_TX_PIN);
  gpio_init(UART_BMS_GPIO_PORT, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_50MHZ,
            UART_BMS_RX_PIN);
  usart_deinit(UART_BMS);
  usart_baudrate_set(UART_BMS, BMS_BAUDRATE);
  usart_parity_config(UART_BMS, USART_PM_NONE);
  usart_word_length_set(UART_BMS, USART_WL_8BIT);
  usart_stop_bit_set(UART_BMS, USART_STB_1BIT);
  usart_transmit_config(UART_BMS, USART_TRANSMIT_ENABLE);
  usart_receive_config(UART_BMS, USART_RECEIVE_ENABLE);
  usart_enable(UART_BMS);
}

static void rs485_send_byte(uint8_t data) {
  usart_data_transmit(USART0, data);
  while (usart_flag_get(USART0, USART_FLAG_TBE) == RESET)
    ;
}

static void rs485_clear_errors(void) {
  usart_flag_clear(USART0, USART_FLAG_ORERR);
  usart_flag_clear(USART0, USART_FLAG_NERR);
  usart_flag_clear(USART0, USART_FLAG_FERR);
  usart_flag_clear(USART0, USART_FLAG_PERR);
}

static void pcs_mirror_push(uint8_t b); // defined with the PCS-485 block below

static void rs485_flush_rx(void) {
  while (usart_flag_get(USART0, USART_FLAG_RBNE) != RESET)
    pcs_mirror_push((uint8_t)usart_data_receive(USART0)); // залишкові байти обірваного кадру
  rs485_clear_errors();
}

// ===== PCS-485 port (UART4, Q23) — two modes selected by DIP3 (SW3, PB14) =====
// DIP3 OFF (default): MIRROR — the box works as always (own polls, CAN) and a
//   byte-level copy of its BMS exchange (both directions) shifts out of UART4,
//   so a USB-UART adapter on the PCS-485 jack hears everything the box says to
//   the battery and everything the battery answers, without tapping the cable.
// DIP3 ON: PURE BRIDGE — the box sends NO commands of its own to the battery;
//   inverter requests arriving on UART4 are forwarded to the BMS line and the
//   answer is relayed straight back. The same traffic is pushed through
//   bms_parse_response() so CAN keeps broadcasting (listen/observe) and the
//   balance engine keeps its aggregates. Safeguards: only fixed 8-byte
//   FC03/FC04 read requests with a good CRC are forwarded (writes and noise
//   are dropped, the inverter just times out).
//   PRODUCTION KEEPS DIP3 OFF — 13.10 analysis: the inverter would read raw
//   packs over RS485, bypassing our CCL stop-tap aggregation; this mode is
//   research/diagnostics (DEYE_CAN_RS485_BASE.md §Q23, TODO §5.1).
#define PCS_GAP_MS 5           // ~3.5 idle chars at 9600 (3.65 ms): Modbus frame gap
#define PCS_RESP_FIRST_MS 300  // BMS must start answering within this
#define PCS_RESP_MAX_MS 1000   // whole bridged response hard cap
#define PCS_RESP_STALL_MS 200  // give up on a 1..3 byte fragment after this
#define PCS_NOISE_MIN_LEN 4    // shorter bursts (floating bus) are noise
#define BR_SWEEP_MAX_MS 15000UL // inverter loop ≈13 s for 16 addrs @ ~400 ms

static void watchdog_feed(void);
static bool bms_parse_response(uint8_t expected_addr);
static bool bms_is_valid_exception(uint8_t expected_addr);
static void bms_advance_poll_address(uint32_t now);
static void bms_aggregate_data(void);
static void agg_reset(void);
static int16_t round_to_i16(float v);

static void pcs_uart_init(void) {
  rcu_periph_clock_enable(RCU_GPIOD);
  rcu_periph_clock_enable(PCS_TX_RCU);
  rcu_periph_clock_enable(PCS_UART_RCU);
  gpio_init(PCS_TX_PORT, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, PCS_TX_PIN);
  gpio_init(PCS_RX_PORT, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_50MHZ, PCS_RX_PIN);
  usart_deinit(PCS_UART);
  usart_baudrate_set(PCS_UART, BMS_BAUDRATE);
  usart_parity_config(PCS_UART, USART_PM_NONE);
  usart_word_length_set(PCS_UART, USART_WL_8BIT);
  usart_stop_bit_set(PCS_UART, USART_STB_1BIT);
  usart_transmit_config(PCS_UART, USART_TRANSMIT_ENABLE);
  usart_receive_config(PCS_UART, USART_RECEIVE_ENABLE);
  usart_enable(PCS_UART);
}

// UART4 error flags, same treatment as rs485_clear_errors() gives USART0:
// without this an overrun taken while the main loop is blocked (CAN burst)
// could stick on the PCS port and wedge its receive path.
static void pcs_clear_errors(void) {
  usart_flag_clear(PCS_UART, USART_FLAG_ORERR);
  usart_flag_clear(PCS_UART, USART_FLAG_NERR);
  usart_flag_clear(PCS_UART, USART_FLAG_FERR);
  usart_flag_clear(PCS_UART, USART_FLAG_PERR);
}

static uint32_t pcs_led_off_ms = 0;
static void pcs_led_activity(void) {
  gpio_bit_set(LED_INV485_PORT, LED_INV485_PIN);
  pcs_led_off_ms = millis() + 100;
}

// --- mirror ring buffer (DIP3 OFF); single-threaded polling, no volatile ---
static uint8_t pcs_mirror_q[256];
static uint16_t pcs_mirror_head = 0;
static uint16_t pcs_mirror_tail = 0;
static bool pcs_bridge_mode = false;

static void pcs_mirror_push(uint8_t b) {
  if (pcs_bridge_mode)
    return; // PCS port belongs to the inverter in bridge mode
  uint16_t next = (uint16_t)((pcs_mirror_head + 1) & 0xFF);
  if (next == pcs_mirror_tail)
    return; // listener too slow — drop, never block the BMS path
  pcs_mirror_q[pcs_mirror_head] = b;
  pcs_mirror_head = next;
  pcs_led_activity();
}

static void pcs_mirror_pump(void) {
  if (pcs_mirror_head != pcs_mirror_tail &&
      usart_flag_get(PCS_UART, USART_FLAG_TBE) != RESET) {
    usart_data_transmit(PCS_UART, pcs_mirror_q[pcs_mirror_tail]);
    pcs_mirror_tail = (uint16_t)((pcs_mirror_tail + 1) & 0xFF);
    pcs_led_activity(); // LED3 follows the line until the queue drains
  }
}

// --- bridge state (DIP3 ON) ---
enum { BR_IDLE = 0, BR_WAIT_RESP, BR_FWD_RESP };
static uint8_t br_state = BR_IDLE;
static uint8_t inv_frame[256]; // one complete inverter request
static uint16_t inv_frame_n = 0;
static uint8_t inv_rx[256]; // request bytes still collecting
static uint16_t inv_rx_n = 0;
static uint32_t inv_last_rx_ms = 0;
static uint32_t br_sent_ms = 0;
static uint32_t br_first_ms = 0;
static uint32_t br_last_ms = 0;
static bool br_got = false;

// Modbus RTU request sanity: fixed 8-byte read (FC03/FC04), good CRC.
static bool pcs_request_ok(const uint8_t *f) {
  if (f[1] != 0x03 && f[1] != 0x04)
    return false;
  uint16_t crc = modbus_crc16(f, 6);
  return f[6] == (uint8_t)(crc & 0xFF) && f[7] == (uint8_t)(crc >> 8);
}

static void pcs_uart_rx_service(uint32_t now) {
  if (usart_flag_get(PCS_UART, USART_FLAG_ORERR) != RESET ||
      usart_flag_get(PCS_UART, USART_FLAG_FERR) != RESET ||
      usart_flag_get(PCS_UART, USART_FLAG_NERR) != RESET) {
    pcs_clear_errors();
  }
  while (usart_flag_get(PCS_UART, USART_FLAG_RBNE) != RESET) {
    uint8_t b = (uint8_t)usart_data_receive(PCS_UART);
    pcs_led_activity();
    if (inv_rx_n < sizeof(inv_rx))
      inv_rx[inv_rx_n++] = b;
    inv_last_rx_ms = now;
  }
}

// Called every main-loop pass and inside bms_receive_response(): mirror mode
// drains the ring; bridge mode reads UART4 and closes a request on silence.
static void pcs_poll_service(uint32_t now) {
  if (!pcs_bridge_mode) {
    pcs_mirror_pump();
    return;
  }
  pcs_uart_rx_service(now);
  if (inv_frame_n == 0 && inv_rx_n != 0 && (now - inv_last_rx_ms) >= PCS_GAP_MS) {
    if (inv_rx_n == 8 && pcs_request_ok(inv_rx)) {
      memcpy(inv_frame, inv_rx, inv_rx_n);
      inv_frame_n = inv_rx_n;
    }
    inv_rx_n = 0;
  }
}

// Bridge mode drives aggregation itself (the box sends no own polls): each
// parsed bridged response feeds the sums once per sweep (dedupe in the
// parser), and the sweep closes when every known pack has been seen or after
// BR_SWEEP_MAX_MS — the inverter's own loop takes ~13 s for 16 addresses.
// A timeout with agg_count == 0 still runs bms_aggregate_data(): it only
// does the presence bookkeeping and clears sweep_seen_mask (after a
// fail-closed agg_reset mid-sweep the mask could otherwise stick full and
// dedupe would starve every later response).
static uint32_t br_sweep_start_ms = 0;

static void bridge_sweep_tick(uint32_t now) {
  if (br_sweep_start_ms == 0) {
    br_sweep_start_ms = now;
    return;
  }
  bool complete = pack_ever_seen_mask != 0 && agg_count != 0 &&
                  ((sweep_seen_mask & pack_ever_seen_mask) == pack_ever_seen_mask);
  if (complete || (now - br_sweep_start_ms) >= BR_SWEEP_MAX_MS) {
    bms_aggregate_data();
    br_sweep_start_ms = 0;
  }
}

static bool pcs_bridge_finish(void) {
  inv_frame_n = 0;
  uart_rx_index = 0;
  gpio_bit_reset(LED_BMS485_PORT, LED_BMS485_PIN);
  br_state = BR_IDLE;
  return true; // informational only — own polling never resumes in bridge mode
}

// Bridge step: runs once per main-loop pass. Returns true when a bridged
// transaction just finished (ignored by the caller — while DIP3 is ON the
// box sends no polls of its own).
static bool pcs_bridge_step(uint32_t now) {
  switch (br_state) {
  case BR_IDLE: {
    if (inv_frame_n == 0)
      return false;
    rs485_flush_rx();
    pcs_clear_errors(); // drop UART4 overrun left by a blocked loop pass
    uart_rx_index = 0;
    gpio_bit_set(LED_BMS485_PORT, LED_BMS485_PIN);
    for (uint16_t i = 0; i < inv_frame_n; i++) {
      rs485_send_byte(inv_frame[i]);
      pcs_poll_service(millis()); // keep UART4 RX from overrunning
    }
    br_sent_ms = millis();
    br_got = false;
    br_state = BR_WAIT_RESP;
    return false;
  }

  case BR_WAIT_RESP: {
    pcs_poll_service(millis());
    if (usart_flag_get(USART0, USART_FLAG_RBNE) != RESET) {
      uint8_t b = (uint8_t)usart_data_receive(USART0);
      if (!br_got) {
        br_got = true;
        br_first_ms = now;
      }
      br_last_ms = now;
      if (uart_rx_index < sizeof(uart_rx_buffer))
        uart_rx_buffer[uart_rx_index++] = b;
    }
    if (br_got && uart_rx_index >= PCS_NOISE_MIN_LEN &&
        (now - br_last_ms) >= PCS_GAP_MS) {
      // Feed CAN/balance from the bridged exchange: in bridge mode the box
      // sends no own polls, so this is the ONLY data source. Keeps
      // last_bms_response_ms fresh -> fail-closed still trips when the
      // inverter stops polling.
      if (bms_parse_response(uart_rx_buffer[0]))
        last_bms_response_ms = millis();
      br_state = BR_FWD_RESP; // complete answer — relay it as-is
      return false;
    }
    if (br_got && (now - br_first_ms) >= PCS_RESP_MAX_MS)
      return pcs_bridge_finish(); // too slow — let the inverter time out
    if (br_got && (now - br_last_ms) >= PCS_RESP_STALL_MS)
      return pcs_bridge_finish(); // truncated fragment (1..3 bytes)
    if (!br_got && (now - br_sent_ms) >= PCS_RESP_FIRST_MS)
      return pcs_bridge_finish(); // BMS stayed silent
    return false;
  }

  case BR_FWD_RESP: {
    for (uint16_t i = 0; i < uart_rx_index; i++) {
      usart_data_transmit(PCS_UART, uart_rx_buffer[i]);
      while (usart_flag_get(PCS_UART, USART_FLAG_TBE) == RESET)
        ;
      pcs_led_activity();
      pcs_poll_service(millis());
    }
    return pcs_bridge_finish();
  }

  default:
    return pcs_bridge_finish();
  }
}

// DIP3 mode switch; deferred while a bridge transaction is in flight
// (retried from the 250 ms DIP poll until the bridge goes idle).
static void pcs_mode_apply(uint8_t code) {
  bool bridge = (code & DIP3_BRIDGE_MODE) != 0;
  if (bridge == pcs_bridge_mode)
    return;
  if (br_state != BR_IDLE || inv_frame_n != 0)
    return; // busy — keep the old mode for now
  pcs_bridge_mode = bridge;
  pcs_mirror_head = pcs_mirror_tail = 0;
  inv_rx_n = 0;
  // Drop a half-built sweep from the other mode so dedupe/sums start clean.
  br_sweep_start_ms = 0;
  sweep_seen_mask = 0;
  if (agg_count != 0)
    agg_reset();
}

static void bms_send_query(uint8_t addr_index) {
  rs485_flush_rx();
  uart_rx_index = 0;
  gpio_bit_set(LED_BMS485_PORT, LED_BMS485_PIN); // poll in flight
  // No DE pin on the transceiver (auto-direction, ORIGINAL_FIRMWARE.md §14.3):
  // just shift the frame out; direction switches in hardware.
  for (uint8_t i = 0; i < 8; i++) {
    rs485_send_byte(BMS_QUERY_TABLE[addr_index][i]);
    pcs_mirror_push(BMS_QUERY_TABLE[addr_index][i]); // no-op in bridge mode
  }
}

static void bms_send_search_query(uint8_t addr_index) {
  rs485_flush_rx();
  uart_rx_index = 0;
  gpio_bit_set(LED_BMS485_PORT, LED_BMS485_PIN); // poll in flight
  for (uint8_t i = 0; i < 8; i++) {
    rs485_send_byte(BMS_SEARCH_QUERY_TABLE[addr_index][i]);
    pcs_mirror_push(BMS_SEARCH_QUERY_TABLE[addr_index][i]); // no-op in bridge mode
  }
}

static void bms_send_wakeup_query(uint8_t addr_index) {
  rs485_flush_rx();
  uart_rx_index = 0;
  gpio_bit_set(LED_BMS485_PORT, LED_BMS485_PIN); // poll in flight
  for (uint8_t i = 0; i < 8; i++) {
    rs485_send_byte(BMS_WAKEUP_QUERY_TABLE[addr_index][i]);
    pcs_mirror_push(BMS_WAKEUP_QUERY_TABLE[addr_index][i]); // mirror for diagnostics
  }
}

// Non-blocking RS-485 BMS polling FSM step (mirror mode only; DIP3 bridge mode handles own)
static void bms_poll_step(uint32_t now) {
  if (pcs_bridge_mode) {
    if (bms_fsm_state != BMS_FSM_IDLE) {
      gpio_bit_reset(LED_BMS485_PORT, LED_BMS485_PIN);
      bms_fsm_state = BMS_FSM_IDLE;
    }
    return;
  }

  switch (bms_fsm_state) {
  case BMS_FSM_BOOT_SEARCH_SEND: {
    // Fast Plug & Play boot discovery (enabled unless fast_poll_enabled is explicitly false)
    if (!fast_poll_enabled) {
      bms_fsm_state = BMS_FSM_IDLE;
      break;
    }
    if (search_addr_index >= 16) {
      if (search_found_mask != 0) {
        pack_ever_seen_mask |= search_found_mask;
        fast_poll_mask = search_found_mask;
        for (uint8_t i = 0; i < 16; i++) {
          if (fast_poll_mask & (1 << i)) {
            current_addr_index = i;
            break;
          }
        }
        last_bms_finish = now;
        bms_fsm_state = BMS_FSM_IDLE;
        break;
      } else {
        // No packs answered yet (e.g. battery still turned off). Retry search after 2 s backoff.
        if (now - last_search_retry_ms >= 2000) {
          last_search_retry_ms = now;
          search_addr_index = 0;
        }
        break;
      }
    }
    bms_send_search_query(search_addr_index);
    bms_fsm_query_ms = now;
    bms_fsm_last_byte_ms = now;
    bms_fsm_state = BMS_FSM_BOOT_SEARCH_WAIT;
    break;
  }

  case BMS_FSM_BOOT_SEARCH_WAIT: {
    while (usart_flag_get(USART0, USART_FLAG_RBNE) != RESET) {
      uint8_t byte = (uint8_t)usart_data_receive(USART0);
      pcs_mirror_push(byte);
      if (uart_rx_index < sizeof(uart_rx_buffer)) {
        uart_rx_buffer[uart_rx_index++] = byte;
      } else {
        uart_rx_index = 0;
      }
      bms_fsm_last_byte_ms = now;
    }

    // Full 51-byte Search Device response (addr + 0x03 + 0x2E + 46 data + 2 CRC)
    if (uart_rx_index >= BMS_SEARCH_RESPONSE_LEN) {
      rs485_clear_errors();
      gpio_bit_reset(LED_BMS485_PORT, LED_BMS485_PIN);
      if (uart_rx_buffer[0] == (search_addr_index + 1) &&
          uart_rx_buffer[1] == 0x03 &&
          uart_rx_buffer[2] == 0x2E &&
          modbus_crc16(uart_rx_buffer, BMS_SEARCH_RESPONSE_LEN) == 0) {
        search_found_mask |= (1 << search_addr_index);
      }
      search_addr_index++;
      bms_fsm_state = BMS_FSM_BOOT_SEARCH_SEND;
      break;
    }

    // Partial response with inter-byte silence (>= 12 ms, BMS_RESP_GAP_MS)
    if (uart_rx_index >= 5 && (now - bms_fsm_last_byte_ms) >= BMS_RESP_GAP_MS) {
      rs485_clear_errors();
      gpio_bit_reset(LED_BMS485_PORT, LED_BMS485_PIN);
      uint16_t exp_len = (uint16_t)(5 + uart_rx_buffer[2]);
      if (uart_rx_buffer[0] == (search_addr_index + 1) &&
          uart_rx_buffer[1] == 0x03 &&
          uart_rx_index >= exp_len &&
          modbus_crc16(uart_rx_buffer, exp_len) == 0) {
        search_found_mask |= (1 << search_addr_index);
      }
      search_addr_index++;
      bms_fsm_state = BMS_FSM_BOOT_SEARCH_SEND;
      break;
    }

    // Silent empty address: no byte received within 80 ms -> fast skip!
    if (uart_rx_index == 0 && (now - bms_fsm_query_ms) >= BMS_SEARCH_TIMEOUT_MS) {
      rs485_clear_errors();
      gpio_bit_reset(LED_BMS485_PORT, LED_BMS485_PIN);
      search_addr_index++;
      bms_fsm_state = BMS_FSM_BOOT_SEARCH_SEND;
      break;
    }

    // Safety timeout for search (150 ms)
    if ((now - bms_fsm_query_ms) >= 150) {
      rs485_clear_errors();
      gpio_bit_reset(LED_BMS485_PORT, LED_BMS485_PIN);
      search_addr_index++;
      bms_fsm_state = BMS_FSM_BOOT_SEARCH_SEND;
      break;
    }
    break;
  }

  case BMS_FSM_IDLE: {
    if (now - last_bms_start >= BMS_POLL_PERIOD_MS && now - last_bms_finish >= BMS_POLL_GAP_MS) {
      last_bms_start = now;
      // Standby prevention during active balance sessions (charge phase only):
      // Periodically (every ~3 seconds) send FC06 round-robin across active packs
      // to keep Charge MOSFET alive/awake without disturbing micro-discharge phase.
      if ((bal_session_active || ((dip_applied_code & DIP_FORCED_BALANCE_MASK) != 0)) &&
          !bal_session_paused && !bal_swing_discharge_phase &&
          (now - last_wakeup_send_ms >= 3000)) {
        static uint8_t wakeup_addr_index = 0;
        uint16_t active_mask = (fast_poll_enabled && fast_poll_mask != 0)
                                   ? fast_poll_mask
                                   : ((pack_ever_seen_mask != 0) ? pack_ever_seen_mask : (uint16_t)(1U << current_addr_index));
        uint8_t target_idx = current_addr_index;
        for (uint8_t k = 0; k < 16; k++) {
          uint8_t cand = (uint8_t)((wakeup_addr_index + k) & 0x0F);
          if (active_mask & (1U << cand)) {
            target_idx = cand;
            wakeup_addr_index = (uint8_t)((cand + 1) & 0x0F);
            break;
          }
        }
        last_wakeup_send_ms = now;
        bms_send_wakeup_query(target_idx);
        bms_fsm_query_ms = now;
        bms_fsm_last_byte_ms = now;
        bms_fsm_state = BMS_FSM_WAIT_WAKEUP_RESP;
        break;
      }
      bms_send_query(current_addr_index);
      bms_fsm_query_ms = now;
      bms_fsm_last_byte_ms = now;
      bms_fsm_state = BMS_FSM_WAIT_RESP;
    }
    break;
  }

  case BMS_FSM_WAIT_WAKEUP_RESP: {
    while (usart_flag_get(USART0, USART_FLAG_RBNE) != RESET) {
      uint8_t byte = (uint8_t)usart_data_receive(USART0);
      pcs_mirror_push(byte);
      if (uart_rx_index < sizeof(uart_rx_buffer)) {
        uart_rx_buffer[uart_rx_index++] = byte;
      }
      bms_fsm_last_byte_ms = now;
    }
    // Modbus FC06 echo is 8 bytes; 5-byte exception finishes cleanly once gap or CRC confirms
    bool exc_done = (uart_rx_index == 5) && ((uart_rx_buffer[1] & 0x80U) != 0U) &&
                    (modbus_crc16(uart_rx_buffer, 5) == 0U ||
                     (now - bms_fsm_last_byte_ms) >= PCS_GAP_MS);
    if (uart_rx_index >= 8 || exc_done || ((now - bms_fsm_query_ms) >= 120)) {
      rs485_clear_errors();
      gpio_bit_reset(LED_BMS485_PORT, LED_BMS485_PIN);
      last_bms_finish = now;
      last_bms_start = now - BMS_POLL_PERIOD_MS;
      bms_fsm_state = BMS_FSM_IDLE;
      break;
    }
    break;
  }

  case BMS_FSM_WAIT_RESP: {
    while (usart_flag_get(USART0, USART_FLAG_RBNE) != RESET) {
      uint8_t byte = (uint8_t)usart_data_receive(USART0);
      pcs_mirror_push(byte);
      if (uart_rx_index < sizeof(uart_rx_buffer)) {
        uart_rx_buffer[uart_rx_index++] = byte;
      } else {
        uart_rx_index = 0; // overflow
      }
      bms_fsm_last_byte_ms = now;
    }

    // Complete expected response (83 bytes = 0x4E data bytes + 5)
    if (uart_rx_index >= BMS_RESPONSE_LEN) {
      rs485_clear_errors();
      gpio_bit_reset(LED_BMS485_PORT, LED_BMS485_PIN);
      if (bms_parse_response(current_addr_index + 1)) {
        last_bms_response_ms = now;
        if (fast_poll_enabled && bg_probe_in_flight) {
          fast_poll_mask |= (1 << current_addr_index);
          pack_ever_seen_mask |= (1 << current_addr_index);
        }
      }
      bms_advance_poll_address(now);
      last_bms_finish = now;
      bms_fsm_state = BMS_FSM_IDLE;
      break;
    }

    // Partial response followed by inter-byte gap (e.g. 61 B Deye inverter window
    // or 5 B Modbus exception 0x83 Slave Device Busy during active balancing)
    if (uart_rx_index >= 5 && (now - bms_fsm_last_byte_ms) >= BMS_RESP_GAP_MS) {
      rs485_clear_errors();
      gpio_bit_reset(LED_BMS485_PORT, LED_BMS485_PIN);
      if (bms_parse_response(current_addr_index + 1)) {
        last_bms_response_ms = now;
        if (fast_poll_enabled && bg_probe_in_flight) {
          fast_poll_mask |= (1 << current_addr_index);
          pack_ever_seen_mask |= (1 << current_addr_index);
        }
      } else if (bms_is_valid_exception(current_addr_index + 1)) {
        // Pack answered with valid CRC Modbus exception (e.g. 0x06 Busy): keep alive in sweep
        last_bms_response_ms = now;
        sweep_seen_mask |= (1U << current_addr_index);
      }
      bms_advance_poll_address(now);
      last_bms_finish = now;
      bms_fsm_state = BMS_FSM_IDLE;
      break;
    }

    // Empty address in bg_probe times out fast (80 ms); known pack gets full BMS_TIMEOUT_MS (600 ms)
    uint32_t wait_timeout_ms = bg_probe_in_flight ? BMS_SEARCH_TIMEOUT_MS : BMS_TIMEOUT_MS;
    if (uart_rx_index == 0 && (now - bms_fsm_query_ms) >= wait_timeout_ms) {
      rs485_clear_errors();
      gpio_bit_reset(LED_BMS485_PORT, LED_BMS485_PIN);
      bms_advance_poll_address(now);
      last_bms_finish = now;
      bms_fsm_state = BMS_FSM_IDLE;
      break;
    }

    // Hard cap from query start (900 ms)
    if ((now - bms_fsm_query_ms) >= 900) {
      rs485_clear_errors();
      gpio_bit_reset(LED_BMS485_PORT, LED_BMS485_PIN);
      bms_advance_poll_address(now);
      last_bms_finish = now;
      bms_fsm_state = BMS_FSM_IDLE;
      break;
    }
    break;
  }

  default:
    bms_fsm_state = BMS_FSM_IDLE;
    break;
  }
}

static bool bms_is_valid_exception(uint8_t expected_addr) {
  if (expected_addr < 1 || expected_addr > 16)
    return false;
  if (uart_rx_index != 5)
    return false;
  if (uart_rx_buffer[0] != expected_addr || (uart_rx_buffer[1] & 0x80) == 0)
    return false;
  uint16_t received_crc = ((uint16_t)uart_rx_buffer[4] << 8) | uart_rx_buffer[3];
  uint16_t calculated_crc = modbus_crc16((uint8_t *)uart_rx_buffer, 3);
  return (received_crc == calculated_crc);
}

static bool bms_parse_response(uint8_t expected_addr) {
  if (expected_addr < 1 || expected_addr > 16)
    return false; // not one of our pack addresses (bridge forwards anything)
  if (uart_rx_index < 5)
    return false;
  if (uart_rx_buffer[0] != expected_addr || uart_rx_buffer[1] != 0x03)
    return false;
  // Byte count: our own window is 0x4E (39 regs, 83 B); a bridged inverter
  // frame (Deye) asks 0x38 (28 regs, 61 B). Other windows (e.g. reg 0x50)
  // are not ours — they stay transparent and are never aggregated.
  uint16_t data_bytes = uart_rx_buffer[2];
  if (data_bytes != 0x4E && data_bytes != 0x38)
    return false;
  uint16_t frame_len = (uint16_t)(5 + data_bytes);
  if (uart_rx_index < frame_len)
    return false;

  uint16_t received_crc = (uart_rx_buffer[frame_len - 1] << 8) |
                          uart_rx_buffer[frame_len - 2];
  uint16_t calculated_crc =
      modbus_crc16((uint8_t *)uart_rx_buffer, frame_len - 2);
  if (received_crc != calculated_crc)
    return false;

  uint16_t raw_voltage = (uart_rx_buffer[3] << 8) | uart_rx_buffer[4];
  int16_t raw_current = (int16_t)((uart_rx_buffer[5] << 8) | uart_rx_buffer[6]);
  // P1.1 (22.10.2026): офсети за PDF V01.01 — SOC = рег 0024, SOH = рег 0023.
  // Кулонометр Vision (рег 24) ненадійний/зависає; CAN-SOC (0x355) та UV-захист (0x359)
  // базуються виключно на фізичних вимірах напруги комірок.
  uint16_t raw_soh = (uart_rx_buffer[49] << 8) | uart_rx_buffer[50];
  uint16_t raw_soc = (uart_rx_buffer[51] << 8) | uart_rx_buffer[52];

  if (raw_voltage > 0) {
    if (raw_voltage > agg_max_pack_v)
      agg_max_pack_v = raw_voltage;
    if (raw_voltage < agg_min_pack_v)
      agg_min_pack_v = raw_voltage;
  }

  uint16_t pack_max_cell_mv = 0;
  uint16_t pack_min_cell_mv = 0xFFFF;
  for (uint8_t cell = 0; cell < 15; cell++) {
    uint16_t cell_mv = ((uint16_t)uart_rx_buffer[7 + cell * 2] << 8) |
                       uart_rx_buffer[8 + cell * 2];
    if (cell_mv > pack_max_cell_mv)
      pack_max_cell_mv = cell_mv;
    if (cell_mv > agg_max_cell_mv)
      agg_max_cell_mv = cell_mv;
    if (cell_mv > 0 && cell_mv < pack_min_cell_mv)
      pack_min_cell_mv = cell_mv;
    if (cell_mv > 0 && cell_mv < agg_min_cell_mv)
      agg_min_cell_mv = cell_mv;
  }

  // Multi-sensor temperature tracking:
  // Reg 18 (bytes 39..40) = Temp PCB (MOSFET heatsink, normal up to 90 °C);
  // Reg 19 (bytes 41..42) = Temp Ambient/Avg; Reg 20 (bytes 43..44) = Temp MAX;
  // Regs 33..34 (bytes 69..72 in 39-reg frame) = 4 signed cell NTC probes Temp01..Temp04.
  // Keep MOSFET PCB heat strictly separated from LiFePO4 cell temps to avoid false 42/55 °C cell OT cuts.
  int16_t t_pcb = (int16_t)((uart_rx_buffer[39] << 8) | uart_rx_buffer[40]);
  int16_t t_amb = (int16_t)((uart_rx_buffer[41] << 8) | uart_rx_buffer[42]);
  int16_t t_cell_max = (int16_t)((uart_rx_buffer[43] << 8) | uart_rx_buffer[44]);

  float pack_t_max = -1000.0f;
  float pack_t_min = 1000.0f;
  if (t_cell_max >= -40 && t_cell_max <= 120) {
    pack_t_max = (float)t_cell_max;
    pack_t_min = (float)t_cell_max;
  }
  if (t_amb >= -40 && t_amb <= 120) {
    if (pack_t_max < -500.0f || (float)t_amb > pack_t_max) pack_t_max = (float)t_amb;
    if (pack_t_min > 500.0f || (float)t_amb < pack_t_min) pack_t_min = (float)t_amb;
  }
  if (data_bytes >= 70) {
    for (uint8_t k = 0; k < 4; k++) {
      int8_t ts = (int8_t)uart_rx_buffer[69 + k];
      if (ts >= -40 && ts <= 120 &&
          (ts != 0 || uart_rx_buffer[69] != 0 || uart_rx_buffer[70] != 0)) {
        if (pack_t_max < -500.0f || (float)ts > pack_t_max) pack_t_max = (float)ts;
        if (pack_t_min > 500.0f || (float)ts < pack_t_min) pack_t_min = (float)ts;
      }
    }
  }
  if (pack_t_max < -500.0f) {
    pack_t_max = BATTERY_TEMP_DEFAULT;
    pack_t_min = BATTERY_TEMP_DEFAULT;
  }
  if (pack_t_max > agg_temp_max)
    agg_temp_max = pack_t_max;
  if (pack_t_min < agg_temp_min)
    agg_temp_min = pack_t_min;
  bool pcb_temp_valid = (t_pcb >= -40 && t_pcb <= 125);

  // Status, Warning, Protection (regs 25..27, bytes 53..58): present in both
  // accepted windows (data_bytes >= 56). Error (reg 28, bytes 59..60) exists
  // only in the full 39-reg window — the 28-reg inverter window ends at reg 27.
  uint16_t reg_status  = ((uint16_t)uart_rx_buffer[53] << 8) | uart_rx_buffer[54];
  uint16_t reg_warning = ((uint16_t)uart_rx_buffer[55] << 8) | uart_rx_buffer[56];
  uint16_t reg_protect = ((uint16_t)uart_rx_buffer[57] << 8) | uart_rx_buffer[58];
  uint16_t reg_error   = 0;
  if (data_bytes >= 58)
    reg_error = ((uint16_t)uart_rx_buffer[59] << 8) | uart_rx_buffer[60];
  if (data_bytes >= 78) {
    uint16_t reg_balance = ((uint16_t)uart_rx_buffer[79] << 8) | uart_rx_buffer[80];
    sweep_balance_mask |= reg_balance;
  }

  uint8_t pack_idx = expected_addr - 1;

  // Latch per-pack hardware Cell OV until cell voltage relaxes below BMS release threshold (3.42V)
  // OR until discharge current starts flowing (raw_current < -200, i.e. < -2.0 A) with cell < 3.55V:
  if (((reg_protect & 0x0002) && pack_max_cell_mv >= CELL_PHYSICAL_OV_CONFIRM_MV) ||
      pack_max_cell_mv >= 3650) {
    pack_ov_protect_latched[pack_idx] = true;
  } else if (pack_ov_protect_latched[pack_idx]) {
    if (pack_max_cell_mv <= CELL_OV_RELEASE_BMS_MV) {
      pack_ov_protect_latched[pack_idx] = false;
    } else if (raw_current < -200 && pack_max_cell_mv < CELL_PHYSICAL_OV_WARN_CONFIRM_MV) {
      // Discharge-triggered release: BMS hardware closes FET on discharge; release latch proactively
      pack_ov_protect_latched[pack_idx] = false;
    }
  }

  // Cross-validate with physical measurements to reject transient Boot Latch flags (Q17):
  // Confirmation uses physical threshold CELL_PHYSICAL_OV_CONFIRM_MV (3600 mV), NOT calc_charge_stop_mv,
  // so that activating the 90% software taper profile never generates false emergency cell OV alarms.
  // In Pylontech/Deye protocol, Cell OV / Pack OV Protect are fatal trip conditions that shut down
  // EPS/backup inverter output. Charge cutoff is cleanly and safely handled via CCL=0 and 0x35C flags (0x80=0).
  // Therefore, cell/pack OV is reported in CAN alarm, and only promoted to fatal protect
  // if confirmed emergency overvoltage (>= 3650 mV absolute limit) is breached across the bank.
  bool ov_alarm = ((reg_protect & 0x0002) && pack_max_cell_mv >= CELL_PHYSICAL_OV_CONFIRM_MV) ||
                  ((reg_warning & 0x0002) && pack_max_cell_mv >= CELL_PHYSICAL_OV_WARN_CONFIRM_MV);
  bool ov_protect = (pack_max_cell_mv >= 3650);
  bool mod_ov_protect = ((reg_protect & 0x0001) && raw_voltage >= 5500);
  if (ov_alarm) {
    sweep_alarm_b2 |= (CAN_PROT_CELL_OV | CAN_PROT_PACK_OV);
    sweep_dy_a4 |= (0x01U | 0x04U); // T5: Cell HV | Module HV
  }
  if (ov_protect) {
    sweep_protect_b0 |= (CAN_PROT_CELL_OV | CAN_PROT_PACK_OV);
    sweep_dy_p0 |= (0x01U | 0x04U); // T1: Cell OV | Module OV
  } else if (mod_ov_protect) {
    sweep_protect_b0 |= CAN_PROT_PACK_OV;
    sweep_dy_p0 |= 0x04U; // T1: Module OV
  }

  // Cell UV Protect (0x359): triggers proactively at <= 2750 mV (ahead of BMS 2500 mV)
  // or if confirmed by BMS hardware alarm:
  if (pack_min_cell_mv <= CELL_DISCHARGE_STOP_MV ||
      ((reg_protect & 0x0008) && pack_min_cell_mv <= CELL_UV_WARN_MV)) {
    sweep_protect_b0 |= CAN_PROT_CELL_UV;
    sweep_dy_p0 |= 0x02U; // T1: Cell UV
  }
  if ((reg_protect & 0x0004) && raw_voltage <= 4320) {
    sweep_protect_b0 |= CAN_PROT_CELL_UV;
    sweep_dy_p0 |= 0x08U; // T1: Module UV
  }
  if ((reg_protect & 0x0300) || pack_t_max >= TEMP_DISCHARGE_MAX_C)
    sweep_protect_b0 |= CAN_PROT_OT;
  if (reg_protect & 0x0100)
    sweep_dy_p0 |= 0x40U; // T1: Charge OT
  if ((reg_protect & 0x0200) || pack_t_max >= TEMP_DISCHARGE_MAX_C)
    sweep_dy_p1 |= 0x10U; // T2: Discharge OT
  // System-level UT protection stops both charge and discharge in Deye; trigger only if battery
  // is under the physical discharge limit (-20°C) or BMS asserts protection (software <+2C cold inhibit uses CCL=0 only):
  if ((reg_protect & 0x0C00) || pack_t_min <= TEMP_DISCHARGE_MIN_C)
    sweep_protect_b0 |= CAN_PROT_UT;
  if (reg_protect & 0x0400)
    sweep_dy_p0 |= 0x80U; // T1: Charge UT (BMS hardware)
  if ((reg_protect & 0x0800) || pack_t_min <= TEMP_DISCHARGE_MIN_C)
    sweep_dy_p1 |= 0x20U; // T2: Discharge UT
  if (reg_protect & 0x0020) {
    sweep_protect_b0 |= CAN_PROT_DISCHARGE_OC;
    sweep_dy_p0 |= 0x20U; // T1: Discharge OC
  }

  if (reg_protect & 0x0010) {
    sweep_protect_b1 |= CAN_PROT_CHARGE_OC;
    sweep_dy_p0 |= 0x10U; // T1: Charge OC
  }

  // MOS Over-Temperature Protect (reg 27 bit 0x0080 or Temp PCB >= 85°C ahead of 90°C BMS warn)
  if ((reg_protect & 0x0080) || (pcb_temp_valid && t_pcb >= (int16_t)TEMP_PCB_PROTECT_C)) {
    sweep_mos_ot_protect = true;
    sweep_protect_b0 |= CAN_PROT_OT;
    sweep_alarm_b2 |= CAN_PROT_OT;
    sweep_dy_p1 |= 0x04U; // T2: MOS OT
    sweep_dy_a5 |= 0x04U; // T6: MOS HT Alarm
  } else if ((reg_warning & 0x0080) || (pcb_temp_valid && t_pcb >= (int16_t)TEMP_PCB_WARN_C)) {
    sweep_alarm_b2 |= CAN_PROT_OT;
    sweep_dy_a5 |= 0x04U; // T6: MOS HT Alarm
  }

  // Hardware fatal error (reg_protect & 0x6000 is Short Circuit 0x2000 | Reverse 0x4000, reg_error != 0).
  // Note: reg_status bit 2 (0x0004) is merely a summary bit that BMS is in protect mode (e.g. charge cut off).
  // We do NOT treat routine charge protect as fatal SYSTEM_ERROR so inverter EPS backup power is never dropped!
  if (reg_protect & 0x6000) {
    sweep_sc_protect = true;
    sweep_protect_b1 |= CAN_PROT_SYSTEM_ERROR;
    if (reg_protect & 0x2000)
      sweep_dy_p2 |= 0x08U; // T3: AFE-SCD Short Circuit
    if (reg_protect & 0x4000)
      sweep_dy_e6 |= 0x08U; // T7: Charge Inversed / Reverse
  }
  if (reg_error != 0) {
    sweep_protect_b1 |= CAN_PROT_SYSTEM_ERROR;
    if (reg_error & 0x0001)
      sweep_dy_p3 |= 0x01U; // T4: Cell voltage sampling fail
    if (reg_error & 0x0002)
      sweep_dy_p3 |= 0x10U; // T4: Temperature sampling fail
    if ((reg_error & 0x0004) || (reg_error & ~0x0017U))
      sweep_dy_p3 |= 0x08U; // T4: Current sensor / AFE comm fail
    if (reg_error & 0x0010) {
      sweep_dy_p1 |= 0x01U; // T2: Cell Voltage Over Difference
      sweep_dy_a5 |= 0x01U; // T6: Cell Voltage High Difference
    }
  }

  // Mirror confirmed warnings into CAN alarms:
  // Cell UV Warning (0x359): proactive warning <= 2900 mV (ahead of BMS 2800 mV)
  if (pack_min_cell_mv <= CELL_UV_WARN_MV ||
      ((reg_warning & 0x0008) && pack_min_cell_mv <= CELL_UV_WARN_MV)) {
    sweep_alarm_b2 |= CAN_PROT_CELL_UV;
    sweep_dy_a4 |= 0x02U; // T5: Cell LV
  }
  if ((reg_warning & 0x0001) && raw_voltage >= 5400) {
    sweep_alarm_b2 |= CAN_PROT_PACK_OV;
    sweep_dy_a4 |= 0x04U; // T5: Module HV
  }
  if ((reg_warning & 0x0004) && raw_voltage <= 4400) {
    sweep_alarm_b2 |= CAN_PROT_CELL_UV;
    sweep_dy_a4 |= 0x08U; // T5: Module LV
  }
  if ((reg_warning & 0x0300) || pack_t_max >= TEMP_CHARGE_DERATE_C)
    sweep_alarm_b2 |= CAN_PROT_OT;
  if ((reg_warning & 0x0100) || pack_t_max >= TEMP_CHARGE_DERATE_C)
    sweep_dy_a4 |= 0x40U; // T5: Charge HT
  if (reg_warning & 0x0200)
    sweep_dy_a5 |= 0x20U; // T6: Discharge HT
  if ((reg_warning & 0x0C00) || pack_t_min <= (TEMP_DISCHARGE_MIN_C + 5.0f))
    sweep_alarm_b2 |= CAN_PROT_UT;
  if (reg_warning & 0x0400)
    sweep_dy_a4 |= 0x80U; // T5: Charge LT
  if ((reg_warning & 0x0800) || pack_t_min <= (TEMP_DISCHARGE_MIN_C + 5.0f))
    sweep_dy_a5 |= 0x40U; // T6: Discharge LT
  if (reg_warning & 0x0020) {
    sweep_alarm_b2 |= CAN_PROT_DISCHARGE_OC;
    sweep_dy_a4 |= 0x20U; // T5: Discharge HC
  }
  if (reg_warning & 0x0010) {
    sweep_alarm_b3 |= CAN_PROT_CHARGE_OC;
    sweep_dy_a4 |= 0x10U; // T5: Charge HC
  }

  // Reg 26 bit 0x1000: Low Capacity Warning (<= 5% remaining capacity)
  // Cross-validate against physical min cell voltage to ignore stuck BMS coulomb counters.
  if ((reg_warning & 0x1000) && pack_min_cell_mv <= CELL_LOW_CAP_WARN_CONFIRM_MV) {
    sweep_low_capacity_warn = true;
  }

  bool dup = (sweep_seen_mask & (1 << (expected_addr - 1))) != 0;
  sweep_seen_mask |= (1 << (expected_addr - 1));

  // Exclude pack from charge capability if active charge protection/faults latched:
  // 0x0001 (Pack OV), 0x0002 (Cell OV), 0x0010 (Charge OC), 0x0080 (MOS OT), 0x0100 (Charge OT),
  // 0x0400 (Charge UT), 0x1000 (Low cap / Standby latch: charge MOSFET open), 0x2000 (SC), 0x4000 (Reverse).
  // During active balance session: 0x1000 (Standby latch) is ignored for capacity scaling to allow
  // trickle balance currents and wakeup commands without zeroing out CCL.
  // Also check per-pack cell max voltage >= 3600 mV or temp limits.
  bool pack_charge_ok = true;
  // Hardware protective fault mask (0x6593): Pack OV (0x0001), Cell OV (0x0002), Charge OC (0x0010),
  // MOS OT (0x0080), Charge OT (0x0100), Charge UT (0x0400), Short Circuit (0x2000), Reverse (0x4000).
  uint16_t charge_protect_mask = 0x6593;
  if (reg_protect & charge_protect_mask)
    pack_charge_ok = false;
  // 0x1000 is Standby / Full Latch: treated as charge inhibit ONLY when cell is near full
  // (>= 3520 mV in 54.0V mode, >= 3480 mV in 53.2V Victron mode, or >= 3380 mV in 51.0V Float mode).
  // Must stay above LiFePO4 resting OCV plateau (~3.33 V) to avoid charge deadlock at 70-85% SOC.
  uint16_t standby_cell_thresh_mv =
      dip_is_float_profile(dip_applied_code)
          ? 3380
          : (dip_is_victron_profile(dip_applied_code) ? 3480 : 3520);
  bool is_bal = bal_session_active || ((dip_applied_code & DIP_FORCED_BALANCE_MASK) != 0);
  bool standby_zero_current = ((reg_status & 0x0001U) == 0U) &&
                              (raw_current >= -50 && raw_current <= 50);
  if (!is_bal && pack_max_cell_mv >= standby_cell_thresh_mv &&
      (((reg_protect & 0x1000U) && raw_current > -500) || standby_zero_current))
    pack_charge_ok = false;
  if (pack_ov_protect_latched[pack_idx])
    pack_charge_ok = false;
  if (pack_max_cell_mv >= CELL_PHYSICAL_OV_CONFIRM_MV)
    pack_charge_ok = false;
  if (pack_t_min < TEMP_CHARGE_MIN_C || pack_t_max >= TEMP_CHARGE_MAX_C ||
      (pcb_temp_valid && t_pcb >= 90))
    pack_charge_ok = false;
  if (reg_error != 0)
    pack_charge_ok = false;

  // Exclude pack from discharge capability if active discharge protection/faults latched:
  // 0x0004 (Pack UV), 0x0008 (Cell UV), 0x0020 (Discharge OC), 0x0080 (MOS OT), 0x0200 (Discharge OT),
  // 0x0800 (Discharge UT), 0x2000 (Short Circuit), 0x4000 (Reverse).
  bool pack_discharge_ok = true;
  if (reg_protect & 0x6AAC)
    pack_discharge_ok = false;
  if (pack_min_cell_mv <= CELL_DISCHARGE_STOP_MV)
    pack_discharge_ok = false;
  if (pack_t_min <= TEMP_DISCHARGE_MIN_C || pack_t_max >= TEMP_DISCHARGE_MAX_C ||
      (pcb_temp_valid && t_pcb >= 90))
    pack_discharge_ok = false;
  if (reg_error != 0)
    pack_discharge_ok = false;

  // Hardware fatal error or emergency pack protection (0x6FBC: adds discharge protections OC/OT/UT/UV
  // alongside charge OC/OT/UT, MOS OT, Pack OV, SC, Reverse; routine 0x0002 Cell OV & 0x1000 Standby stay excluded).
  bool pack_phys_emerg = (pack_max_cell_mv >= 3650U) ||
                         (pack_min_cell_mv != 0xFFFFU && pack_min_cell_mv <= CELL_DISCHARGE_STOP_MV);
  bool pack_prot = ((reg_protect & 0x6FBCU) != 0U) || (reg_error != 0U) || pack_phys_emerg;
  if (pack_prot) {
    sweep_any_pack_protect = true;
  }
  // Detect pack charge protection/inhibition for bank asymmetry current clamping:
  // If ANY pack in the bank has closed its charge FET due to OV (0x0001, 0x0002), OC (0x0010),
  // MOS OT (0x0080), OT (0x0100), UT (0x0400) or error, remaining packs must not absorb full bank current.
  if (!pack_charge_ok || (reg_protect & 0x0593) || (reg_error != 0) || pack_ov_protect_latched[pack_idx]) {
    sweep_charge_asymmetry_clamp = true;
  }

  // Feed the sums once per address per sweep: in bridge mode the inverter may
  // repeat an address and would bias the averages toward it. Cells/temps and
  // the |= latches above stay idempotent, so only the sums are gated.
  uint8_t soh_val = ((raw_soh & 0xFFU) <= 100U) ? (uint8_t)(raw_soh & 0xFFU) : BATTERY_SOH_DEFAULT;
  if (!dup) {
    agg_voltage_sum += raw_voltage / 100.0f;
    agg_current_sum += raw_current / 100.0f;
    agg_soh_sum += soh_val;
    if (raw_soc <= 100) {
      agg_soc_sum += raw_soc;
      agg_soc_count++;
    }
    agg_count++;
    if (pack_charge_ok)
      agg_charge_capable_count++;
    if (pack_discharge_ok)
      agg_discharge_capable_count++;
  }

  PackTelemetry *pt = &pack_telem[pack_idx];
  pt->online = true;
  pt->protect_active = pack_prot;
  pt->charge_ok = pack_charge_ok;
  pt->discharge_ok = pack_discharge_ok;
  pt->voltage_10mv = raw_voltage;
  pt->current_10ma = raw_current;
  pt->soc = (raw_soc <= 100U) ? (uint8_t)raw_soc : bms_soc;
  pt->soh = soh_val;
  pt->cell_max_mv = pack_max_cell_mv;
  pt->cell_min_mv = (pack_min_cell_mv != 0xFFFFU) ? pack_min_cell_mv : 0U;
  pt->temp_max_01c = round_to_i16(pack_t_max * 10.0f);
  pt->temp_min_01c = round_to_i16(pack_t_min * 10.0f);
  if (data_bytes >= 64U) {
    // Reg 29..30 (bytes 61..64): 32-bit cycle count, hi-first
    pt->cycles = (uint16_t)(((uint16_t)uart_rx_buffer[63] << 8) | uart_rx_buffer[64]);
  }
  if (data_bytes >= 76U) {
    uint16_t dcap = ((uint16_t)uart_rx_buffer[77] << 8) | uart_rx_buffer[78];
    pt->designed_cap_01ah = (dcap > 0U && dcap <= 20000U) ? dcap : 1000U;
  } else if (pt->designed_cap_01ah == 0U) {
    pt->designed_cap_01ah = 1000U;
  }

  return true;
}

static uint16_t calculate_charge_limit(uint8_t pack_count) {
  // All packs in Standby or disconnected: return 0 A immediately
  if (pack_count == 0) {
    return 0;
  }

  uint32_t per_pack_x10 = profile_charge_current_per_pack_x10;
  bool is_bal = bal_session_active || ((dip_applied_code & DIP_FORCED_BALANCE_MASK) != 0);
  uint16_t fine_hold_mv =
      dip_is_float_profile(dip_applied_code)
          ? 3440
          : (dip_is_victron_profile(dip_applied_code) ? 3500 : BAL_HOLD_FINE_CELL_MV);
  // Balance/manual top-off phase: cap at 2.0 A per pack (or 5.0 A / 2.0 A during float hold)
  // so passive balancing gets hours of gentle CV time instead of a rushed stop at the threshold.
  if (is_bal) {
    if (bal_float_hold || ((dip_applied_code & DIP_FORCED_BALANCE_MASK) != 0)) {
      uint32_t hold_cap_x10 = (agg_max_cell_mv >= fine_hold_mv)
                                  ? BAL_HOLD_FINE_A_X10
                                  : BAL_HOLD_A_X10;
      if (per_pack_x10 > hold_cap_x10)
        per_pack_x10 = hold_cap_x10;
    } else if (bal_trickle && per_pack_x10 > BAL_TRICKLE_A_X10) {
      per_pack_x10 = BAL_TRICKLE_A_X10;
    }
  } else if (bal_trickle && per_pack_x10 > BAL_TRICKLE_A_X10) {
    per_pack_x10 = BAL_TRICKLE_A_X10;
  }
  uint32_t max_current_x10 = per_pack_x10 * pack_count;

  // Temperature cut-offs: LiFePO4 plating occurs below +2°C; over-temp at 55°C.
  // Hysteresis release: re-enable only when temp is within [+3°C .. 50°C] to prevent chattering.
  if (agg_temp_min < TEMP_CHARGE_MIN_C || agg_temp_max >= TEMP_CHARGE_MAX_C) {
    charge_temp_inhibit = true;
  } else if (charge_temp_inhibit) {
    if (agg_temp_min >= TEMP_CHARGE_MIN_REENABLE_C && agg_temp_max <= TEMP_CHARGE_MAX_REENABLE_C) {
      charge_temp_inhibit = false;
    }
  }

  // Multi-step BYD-style thermal derating status flag:
  // Active when coldest cell < 10°C or hottest cell >= 42°C.
  if (agg_temp_min < TEMP_CHARGE_COLD_DERATE_C || agg_temp_max >= TEMP_CHARGE_DERATE_C) {
    charge_temp_derate = true;
  } else if (charge_temp_derate && agg_temp_min >= TEMP_CHARGE_COLD_DERATE_REENABLE_C && agg_temp_max <= TEMP_CHARGE_DERATE_REENABLE_C) {
    charge_temp_derate = false;
  }

  // System error or over-current protection from 0x359
  if (can_protect_b1 & (CAN_PROT_CHARGE_OC | CAN_PROT_SYSTEM_ERROR)) {
    return 0;
  }

  // Cell voltage cut-off:
  // In a balance session, hard cutoff is pushed to CELL_EMERGENCY_OV_MV (3620 mV)
  // because float-hold voltage regulation (52.2 V) prevents cells from staying too high,
  // avoiding premature 0 A cutoffs that force Deye into Standby.
  uint16_t stop_mv = is_bal ? CELL_EMERGENCY_OV_MV : calc_charge_stop_mv;
  uint16_t reenable_mv = is_bal ? (CELL_EMERGENCY_OV_MV - 50) : calc_charge_reenable_mv;
  if (agg_max_cell_mv >= stop_mv) {
    charge_cell_ov_inhibit = true;
  } else if (charge_cell_ov_inhibit) {
    // Release on passive voltage drop below reenable threshold OR on significant discharge current:
    // DIP5=OFF uses 10.0 A so 1-3 A inverter hunting never toggles Charge <-> Discharge; DIP5=ON uses 2.0 A.
    float ov_release_a = (dip_applied_code & DIP_FORCED_BALANCE_MASK) ? 2.0f : 10.0f;
    bool discharge_release = bms_is_discharging(ov_release_a) && (agg_max_cell_mv < CELL_PHYSICAL_OV_WARN_CONFIRM_MV);
    if (agg_max_cell_mv < reenable_mv || discharge_release) {
      charge_cell_ov_inhibit = false;
    }
  }

  if (charge_temp_inhibit || charge_cell_ov_inhibit || pack_imbalance_inhibit) {
    return 0;
  }

  // Inter-pack voltage imbalance warning (> 1.50 V between parallel packs): derate 50%
  if (bank_pack_v_delta_10mv > PACK_V_DELTA_WARN_10MV) {
    max_current_x10 /= 2;
  }

  // Multi-step BYD-style thermal derating (always enforced, even during balance sessions):
  if (agg_temp_min < TEMP_CHARGE_COLD_DERATE_C) {
    // Zone +2°C .. < +10°C: 20% gentle warm-up current limit
    max_current_x10 = (max_current_x10 * 2) / 10;
  } else if (agg_temp_max >= TEMP_CHARGE_HOT_DERATE_C) {
    // Zone +50°C .. < +55°C: 10% critical trickle derating, capped to safe ceiling
    max_current_x10 /= 10;
    if (max_current_x10 > BANK_PROTECT_ASYMMETRY_CCL_X10) {
      max_current_x10 = BANK_PROTECT_ASYMMETRY_CCL_X10;
    }
  } else if (agg_temp_max >= TEMP_CHARGE_DERATE_C) {
    // Zone +42°C .. +50°C: 50% warm derating
    max_current_x10 /= 2;
  }

  // MOS Over-Temperature clamp: if heatsink >= 85°C (or BMS r27&0x80), clamp CCL to safe 5.0A ceiling
  if (bank_mos_ot_protect) {
    if (max_current_x10 > BANK_PROTECT_ASYMMETRY_CCL_X10) {
      max_current_x10 = BANK_PROTECT_ASYMMETRY_CCL_X10;
    }
  }

  // Bank charge protection asymmetry clamp:
  // If >= 1 pack in the bank is in charge protect (Cell OV, Pack OV, Temp, etc.)
  // OR has entered Standby, remaining packs must NEVER absorb full nominal current.
  // Dynamically scale current: 2.5 A per remaining pack, capped at safe ceiling (5.0 A total).
  if (bank_charge_asymmetry_clamp) {
    uint32_t asym_cap_x10 = (uint32_t)25 * pack_count; // 2.5 A per active pack
    if (asym_cap_x10 > BANK_PROTECT_ASYMMETRY_CCL_X10) {
      asym_cap_x10 = BANK_PROTECT_ASYMMETRY_CCL_X10;
    }
    if (max_current_x10 > asym_cap_x10) {
      max_current_x10 = asym_cap_x10;
    }
  }

  if (is_bal && (bal_float_hold || ((dip_applied_code & DIP_FORCED_BALANCE_MASK) != 0))) {
    // Total bank current ceiling during Float Hold balancing:
    // Cap at 5.0 A total (or 2.0 A total when fine hold is active)
    uint32_t bank_hold_ceiling_x10 = (agg_max_cell_mv >= fine_hold_mv)
                                        ? BAL_BANK_FINE_TOTAL_CCL_X10
                                        : BAL_BANK_MAX_TOTAL_CCL_X10;
    if (max_current_x10 > bank_hold_ceiling_x10) {
      max_current_x10 = bank_hold_ceiling_x10;
    }
    return (uint16_t)max_current_x10;
  }

  // Soft Pre-taper: start smooth deceleration at 3.420 V before steep LiFePO4 knee and KEEP cap active
  // into the linear taper window (>= calc_taper_start_mv) so CCL never jumps 10x back to 50 A/pack.
  if (agg_max_cell_mv >= BAL_PRE_TAPER_CELL_MV) {
    uint32_t pre_taper_cap_x10 = (uint32_t)50 * pack_count; // cap at 5.0 A per pack
    if (max_current_x10 > pre_taper_cap_x10) {
      max_current_x10 = pre_taper_cap_x10;
    }
  }

  if (agg_max_cell_mv <= calc_taper_start_mv)
    return (uint16_t)max_current_x10;

  if (agg_max_cell_mv >= calc_charge_stop_mv)
    return 0;

  // Damped linear taper with minimum maintenance floor (min(3.0 A, max_current_x10)) to prevent cycling without exceeding safety ceiling
  uint32_t calculated_taper = (uint32_t)(max_current_x10 *
                                         (calc_charge_stop_mv - agg_max_cell_mv) /
                                         (calc_charge_stop_mv - calc_taper_start_mv));
  uint32_t floor_current_x10 = (max_current_x10 < 30U) ? max_current_x10 : 30U;
  if (calculated_taper < floor_current_x10) {
    calculated_taper = floor_current_x10;
  }
  return (uint16_t)calculated_taper;
}

static uint16_t calculate_discharge_limit(uint8_t pack_count) {
  uint32_t max_current_x10 =
      (uint32_t)DISCHARGE_CURRENT_LIMIT_PER_PACK_X10 * pack_count;

  if (agg_min_cell_mv == 0xFFFF)
    return 0;

  // Temperature cut-offs for discharge (-20°C .. +60°C) with hysteresis
  if (agg_temp_min <= TEMP_DISCHARGE_MIN_C || agg_temp_max >= TEMP_DISCHARGE_MAX_C) {
    discharge_temp_inhibit = true;
  } else if (discharge_temp_inhibit) {
    if (agg_temp_min >= TEMP_DISCHARGE_MIN_REENABLE_C && agg_temp_max <= TEMP_DISCHARGE_MAX_REENABLE_C) {
      discharge_temp_inhibit = false;
    }
  }

  // System error or short circuit protection: immediate discharge cutoff
  if (bank_sc_protect || (can_protect_b1 & CAN_PROT_SYSTEM_ERROR)) {
    return 0;
  }

  // Cell voltage cut-off: soft cut <= 2750 mV (ahead of BMS 2500 mV), re-enable >= 3000 mV (Vision HMI Release)
  if (agg_min_cell_mv <= CELL_DISCHARGE_STOP_MV) {
    discharge_cell_uv_inhibit = true;
  } else if (discharge_cell_uv_inhibit) {
    if (agg_min_cell_mv >= CELL_DISCHARGE_REENABLE_MV) {
      discharge_cell_uv_inhibit = false;
    }
  }

  if (discharge_temp_inhibit || discharge_cell_uv_inhibit || pack_imbalance_inhibit) {
    return 0;
  }

  // Soft cut / Cell UV warning (<= 2900 mV): derate discharge current to 50%
  if (agg_min_cell_mv <= CELL_UV_WARN_MV) {
    max_current_x10 /= 2;
  }

  // MOS Over-Temperature clamp: if heatsink > 90°C, clamp DCL to safe 5.0A ceiling
  if (bank_mos_ot_protect) {
    if (max_current_x10 > 50) {
      max_current_x10 = 50;
    }
  }

  // Severe cell imbalance check (> 400 mV delta): derate to 50%
  if (agg_max_cell_mv > agg_min_cell_mv && (agg_max_cell_mv - agg_min_cell_mv) > CELL_MAX_DELTA_MV) {
    max_current_x10 /= 2;
  }

  // Inter-pack voltage imbalance warning (> 1.50 V between parallel packs): derate 50%
  if (bank_pack_v_delta_10mv > PACK_V_DELTA_WARN_10MV) {
    max_current_x10 /= 2;
  }

  return (uint16_t)max_current_x10;
}

// ===== Balance session engine (17.10.2026, updated 11.11.2026) =====
// DIP1 OFF, DIP2 OFF (Vision 54.0 V) / DIP2 ON (Victron 53.2 V): auto sessions
// open on cell-spread analysis: full thresholds + 2 A per pack cap.
// DIP1 ON, DIP2 OFF (Float 51.0 V): 2 A trickle from 3400 mV;
// adaptive Float Hold (52.2 V) runs at most once per 14 days (90 min cap).
// Sessions exit on spread convergence (<= 40 mV), BMS loss,
// sustained discharge (grid outage > 60 s -> Smart Pause up to 30 min), no progress or timeout.

static void balance_session_end(bool success, uint32_t cooldown_until) {
  bal_session_active = false;
  bal_session_forced = false;
  bal_session_paused = false;
  bal_trickle = false;
  bal_float_hold = false;
  bal_exit_streak = 0;
  bal_outage_start_ms = 0;
  if (success)
    bal_last_success_ms = millis();
  bal_cooldown_until_ms = cooldown_until;
}

static void balance_on_bms_lost(void) {
  if (bal_session_active || bal_session_paused)
    balance_session_end(false, millis() + BAL_COOLDOWN_OUTAGE_MS);
}

static void balance_hist_push(uint16_t spread, uint32_t now) {
  if (bal_last_hist_ms != 0 && (now - bal_last_hist_ms) < 3600000UL)
    return;
  bal_last_hist_ms = now;
  if (bal_hist_n < BAL_HIST_HOURS) {
    bal_hist_mv[bal_hist_n++] = spread;
  } else {
    memmove(&bal_hist_mv[0], &bal_hist_mv[1],
            (BAL_HIST_HOURS - 1) * sizeof(uint16_t));
    bal_hist_mv[BAL_HIST_HOURS - 1] = spread;
  }
}

// >=5 mV growth over 12 h == 10 mV/day -> anomaly regardless of the bucket.
static bool balance_trend_high(void) {
  if (bal_hist_n < 13)
    return false;
  return ((int32_t)bal_hist_mv[bal_hist_n - 1] -
          (int32_t)bal_hist_mv[bal_hist_n - 13]) >= BAL_TREND_DELTA_MV_12H;
}

static void balance_update(uint8_t packs) {
  bool manual = dip_is_float_profile(dip_applied_code);
  bool forced = (dip_applied_code & DIP_FORCED_BALANCE_MASK) != 0;
  uint32_t now = millis();
  bool have_cells = (agg_max_cell_mv != 0) && (agg_min_cell_mv != 0xFFFF) &&
                    (agg_max_cell_mv >= agg_min_cell_mv);
  uint16_t spread =
      have_cells ? (uint16_t)(agg_max_cell_mv - agg_min_cell_mv) : 0;

  if (have_cells)
    balance_hist_push(spread, now);

  // Saturate elapsed time since last success at BAL_INTERVAL_OK_MS (30 days)
  // so 49.7-day uint32_t millis() wraparound never resets a due interval.
  if ((now - bal_last_success_ms) > BAL_INTERVAL_OK_MS) {
    bal_last_success_ms = now - BAL_INTERVAL_OK_MS;
  }

  // DIP5 Forced Pulse Balancing Swing (PC6 / SW5):
  // When DIP5 is ON, engage forced pulse balancing bypassing auto timers/cooldowns.
  if (forced) {
    if (!bal_forced_prev) {
      bal_forced_prev = true;
      bal_session_forced = true;
      bal_session_start_ms = now;
      bal_swing_discharge_phase = false;
      bal_swing_phase_start_ms = now;
      bal_exit_streak = 0;
      bal_outage_start_ms = 0;
      bal_best_spread_mv = 0xFFFF;
      bal_last_improve_ms = now;
    }
    bal_session_active = true;
    bal_session_paused = false;
    bal_float_hold = true;
    bal_trickle = true;
  } else if (!forced && bal_forced_prev) {
    bal_forced_prev = false;
    bal_session_forced = false;
    bal_swing_discharge_phase = false;
    bal_swing_phase_start_ms = 0;
    balance_session_end(false, now + BAL_COOLDOWN_TRY_MS);
  }

  // DIP1 float profile transitions: switching 51.0 V ON aborts an active
  // auto session (unless forced by DIP5); leaving it returns behind a cooldown.
  if (!forced) {
    if (manual && !bal_manual_prev) {
      bal_session_active = false;
      bal_session_paused = false;
      bal_manual_prev = true;
    } else if (!manual && bal_manual_prev) {
      bal_session_active = false;
      bal_session_paused = false;
      bal_manual_prev = false;
      bal_cooldown_until_ms = now + BAL_COOLDOWN_TRY_MS;
    }
  }

  // Smart Pause & Resume handling: if an auto session was paused by a grid outage / discharge
  // or a pack hardware protect event, resume if conditions normalize within 30 min and SOC >= 85%;
  // otherwise abort cleanly. (Forced DIP5 clears bal_session_paused immediately above.)
  if (bal_session_paused) {
    if (bms_soc < BAL_PAUSE_MIN_SOC || (now - bal_pause_start_ms) >= BAL_PAUSE_MAX_MS) {
      balance_session_end(false, now + BAL_COOLDOWN_OUTAGE_MS);
    } else if (bms_current < BAL_START_I_MAX_A && !charge_cell_ov_inhibit && !charge_temp_inhibit && !bank_any_pack_protect) {
      uint32_t paused_dur = now - bal_pause_start_ms;
      bal_session_paused = false;
      bal_session_active = true;
      bal_session_start_ms += paused_dur;
      bal_last_improve_ms = now;
      bal_outage_start_ms = 0;
    }
  }

  if (bal_session_active) {
    // Active BMS Protect Mode (Status Protect / Hardware error):
    // For auto sessions: pause session if real protect event.
    // For forced balancing (DIP5 ON): do NOT pause on routine standby/protect status.
    if (!forced && bank_any_pack_protect) {
      bal_session_active = false;
      bal_session_paused = true;
      bal_pause_start_ms = now;
      bal_trickle = false;
      bal_float_hold = false;
      bal_outage_start_ms = 0;
      calc_taper_start_mv = profile_taper_start_mv;
      calc_charge_stop_mv = profile_charge_stop_mv;
      calc_charge_reenable_mv = profile_charge_reenable_mv;
      return;
    }

    // Sustained discharge (>= 60 s real time) = grid outage or heavy load -> Smart Pause (auto mode only).
    if (!forced && bms_current > BAL_OUTAGE_I_MIN_A) {
      if (bal_outage_start_ms == 0) {
        bal_outage_start_ms = now;
      } else if ((now - bal_outage_start_ms) >= BAL_OUTAGE_CONFIRM_MS) {
        bal_session_active = false;
        bal_session_paused = true;
        bal_pause_start_ms = now;
        bal_trickle = false;
        bal_float_hold = false;
        bal_outage_start_ms = 0;
        calc_taper_start_mv = profile_taper_start_mv;
        calc_charge_stop_mv = profile_charge_stop_mv;
        calc_charge_reenable_mv = profile_charge_reenable_mv;
        return;
      }
    } else {
      bal_outage_start_ms = 0;
    }

    if (forced) {
      bal_float_hold = true;
      bal_trickle = true;
      calc_taper_start_mv = CELL_TAPER_START_MV;
      calc_charge_stop_mv = CELL_CHARGE_STOP_MV;
      calc_charge_reenable_mv = CELL_CHARGE_REENABLE_MV;
      // In forced manual mode (DIP5 ON), maintain Float Hold 52.2 V continuously
      if (spread <= BAL_SPREAD_EXIT_MV) {
        if (bal_exit_streak < 255)
          bal_exit_streak++;
      } else {
        bal_exit_streak = 0;
      }
      return;
    }

    // Top-off phase: min cell reached ~90% -> 2 A per pack cap
    // (applied by calculate_charge_limit() through bal_trickle).
    bal_trickle = (agg_min_cell_mv != 0xFFFF) &&
                  (agg_min_cell_mv >= BAL_TRICKLE_CELL_MV);

    // Dynamic Float Hold: when max cell reaches 3.56 V, clamp requested voltage
    // to 52.2 V to prevent emergency cell OV while maintaining gentle balance current.
    // In DIP1 manual 90% mode: maintain Float Hold 52.2 V throughout the entire balance session.
    if (manual) {
      bal_float_hold = true;
      bal_trickle = true;
    } else {
      if (agg_max_cell_mv != 0 && agg_max_cell_mv >= BAL_HOLD_CELL_MV) {
        bal_float_hold = true;
      } else if (bal_float_hold && agg_max_cell_mv < BAL_HOLD_RELEASE_MV) {
        bal_float_hold = false;
      }
    }

    if (bal_trickle) {
      if (bal_best_spread_mv == 0xFFFF) {
        bal_best_spread_mv = spread;
        bal_last_improve_ms = now;
      } else if (spread < bal_best_spread_mv) {
        bal_best_spread_mv = spread;
        bal_last_improve_ms = now;
      } else if ((now - bal_last_improve_ms) >= BAL_NO_PROGRESS_MS) {
        // Balancing not helping (possible weak cell) -> back off.
        balance_session_end(false, now + BAL_COOLDOWN_TRY_MS);
        return;
      }
    }

    if (spread <= BAL_SPREAD_EXIT_MV) {
      if (++bal_exit_streak >= BAL_EXIT_STREAK) {
        balance_session_end(true, now);
        return;
      }
    } else {
      bal_exit_streak = 0;
    }

  // In-session duration limit:
  // In DIP1 Float mode (51.0 V): strict 90 min window prevents eternal 52.2V float if a weak pack cannot converge to 40mV.
  uint32_t session_max_ms = manual ? BAL_SESSION_DIP1_MAX_MS : BAL_SESSION_MAX_MS;
  uint32_t cooldown_fail_ms = manual ? (now + BAL_COOLDOWN_DIP1_MS) : (now + BAL_COOLDOWN_TRY_MS);
  if ((now - bal_session_start_ms) >= session_max_ms) {
    balance_session_end(false, cooldown_fail_ms);
    return;
  }

    // In-session thresholds: full-charge triple so the 54 V session is not
    // cut by the 90% profile stop; the existing 3600 mV OV inhibit stays
    // as the hard guard.
    calc_taper_start_mv = CELL_TAPER_START_MV;
    calc_charge_stop_mv = CELL_CHARGE_STOP_MV;
    calc_charge_reenable_mv = CELL_CHARGE_REENABLE_MV;
    return;
  }

  // Not in a session: active thresholds mirror the DIP profile.
  calc_taper_start_mv = profile_taper_start_mv;
  calc_charge_stop_mv = profile_charge_stop_mv;
  calc_charge_reenable_mv = profile_charge_reenable_mv;
  bal_trickle = manual && have_cells &&
                (agg_min_cell_mv >= BAL_TRICKLE_CELL_MV);

  if (!BAL_AUTO_ENABLED || bal_session_paused)
    return;
  if (!bms_data_valid)
    return;

  // Pack composition change (a pack was switched on/off) -> HIGH session due.
  if (bal_prev_packs != 0 && packs != bal_prev_packs)
    bal_last_success_ms = now - BAL_INTERVAL_HIGH_MS;
  bal_prev_packs = packs;

  if (bms_soc < BAL_MIN_SOC_START)
    return;
  if (bms_current >= BAL_START_I_MAX_A)
    return;
  if (charge_cell_ov_inhibit || charge_temp_inhibit || pack_imbalance_inhibit)
    return;
  if (agg_temp_min < BAL_TEMP_MIN_C || agg_temp_max > BAL_TEMP_MAX_C)
    return;
  if ((int32_t)(now - bal_cooldown_until_ms) < 0)
    return;

  // Severity: spread bucket + 12 h trend.
  // In DIP1 Float mode: balance sessions allowed at most once every 14 days so 51.0V is strictly respected!
  uint32_t interval;
  if (manual)
    interval = BAL_INTERVAL_DIP1_MS;
  else if ((spread >= BAL_SPREAD_HIGH_MV) || balance_trend_high())
    interval = BAL_INTERVAL_HIGH_MS;
  else if (spread >= BAL_SPREAD_MED_MV)
    interval = BAL_INTERVAL_MED_MS;
  else
    interval = BAL_INTERVAL_OK_MS;

  if ((now - bal_last_success_ms) < interval)
    return;

  // Already well balanced: renew the interval instead of burning a session.
  if (spread <= BAL_SPREAD_EXIT_MV) {
    bal_last_success_ms = now;
    return;
  }

  // Start a session.
  bal_session_active = true;
  bal_session_paused = false;
  bal_session_start_ms = now;
  bal_exit_streak = 0;
  bal_outage_start_ms = 0;
  bal_best_spread_mv = 0xFFFF;
  bal_last_improve_ms = now;
  if (manual) {
    bal_float_hold = true;
    bal_trickle = true;
  } else {
    bal_trickle = false;
    bal_float_hold = false;
  }
  calc_taper_start_mv = CELL_TAPER_START_MV;
  calc_charge_stop_mv = CELL_CHARGE_STOP_MV;
  calc_charge_reenable_mv = CELL_CHARGE_REENABLE_MV;
}

// LED1 (PC13):
// - Diagnostic fault blink codes (2..5 flashes + 1.4 s pause) when protection/warning is active:
//     2 blinks = Cell UV warning / cut-off
//     3 blinks = Temperature inhibit (cold/hot) or pack protection active (0x6FBC / r28)
//     4 blinks = Severe cell (>400 mV) or inter-pack (>3.0 V) voltage imbalance
//     5 blinks = BMS RS-485 communication lost
// - 1 Hz slow blink = active or paused balance session (auto or DIP5 pulse swing)
// - Solid ON = 51.0 V Float option (DIP1 ON when DIP2 OFF)
// - OFF = 54.0 V (Vision) / 53.2 V (Victron DIP2) normal operation.
static void balance_led_tick(uint32_t now) {
  static bool on = false;
  static uint32_t last_toggle = 0;
  static uint8_t blink_step = 0;

  uint8_t fault_blinks = 0;
  if (!bms_data_valid) {
    fault_blinks = 5;
  } else if (pack_imbalance_inhibit ||
             (bank_max_cell_mv > bank_min_cell_mv &&
              (bank_max_cell_mv - bank_min_cell_mv) > CELL_MAX_DELTA_MV)) {
    fault_blinks = 4;
  } else if (bank_any_pack_protect) {
    fault_blinks = 3;
  } else if (charge_temp_inhibit || discharge_temp_inhibit) {
    fault_blinks = 3;
  } else if (discharge_cell_uv_inhibit ||
             (bank_min_cell_mv != 0xFFFF && bank_min_cell_mv <= CELL_UV_WARN_MV)) {
    fault_blinks = 2;
  }

  if (fault_blinks > 0) {
    uint8_t total_steps = (uint8_t)(fault_blinks * 2);
    uint32_t wait_ms = (blink_step >= total_steps) ? 1400UL : 150UL;
    if ((now - last_toggle) >= wait_ms) {
      last_toggle = now;
      if (blink_step >= total_steps) {
        blink_step = 0;
      }
      if ((blink_step & 1) == 0) {
        gpio_bit_set(LED1_DEBUG_PORT, LED1_DEBUG_PIN);
        on = true;
      } else {
        gpio_bit_reset(LED1_DEBUG_PORT, LED1_DEBUG_PIN);
        on = false;
      }
      blink_step++;
    }
    return;
  }
  blink_step = 0;

  if ((dip_applied_code & DIP_FORCED_BALANCE_MASK) || bal_session_active || bal_session_paused) {
    if ((now - last_toggle) >= 500) {
      last_toggle = now;
      on = !on;
      if (on)
        gpio_bit_set(LED1_DEBUG_PORT, LED1_DEBUG_PIN);
      else
        gpio_bit_reset(LED1_DEBUG_PORT, LED1_DEBUG_PIN);
    }
    return;
  }
  if (dip_is_float_profile(dip_applied_code)) {
    gpio_bit_set(LED1_DEBUG_PORT, LED1_DEBUG_PIN);
    on = true;
    return;
  }
  if (on) {
    on = false;
    gpio_bit_reset(LED1_DEBUG_PORT, LED1_DEBUG_PIN);
  }
}

static void agg_reset(void) {
  agg_voltage_sum = 0.0f;
  agg_current_sum = 0.0f;
  agg_soh_sum = 0;
  agg_soc_sum = 0;
  agg_soc_count = 0;
  agg_temp_max = -1000.0f;
  agg_temp_min = 1000.0f;
  agg_count = 0;
  agg_charge_capable_count = 0;
  agg_discharge_capable_count = 0;
  agg_max_cell_mv = 0;
  agg_min_cell_mv = 0xFFFF;
  agg_max_pack_v = 0;
  agg_min_pack_v = 0xFFFF;
  sweep_any_pack_protect = false;
  sweep_charge_asymmetry_clamp = false;
  sweep_mos_ot_protect = false;
  sweep_sc_protect = false;
  sweep_low_capacity_warn = false;
}

static void bms_aggregate_data(void) {
  // Update pack presence with 6-miss debounce (Q21):
  // Tolerate up to ~5 s of BMS processing lag during hardware cell balancing without flapping bms_pack_count
  uint8_t active_pack_count = 0;
  uint16_t expected_mask = (fast_poll_enabled && fast_poll_mask != 0) ? fast_poll_mask : pack_ever_seen_mask;
  for (uint8_t i = 0; i < 16; i++) {
    if (sweep_seen_mask & (1 << i)) {
      pack_ever_seen_mask |= (1 << i);
      lost_pack_mask &= ~(1U << i);
      pack_miss_count[i] = 0;
      active_pack_count++;
    } else if (expected_mask & (1 << i)) {
      if (pack_miss_count[i] < 255)
        pack_miss_count[i]++;
      if (pack_miss_count[i] <= 6) {
        active_pack_count++;
      } else {
        pack_telem[i].online = false;
        pack_telem[i].charge_ok = false;
        pack_telem[i].discharge_ok = false;
        if (fast_poll_enabled && sweep_seen_mask != 0) {
          // Pack switched off while others remain online: prune from fast loop and prioritize in BG probe.
          fast_poll_mask &= ~(1U << i);
          pack_ever_seen_mask &= ~(1U << i);
          lost_pack_mask |= (1U << i);
        }
      }
    }
  }
  uint16_t seen_this_sweep = sweep_seen_mask;
  sweep_seen_mask = 0;

  if (agg_count == 0)
    return;

  // Fold latched telemetry of online packs that missed a single sweep (within 6-miss window)
  // so 0x356 total current and cell/temp extremes stay consistent with bms_pack_count and 0x150+i.
  for (uint8_t i = 0; i < 16U; i++) {
    if (pack_telem[i].online && !(seen_this_sweep & (1U << i))) {
      const PackTelemetry *pt = &pack_telem[i];
      agg_voltage_sum += pt->voltage_10mv / 100.0f;
      agg_current_sum += pt->current_10ma / 100.0f;
      agg_soh_sum += pt->soh;
      if (pt->soc <= 100U) {
        agg_soc_sum += pt->soc;
        agg_soc_count++;
      }
      if (pt->voltage_10mv > 0U) {
        if (pt->voltage_10mv > agg_max_pack_v)
          agg_max_pack_v = pt->voltage_10mv;
        if (pt->voltage_10mv < agg_min_pack_v)
          agg_min_pack_v = pt->voltage_10mv;
      }
      if (pt->cell_max_mv > agg_max_cell_mv)
        agg_max_cell_mv = pt->cell_max_mv;
      if (pt->cell_min_mv > 0U && pt->cell_min_mv < agg_min_cell_mv)
        agg_min_cell_mv = pt->cell_min_mv;
      float pt_tmax = pt->temp_max_01c / 10.0f;
      float pt_tmin = pt->temp_min_01c / 10.0f;
      if (pt_tmax > agg_temp_max)
        agg_temp_max = pt_tmax;
      if (pt_tmin < agg_temp_min)
        agg_temp_min = pt_tmin;
      agg_count++;
    }
  }

  bms_voltage = agg_voltage_sum / (float)agg_count;
  // Deye PCS CAN V3.3: 0x356 current is discharge positive, charge negative.
  bms_current = BMS_CURRENT_CHARGE_IS_POSITIVE ? -agg_current_sum
                                               : agg_current_sum;

  // 3-режимний адаптивний розрахунок SOC + Smart Coulomb Fallback
  if (agg_min_cell_mv != 0xFFFF) {
    uint16_t avg_cell_mv = (uint16_t)round_to_i16((bms_voltage * 1000.0f) / 15.0f);
    if (avg_cell_mv == 0)
      avg_cell_mv = agg_min_cell_mv;

    uint8_t adaptive_soc = calc_adaptive_soc(
        avg_cell_mv, agg_min_cell_mv, agg_max_cell_mv, bms_current, bms_voltage,
        (float)profile_charge_voltage_limit * 0.1f, profile_charge_stop_mv);

    // Перевірка стану кулонометра BMS (рег 24):
    // Поріг залежить від активного профілю (CVL - 1.0 В: 53.0 В / 52.2 В / 50.0 В).
    uint8_t bms_raw_soc = (agg_soc_count > 0)
                              ? (uint8_t)(agg_soc_sum / agg_soc_count)
                              : 0xFF;
    float stuck_v_thresh = (float)profile_charge_voltage_limit * 0.1f - 1.0f;
    bool bms_coulomb_stuck = (bms_raw_soc >= 99 && bms_voltage < stuck_v_thresh);

    uint8_t soc_target = adaptive_soc;
    if (bms_raw_soc <= 100 && !bms_coulomb_stuck && bms_raw_soc > 0) {
      soc_target = bms_raw_soc;
    }

    if (!soc_ema_valid) {
      soc_ema_x8 = (int16_t)soc_target * 8;
      soc_ema_valid = true;
    } else {
      int16_t target_x8 = (int16_t)soc_target * 8;
      // Rate limiter: максимум 1% (8 восьмих) за такт у робочому діапазоні (захищає від ривків)
      if (soc_target > 0 && soc_target < 100) {
        int16_t delta = target_x8 - soc_ema_x8;
        if (delta > 8)
          delta = 8;
        else if (delta < -8)
          delta = -8;
        soc_ema_x8 += delta;
      } else {
        soc_ema_x8 += (target_x8 - soc_ema_x8) / 8;
      }
    }
    bms_soc = (uint8_t)((soc_ema_x8 + 4) / 8);
  }
  bms_soh = (uint8_t)(agg_soh_sum / agg_count);
  bms_temp = agg_temp_max / BMS_TEMP_RAW_DIV;
  bank_temp_max = agg_temp_max / BMS_TEMP_RAW_DIV;
  bank_temp_min = agg_temp_min / BMS_TEMP_RAW_DIV;

  // Latch bank cell extremes and inter-pack voltage spread for multi-pack protection
  bank_max_cell_mv = agg_max_cell_mv;
  bank_min_cell_mv = agg_min_cell_mv;
  if (agg_count >= 2 && agg_max_pack_v >= agg_min_pack_v && agg_min_pack_v != 0xFFFF) {
    bank_pack_v_delta_10mv = (uint16_t)(agg_max_pack_v - agg_min_pack_v);
  } else {
    bank_pack_v_delta_10mv = 0;
  }
  if (bank_pack_v_delta_10mv >= PACK_V_DELTA_STOP_10MV) {
    pack_imbalance_inhibit = true;
  } else if (pack_imbalance_inhibit && bank_pack_v_delta_10mv < PACK_V_DELTA_REENABLE_10MV) {
    pack_imbalance_inhibit = false;
  }

  // Latch sweep alarms and protection into active CAN frame registers
  can_protect_b0 = sweep_protect_b0;
  can_protect_b1 = sweep_protect_b1;
  uint8_t effective_packs = (active_pack_count > 0) ? active_pack_count : agg_count;
  bms_pack_count = effective_packs;

  can_alarm_b2 = sweep_alarm_b2;
  can_alarm_b3 = sweep_alarm_b3;
  can_dy_p0 = sweep_dy_p0;
  can_dy_p1 = sweep_dy_p1;
  can_dy_p2 = sweep_dy_p2;
  can_dy_p3 = sweep_dy_p3;
  can_dy_a4 = sweep_dy_a4;
  can_dy_a5 = sweep_dy_a5;
  can_dy_e6 = sweep_dy_e6;
  if (agg_max_cell_mv != 0 && agg_min_cell_mv != 0xFFFF &&
      agg_max_cell_mv > agg_min_cell_mv &&
      (agg_max_cell_mv - agg_min_cell_mv) > CELL_MAX_DELTA_MV) {
    can_dy_a5 |= 0x01U; // T6: Cell Voltage High Difference across bank
  }
  bank_any_pack_protect = sweep_any_pack_protect;

  // Count charge/discharge capable packs using latched per-pack telemetry so single RS485 misses
  // within the 6-miss debounce window never cause transient DCL/CCL drops (e.g. 400A -> 300A -> 400A).
  uint8_t debounced_charge_packs = 0;
  uint8_t debounced_discharge_packs = 0;
  for (uint8_t i = 0; i < 16U; i++) {
    if (pack_telem[i].online) {
      if (pack_telem[i].charge_ok)
        debounced_charge_packs++;
      if (pack_telem[i].discharge_ok)
        debounced_discharge_packs++;
    }
  }
  if (debounced_charge_packs > effective_packs)
    debounced_charge_packs = effective_packs;
  if (debounced_discharge_packs > effective_packs)
    debounced_discharge_packs = effective_packs;

  // Asymmetry Debounce (3 consecutive sweeps):
  // Filter out transient packet jitter or brief RS485 delays without flapping CCL.
  bool sweep_asym = sweep_charge_asymmetry_clamp ||
                    (debounced_charge_packs < effective_packs);
  if (sweep_asym) {
    if (asymmetry_streak_count < 10)
      asymmetry_streak_count++;
    asymmetry_clean_count = 0;
    if (asymmetry_streak_count >= ASYMMETRY_DEBOUNCE_SWEEPS) {
      bank_charge_asymmetry_clamp = true;
    }
  } else {
    if (asymmetry_clean_count < 10)
      asymmetry_clean_count++;
    asymmetry_streak_count = 0;
    if (asymmetry_clean_count >= ASYMMETRY_DEBOUNCE_SWEEPS) {
      bank_charge_asymmetry_clamp = false;
    }
  }

  bank_mos_ot_protect = sweep_mos_ot_protect;
  bank_sc_protect = sweep_sc_protect;
  bank_low_capacity_warn = sweep_low_capacity_warn;
  sweep_protect_b0 = 0;
  sweep_protect_b1 = 0;
  sweep_alarm_b2 = 0;
  sweep_alarm_b3 = 0;
  sweep_dy_p0 = 0;
  sweep_dy_p1 = 0;
  sweep_dy_p2 = 0;
  sweep_dy_p3 = 0;
  sweep_dy_a4 = 0;
  sweep_dy_a5 = 0;
  sweep_dy_e6 = 0;
  sweep_any_pack_protect = false;
  sweep_charge_asymmetry_clamp = false;
  sweep_mos_ot_protect = false;
  sweep_sc_protect = false;
  sweep_low_capacity_warn = false;
  sweep_balance_mask = 0;

  balance_update(effective_packs);

  // Passive Dynamic CCL & DCL: count only packs whose charge and discharge paths are capable.
  // If 1 of 2 packs has charge MOSFET off/standby, CCL scales to 1 pack (15A/50A)
  // so the remaining pack is never overloaded with double current (1C).
  // If 1 of 2 packs has discharge protect/standby, DCL scales to remaining capable packs,
  // preventing the inverter from dropping backup EPS power to the house as long as >= 1 pack is alive.
  // Fail-closed: if 0 packs capable, limit = 0.
  uint8_t charge_packs = debounced_charge_packs;
  uint8_t discharge_packs = debounced_discharge_packs;

  bool forced = (dip_applied_code & DIP_FORCED_BALANCE_MASK) != 0;

  // Multi-pack Standby state machine with robust anti-hunting hysteresis:
  uint16_t standby_reenable_mv = profile_charge_reenable_mv;
  float standby_release_a = forced ? 1.5f : 10.0f;
  bool discharge_exit = bms_is_discharging(standby_release_a);
  if (effective_packs > 0 && charge_packs == 0 && !discharge_exit) {
    bank_all_packs_standby = true;
  } else if (bank_all_packs_standby) {
    // Exit Standby:
    // 1) Active discharge flow into household loads (10.0 A when DIP5=OFF to prevent 1-2 A hunting; 1.5 A in DIP5 swing)
    // 2) OR confirmed natural cell relaxation below safe re-enable floor
    if ((agg_max_cell_mv > 0 && agg_max_cell_mv < standby_reenable_mv) || discharge_exit) {
      bank_all_packs_standby = false;
    }
  }

  uint16_t target_ccl = bank_all_packs_standby ? 0 : calculate_charge_limit(charge_packs);
  discharge_current_limit = calculate_discharge_limit(discharge_packs);

  if (!forced) {
    // Normal operation (DIP5 = OFF): NO oscillation/swing.
    // Keep CVL steady at the active profile voltage (or 52.2 V only during an active auto balance float hold).
    bal_swing_discharge_phase = false;
    bal_swing_phase_start_ms = 0;
    charge_voltage_limit = (bal_session_active && bal_float_hold)
                               ? CHARGE_VOLTAGE_LIMIT_FLOAT_HOLD
                               : profile_charge_voltage_limit;
  } else {
    // Pulse balancing swing (DIP5 = ON): micro-charge <-> micro-discharge around 52.2 V.
    uint32_t swing_now = millis();
    if (bal_swing_phase_start_ms == 0) {
      bal_swing_phase_start_ms = swing_now;
    }
    uint16_t swing_high_cvl;
    uint16_t swing_low_cvl;
    uint16_t swing_stop_mv;
    uint16_t swing_reenable_mv;
    if (dip_is_victron_profile(dip_applied_code)) {
      swing_high_cvl = CHARGE_VOLTAGE_LIMIT_VICTRON;    // 53.2 V
      swing_low_cvl = CHARGE_VOLTAGE_LIMIT_FLOAT_HOLD;  // 52.2 V
      swing_stop_mv = 3540;
      swing_reenable_mv = 3460;
    } else if (dip_is_float_profile(dip_applied_code)) {
      swing_high_cvl = CHARGE_VOLTAGE_LIMIT_FLOAT_HOLD; // 52.2 V
      swing_low_cvl = CHARGE_VOLTAGE_LIMIT_FLOAT;       // 51.0 V
      swing_stop_mv = 3480;
      swing_reenable_mv = 3420;
    } else {
      swing_high_cvl = CHARGE_VOLTAGE_LIMIT_VICTRON;    // 53.2 V (caps overshoot below 3.60 V/cell)
      swing_low_cvl = CHARGE_VOLTAGE_LIMIT_FLOAT_HOLD;  // 52.2 V
      swing_stop_mv = 3540;
      swing_reenable_mv = 3460;
    }

    if (!bal_swing_discharge_phase) {
      bool reach_high = (agg_max_cell_mv >= swing_stop_mv);
      bool idle_timeout =
          ((swing_now - bal_swing_phase_start_ms) >= 45000UL) && !bms_is_charging(0.5f);
      if (reach_high || bank_all_packs_standby || charge_cell_ov_inhibit || idle_timeout) {
        bal_swing_discharge_phase = true;
        bal_swing_phase_start_ms = swing_now;
      }
    } else {
      uint32_t elapsed = swing_now - bal_swing_phase_start_ms;
      if (elapsed >= 8000UL &&
          (bms_is_discharging(1.5f) ||
           (agg_max_cell_mv > 0 && agg_max_cell_mv <= swing_reenable_mv) ||
           elapsed >= 25000UL)) {
        bal_swing_discharge_phase = false;
        bal_swing_phase_start_ms = swing_now;
        charge_cell_ov_inhibit = false;
        bank_all_packs_standby = false;
        target_ccl = calculate_charge_limit(charge_packs);
      }
    }

    if (bal_swing_discharge_phase) {
      target_ccl = 0;
      charge_current_limit = 0;
      if (swing_low_cvl == CHARGE_VOLTAGE_LIMIT_FLOAT_HOLD &&
          (!bms_is_discharging(1.5f) || bank_all_packs_standby)) {
        charge_voltage_limit = CHARGE_VOLTAGE_LIMIT_WAKEUP_NUDGE; // 51.5 V nudge below Quit Float (51.75 V)
      } else {
        charge_voltage_limit = swing_low_cvl;
      }
    } else {
      charge_voltage_limit = swing_high_cvl;
    }
  }

  // Slew Rate Limiter for charge_current_limit:
  // Immediate 0 A shutoff for safety trips (Zero Latency Hardware Safety):
  // Immediate 0 A shutoff for safety trips & confirmed full-pack Standby:
  if (target_ccl == 0 && (charge_cell_ov_inhibit || charge_temp_inhibit ||
                          pack_imbalance_inhibit || can_protect_b1 ||
                          bank_all_packs_standby)) {
    charge_current_limit = 0;
  } else {
    // Slew rate limiter: smooth CCL transitions to protect inverter inductors and DC capacitors
    if (charge_current_limit == 0) {
      // Soft-start: initiate with small step (up to 5.0 A) to avoid inrush
      charge_current_limit = (target_ccl < 50) ? target_ccl : 50;
    } else if (charge_current_limit > target_ccl) {
      // Smooth ramp-down: max 5.0 A drop per sweep
      if ((charge_current_limit - target_ccl) > CCL_RAMP_DOWN_STEP_X10) {
        charge_current_limit -= CCL_RAMP_DOWN_STEP_X10;
      } else {
        charge_current_limit = target_ccl;
      }
    } else if (charge_current_limit < target_ccl) {
      // Smooth ramp-up: max 2.5 A rise per sweep
      if ((target_ccl - charge_current_limit) > CCL_RAMP_UP_STEP_X10) {
        charge_current_limit += CCL_RAMP_UP_STEP_X10;
      } else {
        charge_current_limit = target_ccl;
      }
    }
  }

  // Set data valid now that fresh aggregated values are computed
  bms_data_valid = true;

  agg_reset();
}

static void can_init_500k(void) {
  rcu_periph_clock_enable(RCU_AF);
  rcu_periph_clock_enable(DEYE_CAN_GPIO_RCU);
  rcu_periph_clock_enable(DEYE_CAN_RCU);
  gpio_pin_remap_config(GPIO_SWJ_SWDPENABLE_REMAP, ENABLE); // Preserve SWD (PA13/PA14)
  gpio_pin_remap_config(GPIO_CAN_PARTIAL_REMAP, ENABLE);
  gpio_init(DEYE_CAN_GPIO_PORT, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ,
            DEYE_CAN_RX_PIN);
  gpio_init(DEYE_CAN_GPIO_PORT, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ,
            DEYE_CAN_TX_PIN);

  can_deinit(DEYE_CAN);
  can_parameter_struct params;
  can_struct_para_init(CAN_INIT_STRUCT, &params);
  params.auto_bus_off_recovery = ENABLE;
  params.auto_retrans = ENABLE;
  params.working_mode = CAN_NORMAL_MODE;
  params.resync_jump_width = CAN_BT_SJW_1TQ;
  params.time_segment_1 = CAN_BT_BS1_11TQ;
  params.time_segment_2 = CAN_BT_BS2_4TQ;
  params.prescaler = 1;
  can_init(DEYE_CAN, &params);

  can_filter_parameter_struct filter;
  can_struct_para_init(CAN_FILTER_STRUCT, &filter);
  filter.filter_number = 0;
  filter.filter_mode = CAN_FILTERMODE_MASK;
  filter.filter_bits = CAN_FILTERBITS_32BIT;
  filter.filter_list_high = 0x0000;
  filter.filter_list_low = 0x0000;
  filter.filter_mask_high = 0x0000;
  filter.filter_mask_low = 0x0000;
  filter.filter_fifo_number = CAN_FIFO0;
  filter.filter_enable = ENABLE;
  can_filter_init(&filter);
}

static bool can_mailbox_free(void) {
  return (can_flag_get(DEYE_CAN, CAN_FLAG_TME0) == SET) ||
         (can_flag_get(DEYE_CAN, CAN_FLAG_TME1) == SET) ||
         (can_flag_get(DEYE_CAN, CAN_FLAG_TME2) == SET);
}

// Drain USART0 (BMS-485) RX FIFO while blocking inside CAN TX waits to avoid ORERR packet loss.
static void bms_uart_rx_drain(uint32_t now) {
  if (!pcs_bridge_mode) {
    if (bms_fsm_state == BMS_FSM_WAIT_RESP ||
        bms_fsm_state == BMS_FSM_BOOT_SEARCH_WAIT ||
        bms_fsm_state == BMS_FSM_WAIT_WAKEUP_RESP) {
      while (usart_flag_get(USART0, USART_FLAG_RBNE) != RESET) {
        uint8_t byte = (uint8_t)usart_data_receive(USART0);
        pcs_mirror_push(byte);
        if (uart_rx_index < sizeof(uart_rx_buffer)) {
          uart_rx_buffer[uart_rx_index++] = byte;
        } else {
          uart_rx_index = 0;
        }
        bms_fsm_last_byte_ms = now;
      }
    }
  } else if (br_state == BR_WAIT_RESP) {
    while (usart_flag_get(USART0, USART_FLAG_RBNE) != RESET) {
      uint8_t byte = (uint8_t)usart_data_receive(USART0);
      if (!br_got) {
        br_got = true;
        br_first_ms = now;
      }
      br_last_ms = now;
      if (uart_rx_index < sizeof(uart_rx_buffer)) {
        uart_rx_buffer[uart_rx_index++] = byte;
      }
    }
  }
}

static bool send_can_std(uint32_t id, const uint8_t *data, uint8_t len) {
  uint32_t wait_start = millis();
  while (!can_mailbox_free()) {
    uint32_t t = millis();
    bms_uart_rx_drain(t);
    pcs_poll_service(t);
    if (t - wait_start >= 5)
      return false; // скриньки зайняті (немає ACK) — кидати кадр і перервати пачку
  }

  can_transmit_message_struct tx_msg;
  can_struct_para_init(CAN_TX_MESSAGE_STRUCT, &tx_msg);
  tx_msg.tx_sfid = id;
  tx_msg.tx_ff = CAN_FF_STANDARD;
  tx_msg.tx_ft = CAN_FT_DATA;
  tx_msg.tx_dlen = len;
  for (uint8_t i = 0; i < len; i++)
    tx_msg.tx_data[i] = data[i];

  uint8_t mbox = can_message_transmit(DEYE_CAN, &tx_msg);
  if (mbox == CAN_NOMAILBOX)
    return false;

  uint32_t tx_start = millis();
  while (can_transmit_states(DEYE_CAN, mbox) == CAN_TRANSMIT_PENDING) {
    uint32_t t = millis();
    bms_uart_rx_drain(t);
    pcs_poll_service(t);
    if (t - tx_start >= 3)
      return true; // already queued in mailbox; next call checks can_mailbox_free()
  }
  return true;
}

// Drain CAN_FIFO0 to prevent hardware FIFO overflow and track inverter 0x305 heartbeat.
static void can_rx_service(uint32_t now) {
  uint8_t pending = can_receive_message_length_get(DEYE_CAN, CAN_FIFO0);
  while (pending > 0) {
    can_receive_message_struct rx_msg;
    can_message_receive(DEYE_CAN, CAN_FIFO0, &rx_msg);
    if (rx_msg.rx_ff == CAN_FF_STANDARD && rx_msg.rx_sfid == CAN_ID_INV_HEARTBEAT) {
      last_inverter_can_rx_ms = now;
      inverter_can_alive = true;
    }
    pending = can_receive_message_length_get(DEYE_CAN, CAN_FIFO0);
  }
  if (inverter_can_alive && (now - last_inverter_can_rx_ms > INVERTER_CAN_TIMEOUT_MS)) {
    inverter_can_alive = false;
  }
}

static int16_t round_to_i16(float v) {
  return (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

static void put_u16le(uint8_t *data, uint16_t value) {
  data[0] = (uint8_t)(value & 0xFF);
  data[1] = (uint8_t)((value >> 8) & 0xFF);
}

#if CAN_PROTOCOL_DEYE_V33
static bool send_deye_pack_identity(uint8_t idx) {
  uint8_t data[8];
  static const uint8_t fw[8] = {0x20, 0x08, 0xAA, 'V', '7', '.', '0', '6'};
  static const uint8_t model[8] = {'0', '5', '4', '0', '1', '0', '0', '0'};
  if (!send_can_std((uint32_t)(CAN_ID_DEYE_PACK_FW_BASE + idx), fw, 8))
    return false;
  if (!send_can_std((uint32_t)(CAN_ID_DEYE_PACK_MODEL_BASE + idx), model, 8))
    return false;

  uint8_t pack_num = (uint8_t)(idx + 1U);
  data[0] = 'C';
  data[1] = 'B';
  data[2] = '0';
  data[3] = '0';
  data[4] = '0';
  data[5] = '0';
  data[6] = (uint8_t)('0' + (pack_num / 10U));
  data[7] = (uint8_t)('0' + (pack_num % 10U));
  return send_can_std((uint32_t)(CAN_ID_DEYE_PACK_SER_BASE + idx), data, 8);
}

static void send_deye_per_pack_frames(void) {
  static uint32_t tx_cycle = 0;
  static uint8_t slow_cursor = 0;
  tx_cycle++;

  uint8_t data[8];
  uint8_t online_count = 0;
  float stuck_v_thresh = (float)profile_charge_voltage_limit * 0.1f - 1.0f;

  for (uint8_t i = 0; i < 16U; i++) {
    if (!pack_telem[i].online)
      continue;
    online_count++;
    const PackTelemetry *pt = &pack_telem[i];

    // 0x110+i: Pack relay/status flag (byte 7: 0x01=online | 0x10=CHG_OK | 0x20=DSG_OK; 0x00=protect)
    memset(data, 0, 8);
    data[7] = pt->protect_active
                  ? 0x00U
                  : (uint8_t)(0x01U | (pt->charge_ok ? 0x10U : 0U) |
                              (pt->discharge_ok ? 0x20U : 0U));
    if (!send_can_std((uint32_t)(CAN_ID_DEYE_PACK_STATUS_BASE + i), data, 8))
      return;

    // 0x150+i: V (0.1 V), I (0.1 A, same sign as 0x356), SOC (0.1%), SOH (0.1%)
    uint16_t v_01v = (uint16_t)((pt->voltage_10mv + 5U) / 10U);
    int16_t cur_01a = (int16_t)((pt->current_10ma >= 0) ? ((pt->current_10ma + 5) / 10)
                                                        : ((pt->current_10ma - 5) / 10));
    if (BMS_CURRENT_CHARGE_IS_POSITIVE)
      cur_01a = (int16_t)(-cur_01a);
    float pack_v = pt->voltage_10mv / 100.0f;
    bool pack_stuck = (pt->soc >= 99U && pack_v < stuck_v_thresh);
    uint8_t pack_soc = pack_stuck ? bms_soc : pt->soc;
    put_u16le(&data[0], v_01v);
    put_u16le(&data[2], (uint16_t)cur_01a);
    put_u16le(&data[4], (uint16_t)pack_soc * 10U);
    put_u16le(&data[6], (uint16_t)pt->soh * 10U);
    if (!send_can_std((uint32_t)(CAN_ID_DEYE_PACK_VI_BASE + i), data, 8))
      return;

    // 0x200+i: CellMax (mV), CellMin (mV), Tmax (0.1 C), Tmin (0.1 C)
    put_u16le(&data[0], pt->cell_max_mv);
    put_u16le(&data[2], pt->cell_min_mv);
    put_u16le(&data[4], (uint16_t)pt->temp_max_01c);
    put_u16le(&data[6], (uint16_t)pt->temp_min_01c);
    if (!send_can_std((uint32_t)(CAN_ID_DEYE_PACK_CELL_BASE + i), data, 8))
      return;

    // 0x400+i: Cycle count
    memset(data, 0, 8);
    data[0] = 0x02U;
    put_u16le(&data[2], pt->cycles);
    data[6] = 0x09U;
    if (!send_can_std((uint32_t)(CAN_ID_DEYE_PACK_CYCLES_BASE + i), data, 8))
      return;
  }

  // Slow identity frames (0x500+i, 0x600+i, 0x650+i):
  // Broadcast at ~0.5 Hz for <=3 packs, or round-robin max 2 packs per 1s cycle for larger banks.
  if (online_count > 0 && online_count <= 3U) {
    if ((tx_cycle & 1U) == 0U) {
      for (uint8_t i = 0; i < 16U; i++) {
        if (pack_telem[i].online && !send_deye_pack_identity(i))
          return;
      }
    }
  } else if (online_count > 3U) {
    uint8_t sent = 0;
    uint8_t base = slow_cursor;
    for (uint8_t step = 0; step < 16U && sent < 2U; step++) {
      uint8_t idx = (uint8_t)((base + step) & 0x0FU);
      if (pack_telem[idx].online) {
        if (!send_deye_pack_identity(idx))
          return;
        sent++;
        slow_cursor = (uint8_t)((idx + 1U) & 0x0FU);
      }
    }
  }
}
#endif

static void send_all_frames(void) {
  gpio_bit_set(LED_PCSCAN_PORT, LED_PCSCAN_PIN); // LED4: CAN activity
  bool can_ok = true;
  uint8_t data[8] = {0};
  put_u16le(&data[0], charge_voltage_limit);
  put_u16le(&data[2], charge_current_limit);
  put_u16le(&data[4], discharge_current_limit);
  put_u16le(&data[6], DISCHARGE_VOLTAGE_LIMIT_X10);
  can_ok = send_can_std(CAN_ID_LIMITS, data, 8) && can_ok;

  memset(data, 0, 8);
  // Deye off-grid workaround (Battery-Emulator BYD-CAN.cpp): оф-грід Deye
  // ігнорує CCL/DCL і розряджає до SOC=0. Дзеркалити ліміти в SOC:
  // DCL=0 (розряд заборонено / порожній) → SOC=0;
  // Повний заряд (charge_cell_ov_inhibit або bms_soc >= 99 при CCL=0) → SOC=100.
  // Заборона заряду холодом (< +2°C) форсує 100%, гарантуючи відсікання заряду в Deye off-grid.
  uint8_t can_soc = bms_soc;
  if (discharge_current_limit == 0 || bank_sc_protect) {
    can_soc = 0;
  } else if (charge_temp_inhibit) {
    // Failsafe: Deye off-grid ignores CCL=0. Force SOC=100 during charge or idle (bms_current < +1.0 A)
    // so Deye stops charging cold battery (< +2°C) even during balancing/DIP5.
    // During active discharge (bms_current >= +1.0 A), report real OCV-SOC for runtime prediction.
    if (!bms_is_discharging(1.0f)) {
      can_soc = 100;
    }
  } else if (bal_session_active || ((dip_applied_code & DIP_FORCED_BALANCE_MASK) != 0)) {
    // During active balance session: protect inverter from jumping to Standby on SOC=100.
    // Retain cell-based OCV calculation, capped at 98% until session completes successfully.
    if (can_soc > 98)
      can_soc = 98;
  } else if (charge_cell_ov_inhibit || (bms_soc >= 99 && charge_current_limit == 0)) {
    can_soc = 100;
  } else if (bank_low_capacity_warn && can_soc > 5) {
    // Low capacity warning (<= 5%): clamp CAN SOC to 5% to trigger inverter low battery alarm / grid recharge
    can_soc = 5;
  }
  put_u16le(&data[0], can_soc);
  put_u16le(&data[2], bms_soh);
  can_ok = send_can_std(CAN_ID_SOC, data, CAN_PROTOCOL_DEYE_V33 ? 8 : 4) && can_ok;

  memset(data, 0, 8);
  put_u16le(&data[0], (uint16_t)round_to_i16(bms_voltage * 100.0f));
  put_u16le(&data[2], (uint16_t)round_to_i16(bms_current * 10.0f));
  put_u16le(&data[4], (uint16_t)round_to_i16(bms_temp * 10.0f));
  can_ok = send_can_std(CAN_ID_STATUS, data, CAN_PROTOCOL_DEYE_V33 ? 8 : 6) && can_ok;

  memset(data, 0, 8);
#if CAN_PROTOCOL_DEYE_V33
  // 0x359 Deye PCS CAN V3.3: Bytes 0..3 Protection Tables 1-4, Bytes 4..5 Alarm Tables 5-6, Byte 6 Error Table 7
  data[0] = can_dy_p0;
  data[1] = can_dy_p1;
  data[2] = can_dy_p2;
  data[3] = can_dy_p3;
  data[4] = can_dy_a4;
  data[5] = can_dy_a5;
  data[6] = can_dy_e6;
  data[7] = 0;
  can_ok = send_can_std(CAN_ID_PROTECT, data, 8) && can_ok;
#else
  // 0x359 Pylontech: Bytes 0..1 Protection, Bytes 2..3 Alarm, Byte 4 Module count, Bytes 5..6 'P' 'N', Byte 7 0
  data[0] = can_protect_b0;
  data[1] = can_protect_b1;
  data[2] = can_alarm_b2;
  data[3] = can_alarm_b3;
  data[4] = bms_pack_count;
  data[5] = 'P';
  data[6] = 'N';
  data[7] = 0;
  can_ok = send_can_std(CAN_ID_PROTECT, data, 8) && can_ok;
#endif

  // 0x35C: Request / Enable flags
  // Bit 7 (0x80) = Charge enable: active only if data valid, not inhibited, CCL > 0
  // Bit 6 (0x40) = Discharge enable: active only if data valid, not inhibited, DCL > 0, no SC
  // Bit 3 (0x08) = Request Full Charge (Pylontech v1.2+ for balancing/equalization or low capacity recharge)
  memset(data, 0, 8);
  uint8_t req_flags = 0x00;
  if (bms_data_valid && !pack_imbalance_inhibit) {
    if (bal_session_active || ((dip_applied_code & DIP_FORCED_BALANCE_MASK) != 0)) {
      if (!charge_temp_inhibit && charge_current_limit > 0)
        req_flags |= (0x80 | 0x08);
    } else {
      if (!charge_cell_ov_inhibit && !charge_temp_inhibit && !bank_all_packs_standby && charge_current_limit > 0) {
        req_flags |= 0x80;
        if (bank_low_capacity_warn)
          req_flags |= 0x08; // Low capacity: request inverter grid/generator charging
      }
    }
    if (!discharge_cell_uv_inhibit && !discharge_temp_inhibit && !bank_sc_protect && discharge_current_limit > 0)
      req_flags |= 0x40;
  }
  data[0] = req_flags;
  can_ok = send_can_std(CAN_ID_FLAGS, data, CAN_PROTOCOL_DEYE_V33 ? 8 : 2) && can_ok;

#if CAN_PROTOCOL_DEYE_V33
  memset(data, 0, 8);
  data[0] = 'D';
  data[1] = 'Y';
  data[2] = '0';
  data[3] = '0';
  data[4] = '1';
  data[5] = bms_pack_count;
  uint32_t total_cap_01ah = 0;
  if (bms_data_valid) {
    for (uint8_t i = 0; i < 16U; i++) {
      if (pack_telem[i].online) {
        total_cap_01ah += (pack_telem[i].designed_cap_01ah > 0U)
                              ? pack_telem[i].designed_cap_01ah
                              : 1000U;
      }
    }
  }
  if (total_cap_01ah == 0U)
    total_cap_01ah = (uint32_t)bms_pack_count * 1000U;
  if (total_cap_01ah > 0xFFFFU)
    total_cap_01ah = 0xFFFFU;
  put_u16le(&data[6], (uint16_t)total_cap_01ah);
  can_ok = send_can_std(CAN_ID_BRAND, data, 8) && can_ok;

  memset(data, 0, 8);
  uint16_t cell_max = (bms_data_valid && bank_max_cell_mv != 0) ? bank_max_cell_mv : 0;
  uint16_t cell_min = (bms_data_valid && bank_min_cell_mv != 0xFFFF) ? bank_min_cell_mv : 0;
  put_u16le(&data[0], cell_max);
  put_u16le(&data[2], cell_min);
  put_u16le(&data[4], (uint16_t)round_to_i16(bank_temp_max * 10.0f));
  put_u16le(&data[6], (uint16_t)round_to_i16(bank_temp_min * 10.0f));
  can_ok = send_can_std(CAN_ID_CELL_EXTREMES, data, 8) && can_ok;

  static const uint8_t deye_cfg[8] = {0x20, 0x08, 0x21, 0x02, 0x00, 0x00, 0x00, 0x00};
  can_ok = send_can_std(CAN_ID_DEYE_CFG, deye_cfg, 8) && can_ok;

  memset(data, 0, 8);
  uint8_t norm_cnt = 0, no_chg_cnt = 0, no_dsg_cnt = 0;
  if (bms_data_valid) {
    for (uint8_t i = 0; i < 16U; i++) {
      if (pack_telem[i].online) {
        if (!pack_telem[i].protect_active)
          norm_cnt++;
        if (!pack_telem[i].charge_ok)
          no_chg_cnt++;
        if (!pack_telem[i].discharge_ok)
          no_dsg_cnt++;
      }
    }
  } else {
    norm_cnt = bms_pack_count;
  }
  uint8_t lost_cnt = 0;
  uint16_t pend_lost = (uint16_t)(lost_pack_mask & (uint16_t)(~fast_poll_mask));
  for (uint8_t i = 0; i < 16U; i++) {
    if (pend_lost & (1U << i))
      lost_cnt++;
  }
  data[0] = norm_cnt;
  data[1] = no_chg_cnt;
  data[2] = no_dsg_cnt;
  data[3] = lost_cnt;
  data[4] = bms_pack_count;
  can_ok = send_can_std(CAN_ID_DEYE_PACK_COUNT, data, 8) && can_ok;

  memset(data, 0, 8);
  put_u16le(&data[0], charge_current_limit);
  put_u16le(&data[2], discharge_current_limit);
  can_ok = send_can_std(CAN_ID_GRID_LIMITS, data, 8) && can_ok;

  watchdog_feed();
  if (bms_data_valid && can_ok) {
    send_deye_per_pack_frames();
  }
#else
  static const uint8_t brand[8] = {'P', 'Y', 'L', 'O', 'N', 0, 0, 0};
  send_can_std(CAN_ID_BRAND, brand, 8);
#endif

  can_led_off_ms = millis() + 100; // keep the LED on briefly after TX
}

/* FWDGT — незалежний watchdog (LSI). SPL-джерела gd32f30x_fwdgt.c у проєкті нема,
 * тому регістри пишуться напряму. FWDGT_PSC_DIV256 + RLD 400 →
 * ≈3.13 с при LSI 32.768 кГц або ≈2.56 с при 40 кГц — запас над найгіршим
 * проходом циклу (неблокуючий FSM RS485 + CAN-пачка з захистом від зависання). */
static void watchdog_init(void) {
  uint32_t spin;
  FWDGT_CTL = FWDGT_WRITEACCESS_ENABLE;
  FWDGT_PSC = FWDGT_PSC_DIV256;
  for (spin = FWDGT_PSC_TIMEOUT; spin && (FWDGT_STAT & FWDGT_STAT_PUD); spin--)
    ;
  FWDGT_RLD = 400U;
  for (spin = FWDGT_RLD_TIMEOUT; spin && (FWDGT_STAT & FWDGT_STAT_RUD); spin--)
    ;
  FWDGT_CTL = FWDGT_KEY_RELOAD;
  FWDGT_CTL = FWDGT_KEY_ENABLE;
}

static void watchdog_feed(void) { FWDGT_CTL = FWDGT_KEY_RELOAD; }

static void fast_poll_mode_apply(uint8_t code) {
  (void)code;
  // Smart Plug & Play fast polling of discovered packs is ALWAYS enabled
  // (DIP3 is now dedicated to PCS-485 Mirror/Bridge mode).
  if (fast_poll_enabled)
    return;
  fast_poll_enabled = true;
  if (fast_poll_enabled) {
    uint16_t mask = pack_ever_seen_mask;
    if (mask == 0)
      mask = sweep_seen_mask;
    if (mask == 0)
      mask = search_found_mask;
    fast_poll_mask = mask;
    last_bg_probe_ms = millis();
    bg_probe_candidate = 0;
    bg_probe_in_flight = false;
    if (fast_poll_mask != 0) {
      for (uint8_t i = 0; i < 16; i++) {
        if (fast_poll_mask & (1 << i)) {
          current_addr_index = i;
          break;
        }
      }
    }
  } else {
    fast_poll_mask = 0;
    bg_probe_in_flight = false;
  }
}

static void bms_advance_poll_address(uint32_t now) {
  if (!fast_poll_enabled || fast_poll_mask == 0) {
    current_addr_index++;
    if (current_addr_index >= 16) {
      current_addr_index = 0;
      bms_aggregate_data();
      if (fast_poll_enabled && pack_ever_seen_mask != 0) {
        fast_poll_mask = pack_ever_seen_mask;
        for (uint8_t i = 0; i < 16; i++) {
          if (fast_poll_mask & (1 << i)) {
            current_addr_index = i;
            break;
          }
        }
      }
    }
    return;
  }

  if (bg_probe_in_flight) {
    bg_probe_in_flight = false;
    for (uint8_t i = 0; i < 16; i++) {
      if (fast_poll_mask & (1 << i)) {
        current_addr_index = i;
        break;
      }
    }
    return;
  }

  uint8_t next_idx = 0xFF;
  for (uint8_t a = current_addr_index + 1; a < 16; a++) {
    if (fast_poll_mask & (1 << a)) {
      next_idx = a;
      break;
    }
  }

  if (next_idx != 0xFF) {
    current_addr_index = next_idx;
    return;
  }

  // Fast sweep complete for all latched packs
  bms_aggregate_data();

  // Background discovery probe check: prioritize previously seen lost packs first
  if ((fast_poll_mask != 0xFFFF) && (now - last_bg_probe_ms >= BG_PROBE_INTERVAL_MS)) {
    uint8_t cand = 0xFF;
    uint16_t pending_lost = (uint16_t)(lost_pack_mask & (uint16_t)(~fast_poll_mask));
    if (pending_lost != 0) {
      for (uint8_t s = 0; s < 16; s++) {
        uint8_t c = (lost_probe_cursor + s) & 0x0F;
        if (pending_lost & (1U << c)) {
          cand = c;
          lost_probe_cursor = (uint8_t)((cand + 1U) & 0x0F);
          break;
        }
      }
    } else {
      for (uint8_t s = 0; s < 16; s++) {
        uint8_t c = (bg_probe_candidate + s) & 0x0F;
        if (!(fast_poll_mask & (1 << c))) {
          cand = c;
          bg_probe_candidate = (uint8_t)((cand + 1U) & 0x0F);
          break;
        }
      }
    }
    if (cand != 0xFF) {
      last_bg_probe_ms = now;
      bg_probe_in_flight = true;
      current_addr_index = cand;
      return;
    }
  }

  for (uint8_t i = 0; i < 16; i++) {
    if (fast_poll_mask & (1 << i)) {
      current_addr_index = i;
      break;
    }
  }
}

static uint8_t dip_read_code(void) {
  uint8_t code = (uint8_t)((~GPIO_ISTAT(DIP_GPIO_PORT) >> 12) & 0x0FU);
  if (!(GPIO_ISTAT(DIP5_GPIO_PORT) & DIP5_GPIO_PIN)) code |= DIP_FORCED_BALANCE_MASK;
  return code;
}

static void dip_charge_profile_apply(uint8_t code) {
  // Priority: DIP2 (53.2 V Victron) > DIP1 (51.0 V Float) > Default OFF (54.0 V Vision)
  if (dip_is_victron_profile(code)) {
    profile_charge_voltage_limit = CHARGE_VOLTAGE_LIMIT_VICTRON;
    profile_taper_start_mv = CELL_TAPER_START_MV_VICTRON;
    profile_charge_stop_mv = CELL_CHARGE_STOP_MV_VICTRON;
    profile_charge_reenable_mv = CELL_CHARGE_REENABLE_MV_VICTRON;
  } else if (dip_is_float_profile(code)) {
    profile_charge_voltage_limit = CHARGE_VOLTAGE_LIMIT_FLOAT;
    profile_taper_start_mv = CELL_TAPER_START_MV_DIP90;
    profile_charge_stop_mv = CELL_CHARGE_STOP_MV_DIP90;
    profile_charge_reenable_mv = CELL_CHARGE_REENABLE_MV_DIP90;
  } else {
    profile_charge_voltage_limit = CHARGE_VOLTAGE_LIMIT_VISION;
    profile_taper_start_mv = CELL_TAPER_START_MV;
    profile_charge_stop_mv = CELL_CHARGE_STOP_MV;
    profile_charge_reenable_mv = CELL_CHARGE_REENABLE_MV;
  }
  profile_charge_current_per_pack_x10 =
      (code & DIP_CHARGE_CURRENT_LIMIT_30A) ? CHARGE_CURRENT_LIMIT_PER_PACK_DIP4_LIMIT_X10
                                            : CHARGE_CURRENT_LIMIT_PER_PACK_X10;
  if (code & DIP_FORCED_BALANCE_MASK) {
    if (!bal_swing_discharge_phase) {
      charge_voltage_limit =
          dip_is_float_profile(code)
              ? CHARGE_VOLTAGE_LIMIT_FLOAT_HOLD
              : (profile_charge_voltage_limit > CHARGE_VOLTAGE_LIMIT_VICTRON
                     ? CHARGE_VOLTAGE_LIMIT_VICTRON
                     : profile_charge_voltage_limit);
    }
  } else if (!(bal_session_active && bal_float_hold)) {
    charge_voltage_limit = profile_charge_voltage_limit;
  }
  if (!bal_session_active && !(code & DIP_FORCED_BALANCE_MASK)) {
    calc_taper_start_mv = profile_taper_start_mv;
    calc_charge_stop_mv = profile_charge_stop_mv;
    calc_charge_reenable_mv = profile_charge_reenable_mv;
  }
  dip_applied_code = code;
  pcs_mode_apply(code);       // DIP3: mirror (OFF) vs inverter bridge (ON)
  fast_poll_mode_apply(code); // Smart Plug & Play fast poll (always ON)
}

static void dip_charge_profile_init(void) {
  rcu_periph_clock_enable(DIP_GPIO_RCU);
  gpio_init(DIP_GPIO_PORT, GPIO_MODE_IPU, GPIO_OSPEED_2MHZ, DIP_GPIO_PINS);
  rcu_periph_clock_enable(DIP5_GPIO_RCU);
  gpio_init(DIP5_GPIO_PORT, GPIO_MODE_IPU, GPIO_OSPEED_2MHZ, DIP5_GPIO_PIN);
  dip_last_code = dip_read_code();
  dip_stable_reads = 2;
  dip_charge_profile_apply(dip_last_code);
}

static void dip_charge_profile_poll(void) {
  uint8_t code = dip_read_code();
  if (code != dip_last_code) {
    dip_last_code = code;
    dip_stable_reads = 0;
    return;
  }
  if (dip_stable_reads < 2)
    dip_stable_reads++;
  if (dip_stable_reads >= 2 && code != dip_applied_code)
    dip_charge_profile_apply(code);
}

int main(void) {
  SystemInit();
  if (SysTick_Config(SystemCoreClock / 1000U))
    while (1)
      ;
  dip_charge_profile_init();
  leds_init();
  rs485_init();
  pcs_uart_init(); // PCS-485 port (mirror/bridge, mode from DIP3)
  can_init_500k();
  watchdog_init();

  uint32_t last_can = 0, last_dip_poll = 0;

  while (1) {
    watchdog_feed();
    uint32_t now = millis();
    can_rx_service(now);   // drain FIFO0 & track inverter 0x305 heartbeat
    pcs_poll_service(now); // mirror drain / bridge RX every pass
    if (now - last_dip_poll >= 250) {
      last_dip_poll = now;
      dip_charge_profile_poll();
      pcs_mode_apply(dip_applied_code); // retry a DIP3 switch deferred by a busy bridge
    }
    balance_led_tick(now);

    // Non-blocking RS-485 BMS polling step (mirror mode only; DIP3 bridge mode handles own)
    bms_poll_step(now);

    // Pure bridge (DIP3 ON): relay inverter <-> BMS and keep CAN fed from the
    // same traffic (parse happens inside the step; aggregates close per sweep).
    if (pcs_bridge_mode) {
      pcs_bridge_step(now);
      bridge_sweep_tick(now);
    }

    uint32_t comm_timeout_ms =
        pcs_bridge_mode ? (BR_SWEEP_MAX_MS + 2000UL)
                        : ((fast_poll_enabled && fast_poll_mask == 0)
                               ? 10500UL
                               : BMS_DEFAULT_TIMEOUT_MS);
    if (millis() - last_bms_response_ms > comm_timeout_ms) {
      balance_on_bms_lost(); // an auto session cannot run blind
      agg_reset(); // не змішувати старі накопичення з новими після відновлення
      bms_data_valid = false;
      bms_voltage = BATTERY_VOLTAGE_DEFAULT;
      bms_current = BATTERY_CURRENT_DEFAULT;
      bms_soc = BATTERY_SOC_DEFAULT;
      bms_soh = BATTERY_SOH_DEFAULT;
      bms_temp = BATTERY_TEMP_DEFAULT;
      bms_pack_count = 1; // safe minimum (never send 0 packs in 0x359/0x35E)
      soc_ema_valid = false; // наступний sweep snap без фільтра
      charge_voltage_limit = profile_charge_voltage_limit;
      charge_current_limit = CHARGE_CURRENT_LIMIT_DEFAULT;
      discharge_current_limit = DISCHARGE_CURRENT_LIMIT_DEFAULT;
      charge_cell_ov_inhibit = false;
      charge_temp_inhibit = false;
      charge_temp_derate = false;
      discharge_cell_uv_inhibit = false;
      discharge_temp_inhibit = false;
      pack_imbalance_inhibit = false;
      bank_all_packs_standby = false;
      bal_swing_discharge_phase = false;
      bal_swing_phase_start_ms = 0;
      bank_any_pack_protect = false;
      sweep_any_pack_protect = false;
      bank_charge_asymmetry_clamp = false;
      sweep_charge_asymmetry_clamp = false;
      bank_mos_ot_protect = false;
      sweep_mos_ot_protect = false;
      bank_sc_protect = false;
      sweep_sc_protect = false;
      bank_low_capacity_warn = false;
      sweep_low_capacity_warn = false;
      asymmetry_streak_count = 0;
      asymmetry_clean_count = 0;
      for (uint8_t i = 0; i < 16; i++) {
        pack_ov_protect_latched[i] = false;
        pack_telem[i].online = false;
        pack_telem[i].protect_active = false;
        pack_telem[i].charge_ok = false;
        pack_telem[i].discharge_ok = false;
        pack_miss_count[i] = 0;
      }
      bank_max_cell_mv = 0;
      bank_min_cell_mv = 0xFFFF;
      bank_temp_max = BATTERY_TEMP_DEFAULT;
      bank_temp_min = BATTERY_TEMP_DEFAULT;
      bank_pack_v_delta_10mv = 0;
      can_protect_b0 = 0;
      can_protect_b1 = 0;
      can_alarm_b2 = 0;
      can_alarm_b3 = 0;
      sweep_protect_b0 = 0;
      sweep_protect_b1 = 0;
      sweep_alarm_b2 = 0;
      sweep_alarm_b3 = 0;
      can_dy_p0 = can_dy_p1 = can_dy_p2 = can_dy_p3 = 0;
      can_dy_a4 = can_dy_a5 = can_dy_e6 = 0;
      sweep_dy_p0 = sweep_dy_p1 = sweep_dy_p2 = sweep_dy_p3 = 0;
      sweep_dy_a4 = sweep_dy_a5 = sweep_dy_e6 = 0;
    }

    if (now - last_can >= 1000) {
      last_can = now;
      send_all_frames();
    }

    // LED4 (PC5, CAN): release ~100 ms after the last CAN burst.
    if (can_led_off_ms && (int32_t)(millis() - can_led_off_ms) >= 0) {
      gpio_bit_reset(LED_PCSCAN_PORT, LED_PCSCAN_PIN);
      can_led_off_ms = 0;
    }

    // LED3 (PC4, PCS-485): release ~100 ms after the last mirror/bridge byte.
    if (pcs_led_off_ms && (int32_t)(millis() - pcs_led_off_ms) >= 0) {
      gpio_bit_reset(LED_INV485_PORT, LED_INV485_PIN);
      pcs_led_off_ms = 0;
    }
  }
}
