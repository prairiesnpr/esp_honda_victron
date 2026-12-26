#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "bridge_state.h"

/* EU3200i (EBKJ) alerts, decoded per CAN frame:
 *   0x3A2 ECU diag, 0x3B2 inverter diag, 0x3A5 BT unit diag.
 * Bit n = byte (n / 8), bit (n % 8), byte 0 = first payload byte (same as
 * the upstream honda_generator _parse_error_bytes). Each frame is checked on
 * its own so inverter warnings are not lost (upstream PushAPI.get_warning_bit
 * only looks at the ECU frame). */
#define HONDA_ALERT_MAX 96

typedef enum {
    ALERT_SRC_ECU = 0,
    ALERT_SRC_INV = 1,
    ALERT_SRC_BT  = 2,
    ALERT_SRC_POLL_Z44A_WARN  = 3,
    ALERT_SRC_POLL_Z44A_FAULT = 4,
    ALERT_SRC_POLL_Z37A_WARN  = 5,
    ALERT_SRC_POLL_Z37A_FAULT = 6,
} alert_src_t;

typedef enum {
    ALERT_SEV_WARNING = 0,  /* C- codes */
    ALERT_SEV_FAULT   = 1,  /* E- codes */
} alert_sev_t;

/* DSE 4620 alarm slots we drive (values 1 = inactive, 2 = warning, 3 = shutdown) */
typedef enum {
    DSE_ALM_LOW_OIL = 0,        /* 4097 Low oil pressure */
    DSE_ALM_OIL_SENDER,         /* 4113 Oil pressure sender fault */
    DSE_ALM_OVERHEAT,           /* 4098 High coolant temperature */
    DSE_ALM_OVERSPEED,          /* 4101 Over speed */
    DSE_ALM_FAIL_START,         /* 4102 Fail to start */
    DSE_ALM_HIGH_VOLTAGE,       /* 4106 Generator high voltage */
    DSE_ALM_HIGH_CURRENT,       /* 4109 Generator high current */
    DSE_ALM_EARTH_FAULT,        /* 4110 Generator earth fault */
    DSE_ALM_ECU_FAILURE,        /* 4173 ECU failure */
    DSE_ALM_OVERLOAD,           /* 4189 Generator kW Overload */
    DSE_ALM_COUNT
} dse_alarm_t;

typedef struct {
    alert_src_t src;
    uint8_t bit;
    const char *code;
    const char *name;
    alert_sev_t sev;
    int8_t dse;          /* dse_alarm_t or -1 */
} honda_alert_def_t;

size_t honda_alerts_def_count(void);
const honda_alert_def_t *honda_alerts_def(size_t i);

/* Fill active[] (indices into the def table). Returns count. */
size_t honda_alerts_active(const bridge_state_t *st, uint8_t active[HONDA_ALERT_MAX]);

/* Highest DSE alarm level (1/2/3) per slot from active Honda alerts. */
void honda_alerts_dse_levels(const bridge_state_t *st, uint8_t levels[DSE_ALM_COUNT]);
uint16_t dse_alarm_id(dse_alarm_t a);
const char *dse_alarm_name(dse_alarm_t a);
const char *honda_alert_src_name(alert_src_t s);
uint16_t honda_alert_src_can_id(alert_src_t s);
const char *honda_alert_sev_name(alert_sev_t s);
