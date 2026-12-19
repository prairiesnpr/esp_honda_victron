#include "honda_alerts.h"
#include <string.h>

#define W ALERT_SEV_WARNING
#define F ALERT_SEV_FAULT

static const honda_alert_def_t s_defs[] = {
    /* ECU 0x3A2 warnings */
    { ALERT_SRC_ECU, 17, "C-01", "Check engine",            W, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_ECU, 18, "C-A2", "Control unit check",      W, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_ECU, 19, "C-09", "Check CO sensor",         W, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_ECU, 21, "C-10", "CO detected",             W, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_ECU, 24, "C-02", "Check fuel",              W, -1 },
    /* ECU 0x3A2 faults */
    { ALERT_SRC_ECU,  3, "E-03", "Low oil",                 F, DSE_ALM_LOW_OIL },
    { ALERT_SRC_ECU,  4, "E-04", "Oil sensor fault",        F, DSE_ALM_OIL_SENDER },
    { ALERT_SRC_ECU,  5, "E-05", "Overheat",                F, DSE_ALM_OVERHEAT },
    { ALERT_SRC_ECU,  7, "E-07", "RPM abnormal",            F, DSE_ALM_OVERSPEED },
    { ALERT_SRC_ECU, 10, "E-0A", "Starter failure",         F, DSE_ALM_FAIL_START },
    { ALERT_SRC_ECU, 11, "E-10", "Ignition fault",          F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_ECU, 12, "E-70", "BT unit communication",   F, -1 },
    { ALERT_SRC_ECU, 23, "E-0B", "Starter circuit",         F, DSE_ALM_FAIL_START },
    { ALERT_SRC_ECU, 40, "E-50", "CO alert",                F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_ECU, 42, "E-52", "CO detected high",        F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_ECU, 43, "E-53", "CO sensor error",         F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_ECU, 46, "E-56", "CO calibration error",    F, DSE_ALM_ECU_FAILURE },
    /* Inverter 0x3B2 warnings */
    { ALERT_SRC_INV,  8, "C-03", "Check inverter",          W, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_INV, 10, "C-05", "Output current high",     W, DSE_ALM_HIGH_CURRENT },
    { ALERT_SRC_INV, 12, "C-04", "Check load",              W, DSE_ALM_OVERLOAD },
    /* Inverter 0x3B2 faults */
    { ALERT_SRC_INV,  9, "E-12", "Inverter fault",          F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_INV, 11, "E-1E", "Inverter overheat",       F, DSE_ALM_OVERHEAT },
    { ALERT_SRC_INV, 13, "E-13", "Inverter DC fault",       F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_INV, 14, "E-15", "Inverter overcurrent",    F, DSE_ALM_HIGH_CURRENT },
    { ALERT_SRC_INV, 16, "E-16", "Inverter overload",       F, DSE_ALM_OVERLOAD },
    { ALERT_SRC_INV, 17, "E-17", "Inverter voltage fault",  F, DSE_ALM_HIGH_VOLTAGE },
    { ALERT_SRC_INV, 19, "E-19", "Output overvoltage",      F, DSE_ALM_HIGH_VOLTAGE },
    { ALERT_SRC_INV, 20, "E-1A", "Overload shutdown",       F, DSE_ALM_OVERLOAD },
    { ALERT_SRC_INV, 21, "E-1B", "Ground fault",            F, DSE_ALM_EARTH_FAULT },
    { ALERT_SRC_INV, 22, "E-1C", "Inverter communication",  F, DSE_ALM_ECU_FAILURE },
    /* BT unit 0x3A5 faults */
    { ALERT_SRC_BT,   0, "E-71", "BT connection error",     F, -1 },
    { ALERT_SRC_BT,   1, "E-72", "BT communication error",  F, -1 },
    { ALERT_SRC_BT,   3, "E-73", "BT module error",         F, -1 },
};

#define N_DEFS (sizeof(s_defs) / sizeof(s_defs[0]))
_Static_assert(N_DEFS <= HONDA_ALERT_MAX, "HONDA_ALERT_MAX too small");

size_t honda_alerts_def_count(void) { return N_DEFS; }
const honda_alert_def_t *honda_alerts_def(size_t i) { return i < N_DEFS ? &s_defs[i] : NULL; }

static uint64_t mask_for(const bridge_state_t *st, alert_src_t s)
{
    switch (s) {
    case ALERT_SRC_ECU: return st->ecu_error_mask;
    case ALERT_SRC_INV: return st->inv_error_mask;
    default: return st->bt_error_mask;
    }
}

size_t honda_alerts_active(const bridge_state_t *st, uint8_t active[HONDA_ALERT_MAX])
{
    size_t n = 0;
    for (size_t i = 0; i < N_DEFS && n < HONDA_ALERT_MAX; i++) {
        if (mask_for(st, s_defs[i].src) & (1ULL << s_defs[i].bit)) active[n++] = (uint8_t)i;
    }
    return n;
}

void honda_alerts_dse_levels(const bridge_state_t *st, uint8_t levels[DSE_ALM_COUNT])
{
    for (int i = 0; i < DSE_ALM_COUNT; i++) levels[i] = 1;
    /* Honda alerts are only meaningful while the BT link is up. */
    if (!st->honda_connected) return;
    for (size_t i = 0; i < N_DEFS; i++) {
        const honda_alert_def_t *d = &s_defs[i];
        if (d->dse < 0) continue;
        if (!(mask_for(st, d->src) & (1ULL << d->bit))) continue;
        uint8_t lvl = (d->sev == ALERT_SEV_FAULT) ? 3 : 2;
        if (lvl > levels[d->dse]) levels[d->dse] = lvl;
    }
}

uint16_t dse_alarm_id(dse_alarm_t a)
{
    static const uint16_t ids[DSE_ALM_COUNT] = {
        4097, 4113, 4098, 4101, 4102, 4106, 4109, 4110, 4173, 4189
    };
    return a < DSE_ALM_COUNT ? ids[a] : 0;
}

const char *dse_alarm_name(dse_alarm_t a)
{
    static const char *names[DSE_ALM_COUNT] = {
        "Low oil pressure", "Oil pressure sender fault", "High coolant temperature",
        "Over speed", "Fail to start", "Generator high voltage", "Generator high current",
        "Generator earth fault", "ECU failure", "Generator kW Overload"
    };
    return a < DSE_ALM_COUNT ? names[a] : "";
}

const char *honda_alert_src_name(alert_src_t s)
{
    return s == ALERT_SRC_ECU ? "ECU" : (s == ALERT_SRC_INV ? "INV" : "BT");
}

uint16_t honda_alert_src_can_id(alert_src_t s)
{
    return s == ALERT_SRC_ECU ? 0x3A2 : (s == ALERT_SRC_INV ? 0x3B2 : 0x3A5);
}

const char *honda_alert_sev_name(alert_sev_t s)
{
    return s == ALERT_SEV_FAULT ? "fault" : "warning";
}
