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

    /* Poll Z44A (EU2200i) warnings (C10) & faults (D10..D11) */
    { ALERT_SRC_POLL_Z44A_WARN,   2, "C-03", "Check inverter",          W, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z44A_WARN,   3, "C-04", "Check load",              W, DSE_ALM_OVERLOAD },
    { ALERT_SRC_POLL_Z44A_FAULT,  1, "E-12", "Inverter fault",          F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z44A_FAULT,  3, "E-13", "Inverter DC fault",       F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z44A_FAULT,  5, "E-15", "Inverter overcurrent",    F, DSE_ALM_HIGH_CURRENT },
    { ALERT_SRC_POLL_Z44A_FAULT,  6, "C-2A", "Overspeed",               F, DSE_ALM_OVERSPEED },
    { ALERT_SRC_POLL_Z44A_FAULT,  7, "E-16", "Inverter overload",       F, DSE_ALM_OVERLOAD },
    { ALERT_SRC_POLL_Z44A_FAULT, 10, "E-17", "Inverter voltage fault",  F, DSE_ALM_HIGH_VOLTAGE },
    { ALERT_SRC_POLL_Z44A_FAULT, 12, "E-19", "Output overvoltage",      F, DSE_ALM_HIGH_VOLTAGE },
    { ALERT_SRC_POLL_Z44A_FAULT, 13, "E-1A", "Overload shutdown",       F, DSE_ALM_OVERLOAD },
    { ALERT_SRC_POLL_Z44A_FAULT, 14, "E-1B", "Ground fault",            F, DSE_ALM_EARTH_FAULT },

    /* Poll Z37A (EU7000is) warnings (C10..C11) & faults (D10..D16) */
    { ALERT_SRC_POLL_Z37A_WARN,   0, "C-01", "Check engine",            W, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_WARN,   1, "C-02", "Check fuel",              W, -1 },
    { ALERT_SRC_POLL_Z37A_WARN,   2, "C-03", "Check inverter",          W, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_WARN,   3, "C-04", "Check load",              W, DSE_ALM_OVERLOAD },
    { ALERT_SRC_POLL_Z37A_WARN,   4, "C-05", "Output current high",     W, DSE_ALM_HIGH_CURRENT },
    { ALERT_SRC_POLL_Z37A_WARN,   5, "C-06", "Overcurrent (slave)",     W, DSE_ALM_HIGH_CURRENT },
    { ALERT_SRC_POLL_Z37A_WARN,   6, "C-07", "Overvoltage (slave)",     W, DSE_ALM_HIGH_VOLTAGE },
    { ALERT_SRC_POLL_Z37A_WARN,   7, "C-08", "Short overcurrent (slv)", W, DSE_ALM_HIGH_CURRENT },
    { ALERT_SRC_POLL_Z37A_WARN,   8, "C-09", "Check CO sensor",         W, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_WARN,   9, "C-10", "CO detected",             W, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT,  0, "E-00", "Starter fault",           F, DSE_ALM_FAIL_START },
    { ALERT_SRC_POLL_Z37A_FAULT,  1, "E-01", "Starter stuck on",        F, DSE_ALM_FAIL_START },
    { ALERT_SRC_POLL_Z37A_FAULT,  2, "E-02", "Battery voltage fault",   F, -1 },
    { ALERT_SRC_POLL_Z37A_FAULT,  8, "E-03", "Low oil",                 F, DSE_ALM_LOW_OIL },
    { ALERT_SRC_POLL_Z37A_FAULT,  9, "E-04", "Oil sensor fault",        F, DSE_ALM_OIL_SENDER },
    { ALERT_SRC_POLL_Z37A_FAULT, 10, "E-50", "CO alert",                F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 11, "E-51", "Atm pressure sensor",     F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 12, "E-0A", "Starter failure",         F, DSE_ALM_FAIL_START },
    { ALERT_SRC_POLL_Z37A_FAULT, 13, "E-53", "CO sensor error",         F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 14, "E-56", "CO calibration error",    F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 16, "E-05", "Overheat",                F, DSE_ALM_OVERHEAT },
    { ALERT_SRC_POLL_Z37A_FAULT, 17, "E-06", "Generator pulse fault",   F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 18, "E-07", "RPM abnormal",            F, DSE_ALM_OVERSPEED },
    { ALERT_SRC_POLL_Z37A_FAULT, 20, "E-10", "Ignition fault",          F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 21, "E-11", "Inverter comm (master)",  F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 22, "E-20", "Inv-GCU comm (slave)",    F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 23, "E-21", "Inverter comm (slave)",   F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 24, "E-12", "Inverter fault",          F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 25, "E-13", "Inverter DC fault",       F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 26, "E-1E", "Inverter overheat",       F, DSE_ALM_OVERHEAT },
    { ALERT_SRC_POLL_Z37A_FAULT, 27, "E-15", "Inverter overcurrent",    F, DSE_ALM_HIGH_CURRENT },
    { ALERT_SRC_POLL_Z37A_FAULT, 28, "E-16", "Inverter overload",       F, DSE_ALM_OVERLOAD },
    { ALERT_SRC_POLL_Z37A_FAULT, 32, "E-17", "Inverter voltage fault",  F, DSE_ALM_HIGH_VOLTAGE },
    { ALERT_SRC_POLL_Z37A_FAULT, 33, "E-19", "Output overvoltage",      F, DSE_ALM_HIGH_VOLTAGE },
    { ALERT_SRC_POLL_Z37A_FAULT, 34, "E-1A", "Overload shutdown",       F, DSE_ALM_OVERLOAD },
    { ALERT_SRC_POLL_Z37A_FAULT, 35, "E-1B", "Ground fault",            F, DSE_ALM_EARTH_FAULT },
    { ALERT_SRC_POLL_Z37A_FAULT, 36, "E-1C", "Inverter communication",  F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 40, "E-22", "Overcurrent shut (slv)",  F, DSE_ALM_HIGH_CURRENT },
    { ALERT_SRC_POLL_Z37A_FAULT, 41, "E-23", "Overvoltage shut (slv)",  F, DSE_ALM_HIGH_VOLTAGE },
    { ALERT_SRC_POLL_Z37A_FAULT, 42, "E-2E", "Short overcurrent (slv)", F, DSE_ALM_HIGH_CURRENT },
    { ALERT_SRC_POLL_Z37A_FAULT, 43, "E-25", "Power mod overheat (slv)",F, DSE_ALM_OVERHEAT },
    { ALERT_SRC_POLL_Z37A_FAULT, 44, "E-26", "A/D input fault (slave)", F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 48, "E-27", "FET open circuit (slv)",  F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 49, "E-29", "FET short circuit (slv)", F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 50, "E-2A", "Diode short (slave)",     F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 51, "E-2B", "SCR short (slave)",       F, DSE_ALM_ECU_FAILURE },
    { ALERT_SRC_POLL_Z37A_FAULT, 52, "E-2C", "Inv memory fault (slv)",  F, DSE_ALM_ECU_FAILURE },
};

#define N_DEFS (sizeof(s_defs) / sizeof(s_defs[0]))
_Static_assert(N_DEFS <= HONDA_ALERT_MAX, "HONDA_ALERT_MAX too small");

size_t honda_alerts_def_count(void) { return N_DEFS; }
const honda_alert_def_t *honda_alerts_def(size_t i) { return i < N_DEFS ? &s_defs[i] : NULL; }

static uint64_t mask_for(const bridge_state_t *st, alert_src_t s)
{
    if (!st->is_poll_protocol) {
        switch (s) {
        case ALERT_SRC_ECU: return st->ecu_error_mask;
        case ALERT_SRC_INV: return st->inv_error_mask;
        case ALERT_SRC_BT:  return st->bt_error_mask;
        default: return 0;
        }
    }
    switch (s) {
    case ALERT_SRC_POLL_Z44A_WARN:  return (st->poll_engine_unit == 1) ? st->poll_warnings_mask : 0;
    case ALERT_SRC_POLL_Z44A_FAULT: return (st->poll_engine_unit == 1) ? st->poll_faults_mask : 0;
    case ALERT_SRC_POLL_Z37A_WARN:  return (st->poll_engine_unit == 2) ? st->poll_warnings_mask : 0;
    case ALERT_SRC_POLL_Z37A_FAULT: return (st->poll_engine_unit == 2) ? st->poll_faults_mask : 0;
    default: return 0;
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
    switch (s) {
    case ALERT_SRC_ECU: return "ECU";
    case ALERT_SRC_INV: return "INV";
    case ALERT_SRC_BT:  return "BT";
    case ALERT_SRC_POLL_Z44A_WARN:
    case ALERT_SRC_POLL_Z37A_WARN:  return "DIAG-W";
    case ALERT_SRC_POLL_Z44A_FAULT:
    case ALERT_SRC_POLL_Z37A_FAULT: return "DIAG-F";
    default: return "UNK";
    }
}

uint16_t honda_alert_src_can_id(alert_src_t s)
{
    switch (s) {
    case ALERT_SRC_ECU: return 0x3A2;
    case ALERT_SRC_INV: return 0x3B2;
    case ALERT_SRC_BT:  return 0x3A5;
    default: return 0;
    }
}

const char *honda_alert_sev_name(alert_sev_t s)
{
    return s == ALERT_SEV_FAULT ? "fault" : "warning";
}
