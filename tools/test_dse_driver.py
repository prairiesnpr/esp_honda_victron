#!/usr/bin/env python3
"""
End-to-end verification of our DSE 4620 register map & alarm nibble layout
against Victron's actual dbus-modbus-client/dse.py (DSE4xxx_Generator).
"""
import os
import sys
import struct
import threading
import socketserver

# Path to a checkout of victronenergy/dbus-modbus-client (override with the env var).
DBUS_CLIENT_DIR = os.environ.get(
    "DBUS_MODBUS_CLIENT_DIR",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "dbus-modbus-client"),
)
sys.path.insert(0, DBUS_CLIENT_DIR)

# Stub dbus/vedbus modules so Victron's dse.py imports cleanly on Linux without D-Bus
import types

class _FakeDbusService(dict):
    def __init__(self, name, bus=None, register=False):
        super().__init__()
        self.name = name
    def add_path(self, path, value=None, **kw):
        self[path] = value
    def add_mandatory_paths(self, **kw):
        pass
    def register(self):
        pass

vedbus = types.ModuleType("vedbus")
vedbus.VeDbusService = _FakeDbusService
vedbus.VeDbusItemImport = object
vedbus.ServiceContext = object
sys.modules["vedbus"] = vedbus

settingsdevice = types.ModuleType("settingsdevice")
class _FakeSettings:
    def __init__(self, *a, **kw): pass
    def __getitem__(self, k): return ""
settingsdevice.SettingsDevice = _FakeSettings
sys.modules["settingsdevice"] = settingsdevice

dbus = types.ModuleType("dbus")
dbus.SystemBus = lambda: None
dbus.SessionBus = lambda: None
dbus.Int32 = int
dbus.UInt32 = int
dbus.Double = float
dbus.String = str
sys.modules["dbus"] = dbus

from pymodbus.client.sync import ModbusTcpClient
import dse  # Victron dbus-modbus-client DSE driver

# Mirrors the register/alarm/SCF logic in main/modbus_dse.c
STATE = {
    "connected": True,
    "running": True,
    "power_w": 1850,
    "voltage_v": 120,
    "current_a": 15.4,
    "hours": 142,
    "fuel_pct": 62,
    "low_fuel_warn": False,
    "oil_due": False,
    "overload_warn": False,
    "stops_sent": 0,
}

def read_dse_reg(addr):
    running = STATE["connected"] and STATE["running"]
    pwr = STATE["power_w"] if running else 0
    v10 = (STATE["voltage_v"] * 10) if running else 0
    i10 = int(round(STATE["current_a"] * 10)) if running else 0
    freq10 = 600 if running else 0
    load_pct = int((pwr * 1000) // 3200) if running else 0
    hours_s = STATE["hours"] * 3600

    if addr == 768: return 1
    if addr == 769: return 4620
    if addr == 770: return 0x0012
    if addr == 771: return 0x3456
    if addr == 772: return 1  # Auto
    if addr == 1027: return STATE["fuel_pct"]
    if addr == 1031: return freq10
    if addr == 1032: return (v10 >> 16) & 0xFFFF
    if addr == 1033: return v10 & 0xFFFF
    if addr == 1044: return (i10 >> 16) & 0xFFFF
    if addr == 1045: return i10 & 0xFFFF
    if addr == 1052: return (pwr >> 16) & 0xFFFF
    if addr == 1053: return pwr & 0xFFFF
    if addr == 1408: return 3 if running else 0
    if addr == 1536: return (pwr >> 16) & 0xFFFF
    if addr == 1537: return pwr & 0xFFFF
    if addr == 1558: return load_pct
    if addr == 1798: return (hours_s >> 16) & 0xFFFF
    if addr == 1799: return hours_s & 0xFFFF
    if 2049 <= addr <= 2073:
        reg = 0x1111
        # Exact DSE4xxx alarm indices verified against dbus-modbus-client/dse.py
        if addr == 2055 and STATE["low_fuel_warn"]:
            reg = (reg & ~0x00F0) | 0x0020  # idx 26 (0x101A Low fuel level) -> nibble 2 = Warning(2)
        if addr == 2059 and STATE["oil_due"]:
            reg = (reg & ~0x0F00) | 0x0200  # idx 41 (0x1029 Maintenance due) -> nibble 1 = Warning(2)
        if addr == 2072 and STATE["overload_warn"]:
            reg = (reg & ~0x0F00) | 0x0200  # idx 93 (0x105D Generator kW Overload) -> nibble 1 = Warning(2)
        return reg
    if addr == 4096: return 0x4000
    if addr == 4098: return 0xC000
    return 0

def handle_scf(cmd, comp):
    if (cmd ^ comp) != 0xFFFF:
        return False
    if cmd == 35733:  # Stop
        if STATE["connected"] and STATE["running"]:
            STATE["stops_sent"] += 1
            STATE["running"] = False
    return True

class ModbusHandler(socketserver.BaseRequestHandler):
    def handle(self):
        while True:
            hdr = self.request.recv(7)
            if len(hdr) < 7:
                break
            tid, pid, length, uid = struct.unpack(">HHHB", hdr)
            pdu = self.request.recv(length - 1)
            fc = pdu[0]
            if fc in (3, 4):
                start, count = struct.unpack(">HH", pdu[1:5])
                regs = [read_dse_reg(start + i) for i in range(count)]
                body = struct.pack(">BB", fc, count * 2) + b"".join(struct.pack(">H", r) for r in regs)
            elif fc == 16:
                start, count, bc = struct.unpack(">HHB", pdu[1:6])
                vals = struct.unpack(f">{count}H", pdu[6:6 + bc])
                if start == 4104 and count == 2:
                    handle_scf(vals[0], vals[1])
                body = struct.pack(">BHH", fc, start, count)
            else:
                body = struct.pack(">BB", fc | 0x80, 1)
            resp = struct.pack(">HHHB", tid, pid, len(body) + 1, uid) + body
            self.request.sendall(resp)

class ReusableTCPServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True

def main():
    srv = ReusableTCPServer(("127.0.0.1", 15020), ModbusHandler)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
        client = ModbusTcpClient("127.0.0.1", port=15020)
        assert client.connect(), "Failed to connect to mock Modbus server"

        # 1. Verify Victron DSE4xxx_Generator reads model & telemetry
        ident = client.read_holding_registers(768, 2, unit=1)
        assert ident.registers == [1, 4620], f"Bad identity: {ident.registers}"

        # Decode using Victron's exact DSE4xxx_Generator register list
        class _Spec:
            unit = 1
            method = "tcp"
            target = "127.0.0.1:15020"
            def __str__(self): return "tcp:127.0.0.1:15020:1"
        client.unit = 1
        client.get = lambda: client
        client.put = lambda: None
        client.read_registers = lambda start, count, access=None, unit=1: client.read_holding_registers(start, count, unit=unit)
        dev = dse.DSE4xxx_Generator(_Spec(), client, "1-4620")
        dev.dbus = _FakeDbusService("com.victronenergy.genset.dse_test")
        dev.error_ids = [None] * 8
        for i in range(8): dev.dbus[f"/Error/{i}/Id"] = ""
        dev.device_init()
        data = {}
        for reg in dev.data_regs:
            rr = client.read_holding_registers(reg.base, reg.count, unit=1)
            assert not rr.isError(), f"Read error at {reg.base}"
            reg.decode(rr.registers)
            if getattr(reg, "name", None):
                data[reg.name] = reg.value

        print("Decoded telemetry via Victron DSE4xxx_Generator:")
        for k in sorted(data):
            if data[k] is not None:
                print(f"  {k}: {data[k]}")

        assert data["/Ac/Power"] == 1850
        assert data["/Ac/L1/Voltage"] == 120.0
        assert abs(data["/Ac/L1/Current"] - 15.4) < 0.05
        assert data["/Ac/Frequency"] == 60.0
        assert data["/Engine/OperatingHours"] == 142 * 3600
        assert data["/StatusCode"] == 8
        assert abs(data["/Engine/Load"] - 57.8) < 0.2

        # 2. Verify all 3 DSE warnings decode via Victron's alarm register map
        STATE["low_fuel_warn"] = True
        STATE["oil_due"] = True
        STATE["overload_warn"] = True
        rr = client.read_holding_registers(2049, 25, unit=1)
        alarms_seen = {}
        for reg in dev.data_regs:
            if reg.base == 2049:
                reg.decode(rr.registers)
                alarms_seen[reg.name] = reg.value
        print("Decoded Victron error_ids:", [x for x in dev.error_ids if x])
        assert sorted(x for x in dev.error_ids if x) == [("w", 4122), ("w", 4137), ("w", 4189)]
        # Check raw nibbles match Victron's DSE4xxx alarm table
        assert dse.DSE4xxx_Generator.alarm_base == 2049
        assert rr.registers[2055 - 2049] == 0x1121  # Low fuel (0x101A)
        assert rr.registers[2059 - 2049] == 0x1211  # Maintenance due (0x1029)
        assert rr.registers[2072 - 2049] == 0x1211  # Overload (0x105D)

        # 3. Verify Stop Safety
        # Bad ones'-complement must NOT stop
        client.write_registers(4104, [35733, 0x0000], unit=1)
        assert STATE["stops_sent"] == 0 and STATE["running"] is True
        # Valid stop while running MUST stop
        client.write_registers(4104, [35733, 65535 - 35733], unit=1)
        assert STATE["stops_sent"] == 1 and STATE["running"] is False
        # Valid stop while ALREADY stopped must NOT send another BLE stop
        client.write_registers(4104, [35733, 65535 - 35733], unit=1)
        assert STATE["stops_sent"] == 1

        print("All DSE 4620 verification checks passed.")
        client.close()
    finally:
        srv.shutdown()

if __name__ == "__main__":
    main()
