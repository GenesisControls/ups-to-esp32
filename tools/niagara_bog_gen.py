# Niagara N4.15 Modbus TCP device for the UPS map.
# Schema taken from a REAL exported device of the owner's:
#   .../NiagaraKitControlLogic/ModBus/DCW_BoosterPump.bog
# What the first attempt got wrong: version="1.0" (that is the PALETTE version,
# not the on-disk bog version) and dataAddress written as a scalar. It is a
# COMPLEX type, mc:FlexAddress, with addressFormat and address children.
# addressFormat=modbus uses the 5-digit 0x/1x/3x/4x form, which encodes the
# register type AND the 1-based origin, so no registerType property is needed
# (the driver derives it -- determineRegisterType).
import csv, io, os, sys, zipfile

# Same name the checker uses, so the two cannot be pointed at different
# directories and each report on a file the other never saw.
OUT = os.environ.get("UPS_BOG_DIR") or (sys.argv[1] if len(sys.argv) > 1 else "")
if not OUT or not os.path.isdir(OUT):
    sys.exit("CANNOT RUN: set UPS_BOG_DIR, or pass the output directory as "
             "argv[1]. Got: %r" % (OUT or None))

D0_NOTE = ("Raw OL bit on this adapter: Online stays TRUE on OL OFF and OL BYPASS, so "
           "ALWAYS wire discrete 10 (OutputNotProtecting) alongside it - that is the point "
           "which states an unprotected load. Raw is safe HERE because this adapter serves "
           "discrete 10 and register 13. The Windows/Pi bridge GUARDS discrete 0 instead, "
           "because it serves neither. Ruled 2026-12-11: align all three projects on raw, "
           "DEFERRED UNTIL AFTER THE INSTALL - so through commissioning this one address "
           "answers differently per project in the bypass case. Every other address agrees.")

# name, trueText, falseText, alarm, note
DISCRETES = [
    ("Online",              "Online",        "Not online",   "",               D0_NOTE),
    ("OnBattery",           "ON BATTERY",    "Normal",       "Alarm on true",  "The point this whole job exists for"),
    ("LowBattery",          "LOW BATTERY",   "Normal",       "Alarm on true",  "UPS reports LB - shutdown imminent"),
    ("ReplaceBattery",      "Replace",       "Normal",       "Alarm on true",  "UPS reports RB - maintenance ticket"),
    ("Overload",            "OVERLOAD",      "Normal",       "Alarm on true",  "UPS reports OVER"),
    ("UpsCommOk",           "Comm OK",       "COMM LOST",    "Alarm on false", "False = the adapter cannot read the UPS; every other point is stale"),
    ("AvrBoostActive",      "Boosting",      "Normal",       "",               "Mains below the transfer window. Read with registers 10/11"),
    ("AvrTrimActive",       "Trimming",      "Normal",       "",               "Mains above the transfer window. Read with registers 10/11"),
    ("Charging",            "Charging",      "Not charging", "",               "UPS reports CHRG"),
    ("BatteryAgeAlarm",     "Battery aged",  "Normal",       "Alarm on true",  "Computed from register 8 and a configured service life"),
    ("OutputNotProtecting", "NOT PROTECTING","Protecting",   "Alarm on true",  "OFF or BYPASS - the load is NOT on the UPS"),
]

# offset, name, scale, units, alarm, note
REGISTERS = [
    (0,  "BatteryCharge",          1,   "%",      "",         "65535 = not reported or comm lost"),
    (1,  "RuntimeRemaining",       1,   "min",    "",         "Register is SECONDS; this point DISPLAYS MINUTES by unit conversion. DANGER: 65535 (not reported, or comm loss) therefore shows as 1092 min = 18 h, which reads as a healthy UPS. Every other sentinel is absurd on sight (65535 %, 6553.5 V); this one is not. Do NOT alarm on low runtime alone - gate on UpsCommOk false, and treat 1092 min as invalid"),
    (2,  "Load",                   1,   "%",      "",         "Percent of UPS capacity. 65535 = not reported or comm lost"),
    (3,  "InputVoltage",           0.1, "V",      "",         "Register is volts x10; conversion 0.1 applied in the point"),
    (4,  "OutputVoltage",          0.1, "V",      "",         "Register is volts x10; conversion 0.1 applied in the point"),
    (5,  "BatteryVoltage",         0.1, "V",      "",         "Register is volts x10; conversion 0.1 applied in the point"),
    (6,  "Heartbeat",              1,   "",       "Watchdog", "Advances every poll; wraps 0-65534. Both tracks default to 65535 on comm loss, so frozen = adapter dead OR UPS link down - read UpsCommOk to tell which"),
    (7,  "StatusBits",             1,   "",       "",         "bit0 online, bit1 on battery, bit2 low battery, bit3 replace battery, bit4 overload, bit5 comm ok. BITS 0-5 ONLY. Reads 0 on comm loss, NOT 65535"),
    (8,  "DaysSinceBatteryChange", 1,   "d",      "",         "From the UPS mfr date if it has one, else a configured date"),
    (9,  "SelfTestResult",         1,   "",       "",         "1 done-passed, 2 done-warning, 3 failed, 4 IN PROGRESS, 5 ABORTED, 6 scheduled, 7 no test/unknown, 65535 not reported. 4/5 are deliberately NOT RFC 1628 order - do not align them"),
    (10, "InputTransferLow",       0.1, "V",      "",         "Bottom of the AVR transfer window. Static per unit. Volts x10"),
    (11, "InputTransferHigh",      0.1, "V",      "",         "Top of the AVR transfer window. Static per unit. Volts x10"),
    (12, "Beeper",                 1,   "",       "",         "1 disabled, 2 enabled, 3 muted, 65535 not reported"),
    (13, "UpsState",               1,   "",       "",         "1 normal, 2 self-test, 3 calibrating, 4 on battery, 5 not protecting, 6 unknown, 65535 not reported. Worst-first. 6 = readable but nothing fits: the adapter saying 'I do not know' rather than 'all fine'"),
    (16, "FirmwareVersion",        1,   "",       "",         "major x100 + minor"),
    (17, "RestartCounter",         1,   "",       "",         "Increments on every adapter restart"),
    (18, "LastRestartReason",      1,   "",       "",         "Track-specific. ESP32: esp_reset_reason_t PLUS ONE. 1 unknown, 2 power-on, 3 external pin, 4 software restart, 5 panic, 6 interrupt watchdog, 7 task watchdog, 8 other watchdog, 9 deep sleep, 10 brownout, 11 SDIO, 12 USB peripheral, 13 JTAG, 14 eFuse error, 15 power glitch, 16 CPU lockup, 65535 not reported. The Python bridge has no equivalent and publishes 65535"),
]


# Writable command coils -- out_modbus.c:23-40. These are NOT in the contract
# register map; the firmware's own comment calls the address PROVISIONAL until
# the other track allocates it. Coils self-clear, so each is a momentary trigger.
# Coil n -> 5-digit 0x address n+1, the same 1-based convention as the discretes
# the owner has already confirmed working at 10001+n.
COMMANDS = [
    ("StartSelfTest", 100, "Start", "Idle", "Quick self-test: seconds on battery. Rate limited. Self-clears"),
    ("StartDeepTest", 101, "Start", "Idle", "DEEP test: runtime calibration, runs the battery down to low battery. Has its own opt-in guard (deep_test_allowed) and may be refused on low charge. Self-clears"),
    ("StopTest",      102, "Stop",  "Idle", "Aborts whatever is running. The safe one, never rate limited. Use THIS to prove the coil mapping before trusting the other two. Self-clears"),
]


# Enumerated registers -- the four the firmware publishes as BACnet MSIs
# (MSI10/13/14/19 for registers 9/12/13/18), so Modbus now reads identically.
# Labels are taken from out_bacnet.c's own state tables, not invented:
# SELFTEST_STATES, BEEPER_STATES, UPS_STATE_STATES, RESTART_STATES.
# Tags are camelCase because a Baja enum tag cannot carry a space or a comma,
# and "Done, warning" would otherwise break the {a=1,b=2} range encoding.
# 65535 is included in every range so a not-reported value shows as a named
# state rather than an out-of-range ordinal.
ENUMS = {
    9:  [("passed", 1), ("doneWarning", 2), ("failed", 3), ("inProgress", 4),
         ("aborted", 5), ("scheduled", 6), ("unknown", 7), ("notReported", 65535)],
    12: [("disabled", 1), ("enabled", 2), ("muted", 3), ("notReported", 65535)],
    13: [("normal", 1), ("selfTestRunning", 2), ("calibrationRunning", 3),
         ("onBattery", 4), ("notProtecting", 5), ("unknown", 6), ("notReported", 65535)],
    18: [("unknown", 1), ("powerOn", 2), ("externalPin", 3), ("softwareRestart", 4),
         ("panic", 5), ("interruptWatchdog", 6), ("taskWatchdog", 7), ("otherWatchdog", 8),
         ("deepSleep", 9), ("brownout", 10), ("sdio", 11), ("usbPeripheral", 12),
         ("jtag", 13), ("efuseError", 14), ("powerGlitch", 15), ("cpuLockup", 16),
         ("notReported", 65535)],
}

def erange(off):
    return "range=E:{%s}" % ",".join("%s=%d" % (t, o) for t, o in ENUMS[off])

# ---------------- CSV ----------------
cols = ["Name", "ModbusFunction", "RegisterType", "Address (0-based)", "NiagaraAddress",
        "NiagaraPointType", "DataType", "Scale", "Units", "Alarm", "Notes"]


rows = []
for off, (name, _t, _f, alarm, note) in enumerate(DISCRETES):
    rows.append({"Name": name, "ModbusFunction": "FC2", "RegisterType": "Discrete Input",
                 "Address (0-based)": off, "NiagaraAddress": 10001 + off,
                 "NiagaraPointType": "BooleanPoint", "DataType": "bit", "Scale": 1,
                 "Units": "", "Alarm": alarm, "Notes": note})
for off, name, scale, units, alarm, note in REGISTERS:
    rows.append({"Name": name, "ModbusFunction": "FC4", "RegisterType": "Input Register",
                 "Address (0-based)": off, "NiagaraAddress": 30001 + off,
                 "NiagaraPointType": ("EnumPoint" if off in ENUMS
                                      else "NumericPoint"),
                 "DataType": "uint16", "Scale": scale,
                 "Units": units, "Alarm": alarm, "Notes": note})
for name, coil, _t, _f, note in COMMANDS:
    rows.append({"Name": name, "ModbusFunction": "FC5 (write)", "RegisterType": "Coil",
                 "Address (0-based)": coil, "NiagaraAddress": coil,
                 "NiagaraPointType": "BooleanWritable", "DataType": "bit", "Scale": 1,
                 "Units": "", "Alarm": "", "Notes": note})
with open(os.path.join(OUT, "UPS-Niagara-Points.csv"), "w", newline="", encoding="utf-8") as fh:
    w = csv.DictWriter(fh, fieldnames=cols); w.writeheader()
    for r in rows: w.writerow(r)


# Facet strings lifted verbatim from his own stations, so the dimension strings are
# real. Any unit without a verified example (days, counts, bits, enums) gets no units
# facet rather than a guessed one.
FACETS = {
    # (point facet = what the operator sees, device facet = what the UPS sends).
    # Decided: always set the device facet as well, so the conversion is explicit
    # rather than implied. Strings come from his own stations and from
    # Niagara-4.15.4.24/defaults/units.xml -- "day" has scale 86400, following
    # the same shape as the "hour" facet verified in a real station bog.
    "%":   ("units=u:percent;%;;;|precision=i:0",                "units=u:percent;%;;;"),
    "min": ("units=u:minute;min;(s);*60.0;|precision=i:0",       "units=u:second;s;(s);;"),
    "V":   ("units=u:volt;V;(m2)(kg)(s-3)(A-1);;|precision=i:1", "units=u:volt;V;(m2)(kg)(s-3)(A-1);;"),
    "d":   ("units=u:day;day;(s);*86400.0;|precision=i:0",       "units=u:day;day;(s);*86400.0;"),
}

def enum_label(tag):
    """selfTestRunning -> Self test running. Readable, still recognisable
    against the firmware's own names and the CSV's Notes column."""
    import re as _re
    return _re.sub(r"(?<!^)(?=[A-Z])", " ", tag).lower().capitalize()


def enum_range(off):
    """range=E:{Label=ordinal,...} -- the encoding a working Niagara station
    uses. The default range is what made these read 0: a value outside it has
    nowhere to land, so 65535 is in here too."""
    return ",".join("%s=%d" % (enum_label(t).replace(" ", "$20"), v)
                    for t, v in ENUMS[off])


# ---------------- BOG ----------------
# Two devices from ONE point list, so they cannot drift from each other or the CSV.
# BModbusAsyncDevice and BModbusTcpDevice both extend modbusCore's ModbusClientDevice,
# so everything below the device element -- points ext, folders, points, proxy exts,
# FlexAddress -- is identical. Only the device element differs.
DEVICES = [
    ("UPS-ModbusTcp.bog", 'm="mt=modbusTcp" t="mt:ModbusTcpDevice"'),
    ("UPS-ModbusRtu.bog", 'm="ma=modbusAsync" t="ma:ModbusAsyncDevice"'),
]

# Per device, because these are NOT points and the cut's point filter cannot
# see them. Introducing the adapter's values into the bridge cut is exactly the
# defect this table exists to prevent.
DEVICE_CFG = {
    "UPS-ModbusTcp.bog":          (4, 30017),   # the adapter
    "UPS-ModbusRtu.bog":          (4, 30017),   # the adapter
    "UPS-ModbusTcp-Bridge14.bog": (1, 30007),   # the Windows bridge
}


def emit(fname, devattr):
    slave, ping = DEVICE_CFG[fname]
    n = [0]
    def nh():
        n[0] += 1
        return "%x" % n[0]
    x = io.StringIO()
    x.write('<?xml version="1.0" encoding="UTF-8"?>\n')
    x.write('<bajaObjectGraph version="4.0" reversibleEncodingKeySource="none" '
            'FIPSEnabled="false" reversibleEncodingValidator="[null.1]=" >\n')
    x.write('<p h="%s" m="b=baja" t="b:UnrestrictedFolder">\n' % nh())
    x.write(' <!-- /UPS -->\n')
    x.write(' <p n="UPS" h="%s" %s>\n' % (nh(), devattr))
    x.write('  <p n="deviceAddress" v="%d"/>\n' % slave)
    x.write('  <p n="pingAddress" m="mc=modbusCore" t="mc:FlexAddress">\n')
    x.write('   <p n="addressFormat" t="mc:AddressFormatEnum" v="modbus"/>\n')
    x.write('   <p n="address" v="%d"/>\n' % ping)
    x.write('  </p>\n')
    x.write('  <p n="pingAddressRegType" t="mc:RegisterTypeEnum" v="input"/>\n')
    x.write('  <p n="points" h="%s" t="mc:ModbusClientPointDeviceExt">\n' % nh())

    x.write('   <p n="Discretes" h="%s" t="mc:ModbusClientPointFolder">\n' % nh())
    first = True
    for off, (name, tt, ft, _a, _n) in enumerate(DISCRETES):
        mod = ' m="c=control"' if first else ''
        first = False
        x.write('    <!-- /UPS/points/Discretes/%s -->\n' % name)
        x.write('    <p n="%s" h="%s"%s t="c:BooleanPoint">\n' % (name, nh(), mod))
        x.write('     <p n="facets" t="b:Facets" v="trueText=s:%s|falseText=s:%s"/>\n' % (tt, ft))
        x.write('     <p n="proxyExt" h="%s" t="mc:ModbusClientBooleanProxyExt">\n' % nh())
        x.write('      <p n="dataAddress" t="mc:FlexAddress">\n')
        x.write('       <p n="addressFormat" t="mc:AddressFormatEnum" v="modbus"/>\n')
        x.write('       <p n="address" v="%d"/>\n' % (10001 + off))
        x.write('      </p>\n     </p>\n    </p>\n')
    x.write('   </p>\n')

    x.write('   <p n="Registers" h="%s" t="mc:ModbusClientPointFolder">\n' % nh())
    firstconv = True
    for off, name, scale, units, _a, _n in REGISTERS:
        x.write('    <!-- /UPS/points/Registers/%s -->\n' % name)
        if off in ENUMS:
            # EnumBits is the only enum proxy ext modbusCore ships for a
            # client; it carries no beginningBit/numberOfBits (those are on
            # the NumericBits ext), so it maps the whole register through the
            # range facet below.
            x.write('    <p n="%s" h="%s" t="c:EnumPoint">\n' % (name, nh()))
            x.write('     <p n="facets" t="b:Facets" v="range=E:{%s}"/>\n'
                    % enum_range(off))
            x.write('     <p n="proxyExt" h="%s" '
                    't="mc:ModbusClientEnumBitsProxyExt">\n' % nh())
            x.write('      <p n="deviceFacets" t="b:Facets" v="range=E:{}"/>\n')
            x.write('      <p n="dataAddress" t="mc:FlexAddress">\n')
            x.write('       <p n="addressFormat" t="mc:AddressFormatEnum" v="modbus"/>\n')
            x.write('       <p n="address" v="%d"/>\n' % (30001 + off))
            x.write('      </p>\n     </p>\n    </p>\n')
            continue
        x.write('    <p n="%s" h="%s" t="c:NumericPoint">\n' % (name, nh()))
        f = FACETS.get(units)
        if f:
            x.write('     <p n="facets" t="b:Facets" v="%s"/>\n' % f[0])
        x.write('     <p n="proxyExt" h="%s" t="mc:ModbusClientNumericProxyExt">\n' % nh())
        if f:
            x.write('      <p n="deviceFacets" t="b:Facets" v="%s"/>\n' % f[1])
        if scale != 1:
            mod = ' m="d=driver"' if firstconv else ''
            firstconv = False
            x.write('      <p n="conversion"%s t="d:LinearConversion" v="%s;0.0"/>\n' % (mod, scale))
        x.write('      <p n="dataAddress" t="mc:FlexAddress">\n')
        x.write('       <p n="addressFormat" t="mc:AddressFormatEnum" v="modbus"/>\n')
        x.write('       <p n="address" v="%d"/>\n' % (30001 + off))
        x.write('      </p>\n     </p>\n    </p>\n')
    x.write('   </p>\n')
    # No empty folder on a device that has no commands: an empty Commands folder
    # on the bridge cut would imply writable points where the bridge refuses writes.
    if COMMANDS:
        x.write('   <p n="Commands" h="%s" t="mc:ModbusClientPointFolder">\n' % nh())
    for name, coil, tt, ft, _n in COMMANDS:
        x.write('    <!-- /UPS/points/Commands/%s -->\n' % name)
        x.write('    <p n="%s" h="%s" t="c:BooleanWritable">\n' % (name, nh()))
        x.write('     <p n="facets" t="b:Facets" v="trueText=s:%s|falseText=s:%s"/>\n' % (tt, ft))
        x.write('     <p n="proxyExt" h="%s" t="mc:ModbusClientBooleanProxyExt">\n' % nh())
        x.write('      <p n="dataAddress" t="mc:FlexAddress">\n')
        x.write('       <p n="addressFormat" t="mc:AddressFormatEnum" v="decimal"/>\n')
        x.write('       <p n="address" v="%d"/>\n' % coil)
        x.write('      </p>\n     </p>\n    </p>\n')
    if COMMANDS:
        x.write('   </p>\n')
    x.write('  </p>\n </p>\n</p>\n</bajaObjectGraph>\n')

    path = os.path.join(OUT, fname)
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("file.xml", x.getvalue())
    print("%-20s %d points, %d handles" % (fname, len(rows), n[0]))

for fname, devattr in DEVICES:
    emit(fname, devattr)

# ---------------- BRIDGE CUT: the 14 points the Windows bridge actually serves ----------------
# Why a separate file rather than "import the 28 and ignore the extras":
# measured by the bridge track against a real socket, the two halves fail
# DIFFERENTLY. Registers 8-18 raise Modbus exception 0x84 and the point faults --
# loud and harmless. Discretes 6-10 return SUCCESS WITH NO DATA (pymodbus 3.8.6
# bit_message.py:36-42 never calls context.validate for bit reads, while
# register_message.py:37 does), so they read false and never fault. Five points
# come up green and wrong, OutputNotProtecting among them.
BRIDGE_D0_NOTE = (
    "The Windows/Pi bridge GUARDS discrete 0: OL OFF and OL BYPASS read false here, so Online "
    "already accounts for an unprotected load. Do NOT add discrete 10 to this device - the "
    "bridge does not serve it, and pymodbus answers an out-of-range DISCRETE read with success "
    "and no data, so a wired discrete 10 would sit at false, read as 'load protected', and "
    "never alarm. That is why this file stops at the 14 points the bridge serves. The ESP32 "
    "adapter is the opposite case: it serves discrete 10 and register 13, so it leaves discrete "
    "0 raw and you DO wire 10 there - use the 31-point file for the adapter.")

DISCRETES = [(n, t, f, a, BRIDGE_D0_NOTE if i == 0 else note)
             for i, (n, t, f, a, note) in enumerate(DISCRETES[:6])]
REGISTERS = REGISTERS[:8]
COMMANDS  = []          # the bridge refuses writes: FC5/FC15 do validate (exception 02)

rows = []
for off, (name, _t, _f, alarm, note) in enumerate(DISCRETES):
    rows.append({"Name": name, "ModbusFunction": "FC2", "RegisterType": "Discrete Input",
                 "Address (0-based)": off, "NiagaraAddress": 10001 + off,
                 "NiagaraPointType": "BooleanPoint", "DataType": "bit", "Scale": 1,
                 "Units": "", "Alarm": alarm, "Notes": note})
for off, name, scale, units, alarm, note in REGISTERS:
    rows.append({"Name": name, "ModbusFunction": "FC4", "RegisterType": "Input Register",
                 "Address (0-based)": off, "NiagaraAddress": 30001 + off,
                 "NiagaraPointType": ("EnumPoint" if off in ENUMS else "NumericPoint"),
                 "DataType": "uint16", "Scale": scale,
                 "Units": units, "Alarm": alarm, "Notes": note})
with open(os.path.join(OUT, "UPS-Niagara-Points-Bridge14.csv"), "w", newline="",
          encoding="utf-8") as fh:
    w = csv.DictWriter(fh, fieldnames=cols); w.writeheader()
    for r in rows: w.writerow(r)

emit("UPS-ModbusTcp-Bridge14.bog", 'm="mt=modbusTcp" t="mt:ModbusTcpDevice"')
