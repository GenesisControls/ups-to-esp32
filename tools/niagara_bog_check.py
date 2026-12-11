#!/usr/bin/env python3
"""Hold the Niagara artifacts to the firmware, the contract and a real station.

Checks the generated .bog files and point sheets against this firmware's C
(out_common, out_modbus, out_bacnet), the contract repo's niagara_points.csv,
the Windows bridge's own tables, and an exported REAL station -- which is the
only trustworthy source for Niagara's own XML shapes. Inferring them from
lexicon keys, class names and getters was wrong every time it was tried: the
slot is regType where the lexicon says registerType, and the enum proxy ext
has no bit slots at all despite being called EnumBits.

Nothing here skips quietly. An input that cannot be reached is CANNOT RUN and
exit 2, never a green report on whatever was still in reach.

Paths, all overridable, none carrying anyone's home directory:
  UPS_BOG_DIR          the generated .bog and .csv  (or argv[1])
  UPS_CONTRACT_REPO    default ../ups-modbus-monitoring
  UPS_NIAGARA_REF_BOG  an exported station .bog to read real shapes from
  UPS_NIAGARA_MODULES  Niagara's modules dir (else $NIAGARA_HOME/modules)
"""
import csv, os, re, sys, zipfile, xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
FW   = os.path.dirname(HERE)                      # tools/ -> repo root
SIB  = os.path.dirname(FW)                        # the checkouts' parent


def need(path, what, var):
    """A path that is not there stops the run. Reporting on the rest would be
    a pass that covers less than the last one and says so nowhere."""
    if path and os.path.exists(path):
        return path
    print("CANNOT RUN: %s not found." % what)
    print("  looked at: %s" % (path or "(nothing -- unset)"))
    print("  set %s" % var)
    sys.exit(2)


OUT = need(os.environ.get("UPS_BOG_DIR")
           or (sys.argv[1] if len(sys.argv) > 1 else ""),
           "the generated bog/csv directory", "UPS_BOG_DIR, or pass it as argv[1]")
CONTRACT = need(os.environ.get("UPS_CONTRACT_REPO")
                or os.path.join(SIB, "ups-modbus-monitoring"),
                "the contract repo", "UPS_CONTRACT_REPO")
AUTH = need(os.path.join(CONTRACT, "niagara", "niagara_points.csv"),
            "niagara_points.csv in the contract repo", "UPS_CONTRACT_REPO")
REAL = need(os.environ.get("UPS_NIAGARA_REF_BOG"),
            "a reference station .bog", "UPS_NIAGARA_REF_BOG")
_MODS = os.environ.get("UPS_NIAGARA_MODULES") or (
    os.path.join(os.environ["NIAGARA_HOME"], "modules")
    if os.environ.get("NIAGARA_HOME") else "")
PAL = need(os.path.join(_MODS, "modbusAsync-rt.jar") if _MODS else "",
           "modbusAsync-rt.jar", "UPS_NIAGARA_MODULES or NIAGARA_HOME")

bad = 0

real_xml = zipfile.ZipFile(REAL).read("file.xml").decode("utf-8")
real_types = set(re.findall(r't="([a-z]+:[A-Za-z]+)"', real_xml))
pal = zipfile.ZipFile(PAL).read("module.palette").decode("utf-8", "replace")
pal_types = set(re.findall(r't="([a-z]+:[A-Za-z]+)"', pal))
known = real_types | pal_types
rh = re.search(r"<bajaObjectGraph[^>]*>", real_xml).group(0)

sheet = list(csv.DictReader(open(os.path.join(OUT, "UPS-Niagara-Points.csv"), encoding="utf-8")))
auth  = {r["Name"]: r for r in csv.DictReader(open(AUTH, encoding="utf-8"))}
mine  = {r["Name"]: r for r in sheet}

CMDNAMES = {"StartSelfTest", "StartDeepTest", "StopTest"}
xmls = {}
cut = list(csv.DictReader(open(os.path.join(OUT, "UPS-Niagara-Points-Bridge14.csv"),
                               encoding="utf-8")))
for fname, want_dev, mysheet in (
        ("UPS-ModbusTcp.bog", "mt:ModbusTcpDevice", sheet),
        ("UPS-ModbusRtu.bog", "ma:ModbusAsyncDevice", sheet),
        ("UPS-ModbusTcp-Bridge14.bog", "mt:ModbusTcpDevice", cut)):
    print("=== %s ===" % fname)
    xml = zipfile.ZipFile(OUT + "\\" + fname).read("file.xml").decode("utf-8")
    xmls[fname] = xml
    root = ET.fromstring(xml)

    mh = re.search(r"<bajaObjectGraph[^>]*>", xml).group(0)
    print("  root header identical to the real device : %s" % (mh == rh))
    if mh != rh: bad += 1

    dev = [p for p in root.iter("p") if p.get("t") == want_dev]
    print("  device type %-22s          : %s" % (want_dev, bool(dev)))
    if not dev: bad += 1

    unknown = sorted(set(re.findall(r't="([a-z]+:[A-Za-z]+)"', xml)) - known)
    print("  types not in a real file or palette      : %s" % (unknown or "none"))
    if unknown: bad += 1

    hs = re.findall(r'\sh="([0-9a-f]+)"', xml)
    if len(hs) != len(set(hs)): print("  FAIL duplicate handles"); bad += 1

    pts = {}
    for p in root.iter("p"):
        if (p.get("t") or "") in ("c:BooleanPoint", "c:NumericPoint", "c:BooleanWritable", "c:EnumPoint"):
            ext = [c for c in p if (c.get("t") or "").endswith("ProxyExt")][0]
            fa  = [c for c in ext if c.get("t") == "mc:FlexAddress"][0]
            fmt = [c for c in fa if c.get("n") == "addressFormat"][0].get("v")
            adr = [c for c in fa if c.get("n") == "address"][0].get("v")
            want_fmt = "decimal" if (p_cmd := p.get("n")) in CMDNAMES else "modbus"
            if fmt != want_fmt:
                print("  FAIL %s format: %s, expected %s" % (p_cmd, fmt, want_fmt))
                bad += 1
            pts[p.get("n")] = adr
    print("  points with a complete FlexAddress       : %d" % len(pts))
    if len(pts) != len(mysheet):
        print("  FAIL count: bog %d, sheet %d" % (len(pts), len(mysheet)))
        bad += 1

    for r in mysheet:
        if pts.get(r["Name"]) != r["NiagaraAddress"]:
            print("  FAIL %s sheet %s bog %s" % (r["Name"], r["NiagaraAddress"], pts.get(r["Name"]))); bad += 1
        fc = r["ModbusFunction"]
        # FC5 commands are decimal: the sheet's address IS the protocol address.
        base = 0 if fc.startswith("FC5") else (10001 if fc == "FC2" else 30001)
        if int(r["NiagaraAddress"]) != base + int(r["Address (0-based)"]):
            print("  FAIL %s offset" % r["Name"]); bad += 1

    if mysheet is not sheet:
        print("  (cut: authority comparison belongs to the full sheet)")
        continue
    for name, a in auth.items():
        m = mine.get(name)
        if not m: print("  FAIL authority has %s" % name); bad += 1; continue
        for col in ("ModbusFunction", "RegisterType", "Address (0-based)", "NiagaraPointType", "DataType"):
            if a[col].strip() != m[col].strip():
                print("  FAIL %s.%s" % (name, col)); bad += 1
        if float(a["Scale"]) != float(m["Scale"]):
            print("  FAIL %s.Scale" % name); bad += 1
    print("  all %d authority rows match              : yes" % len(auth))

a = xmls["UPS-ModbusTcp.bog"].split("\n")
b = xmls["UPS-ModbusRtu.bog"].split("\n")
diff = [i for i in range(max(len(a), len(b)))
        if (a[i] if i < len(a) else None) != (b[i] if i < len(b) else None)]
print()
print("=== the two devices differ on exactly one line: %s ===" % (len(diff) == 1))
if len(diff) != 1:
    print("  FAIL %d lines differ" % len(diff)); bad += 1
else:
    print("  TCP: %s" % a[diff[0]].strip())
    print("  RTU: %s" % b[diff[0]].strip())
    if "Device" not in a[diff[0]]: print("  FAIL not the device line"); bad += 1

# Each enum's range must carry exactly the states out_bacnet.c declares for the
# matching MSI, plus notReported. Wired to the firmware's own tables, so renaming
# or adding a state there and not here is a failure rather than a silent drift.
BAC = os.path.join(FW, "firmware", "components", "out_bacnet", "out_bacnet.c")
csrc = open(BAC, encoding="utf-8", errors="replace").read()
# Strip C comments BEFORE parsing: a semicolon inside a comment
# ("/* 6  the other track's; we never emit it */") truncated the
# SELFTEST table and hid state 7, which read as a content mismatch.
csrc = re.sub(r"/\*.*?\*/", "", csrc, flags=re.S)
TABLES = {9: "SELFTEST_STATES", 12: "BEEPER_STATES", 13: "UPS_STATE_STATES", 18: "RESTART_STATES"}
print()
print("=== enumerated registers: EnumPoints whose range matches the firmware ===")
# They were EnumPoints, then numerics, and are EnumPoints again. The reason
# the first attempt read 0 was NOT a bit slice -- beginningBit/numberOfBits
# live on the NumericBits proxy ext, not the enum one, which has no bit slots
# at all. It was the missing `range` facet: a value outside an EnumPoint's
# range has nowhere to land. The encoding below is copied from a working
# station (Tekmar 680 in the station library), not inferred.
_root = ET.fromstring(xmls["UPS-ModbusRtu.bog"])
_enums = {}
for _p in _root.iter("p"):
    if (_p.get("t") or "") != "c:EnumPoint":
        continue
    _f = [c.get("v") for c in _p if c.get("n") == "facets"]
    _enums[_p.get("n")] = _f[0] if _f else ""
_want = {r["Name"] for r in sheet if r["NiagaraPointType"] == "EnumPoint"}
if set(_enums) != _want:
    print("  FAIL bog EnumPoints %s, sheet says %s"
          % (sorted(_enums), sorted(_want))); bad += 1
else:
    print("  %d EnumPoints, exactly the ones the sheet names : ok" % len(_enums))
for off, tname in sorted(TABLES.items()):
    m = re.search(r"static const char " + tname + r"\[\] =(.*?);", csrc, re.S)
    if not m:
        print("  CANNOT VERIFY: %s not found in out_bacnet.c" % tname); bad += 1; continue
    states = [x for x in re.findall(r'"([^"]*)\\0"', m.group(1)) if x]
    row = [r for r in sheet if r["Address (0-based)"] == str(off)
           and r["RegisterType"] == "Input Register"]
    if not row:
        print("  FAIL register %d is not on the sheet" % off); bad += 1; continue
    if row[0]["NiagaraPointType"] != "EnumPoint":
        print("  FAIL register %d is %s, expected EnumPoint"
              % (off, row[0]["NiagaraPointType"])); bad += 1; continue
    # The range must carry every ordinal the firmware can emit, 1..N, and
    # 65535 -- the value that has nowhere to land is the whole defect.
    _fac = _enums.get(row[0]["Name"], "")
    _ords = [int(x) for x in re.findall(r"=(\d+)[,}]", _fac)]
    _need = list(range(1, len(states) + 1)) + [65535]
    if _ords != _need:
        print("  FAIL %s range is %s, firmware needs %s"
              % (row[0]["Name"], _ords, _need)); bad += 1; continue
    if "$20" not in _fac and " " in _fac:
        print("  FAIL %s has a raw space in a facet value" % row[0]["Name"])
        bad += 1; continue
    note = row[0]["Notes"]
    missing = [o for o in range(1, len(states) + 1)
               if not re.search(r"(?<![0-9])%d(?![0-9])" % o, note)]
    ok = not missing and "65535" in note
    print("  reg %-2d %-18s firmware %2d states, range + sheet agree : %s"
          % (off, tname, len(states), "ok" if ok else "MISSING"))
    if not ok:
        print("     absent from Notes: %s%s"
              % (missing, "" if "65535" in note else " and 65535")); bad += 1

# Every register the sheet gives units for must actually carry a units facet.
# This check exists because a rename of the Units column silently dropped
# RuntimeRemaining's facets and the suite still said ALL CHECKS PASS.
print()
print("=== sheet Units column vs facets in the bog ===")
_root = ET.fromstring(xmls["UPS-ModbusRtu.bog"])
for r in sheet:
    if not r["Units"] or r["NiagaraPointType"] != "NumericPoint":
        continue
    n = [p for p in _root.iter("p") if p.get("n") == r["Name"]]
    fac = [c.get("v") for c in n[0] if c.get("n") == "facets"] if n else []
    has = bool(fac) and "units=u:" in (fac[0] or "")
    ext = [c for c in n[0] if (c.get("t") or "").endswith("ProxyExt")] if n else []
    dev = [c.get("v") for c in ext[0] if c.get("n") == "deviceFacets"] if ext else []
    hasdev = bool(dev) and "units=u:" in (dev[0] or "")
    print("  %-24s sheet %-5s point facet %-5s device facet %s"
          % (r["Name"], r["Units"], has, hasdev))
    if not has:    print("     FAIL no units facet"); bad += 1
    if not hasdev: print("     FAIL no deviceFacets"); bad += 1

print()
print("=== device element: EVERY file, against the device it talks to ===")
# This check exists because the Bridge14 cut shipped with the ADAPTER's
# deviceAddress and ping. The cut filters POINTS; these two values are not
# points, so every point-level check passed over a file that could not talk to
# the bridge at all. Measured by the bridge track over a socket: unit 4 gives
# an undecodable response, and a ping on 30017 faults the whole device.
_OC = os.path.join(FW, "firmware", "components", "out_common")
_hdr = open(os.path.join(_OC, "include", "out_common.h"), encoding="utf-8", errors="replace").read()
_src = open(os.path.join(_OC, "out_common.c"), encoding="utf-8", errors="replace").read()
_fw_addr = int(re.search(r"#define OUT_ADDR_DEFAULT\s+(\d+)", _hdr).group(1))

_BR = os.path.join(CONTRACT, "src", "ups_modbus_server.py")
_br = open(_BR, encoding="utf-8", errors="replace").read()
_br_unit = int(re.search(r'"unit_id":\s*"(\d+)"', _br).group(1))
# Count the tuple rows between "REGISTERS... = [" and its closing "]" at
# column 0. A regex on the annotation does not work: list[tuple[...]] nests.
_lines = _br.splitlines()
_i = next(i for i, L in enumerate(_lines) if L.startswith("REGISTERS:"))
_j = next(i for i in range(_i + 1, len(_lines)) if _lines[i] == "]")
_br_n = sum(1 for L in _lines[_i + 1:_j] if L.startswith("    ("))
assert _br_n > 0, "no REGISTERS rows parsed from the bridge"

# (expected unit, lowest ping offset, highest ping offset, why it is safe)
EXPECT = {
    "UPS-ModbusRtu.bog":          (_fw_addr, 16, 18, "reg_live set outside the ok guard"),
    "UPS-ModbusTcp.bog":          (_fw_addr, 16, 18, "reg_live set outside the ok guard"),
    "UPS-ModbusTcp-Bridge14.bog": (_br_unit, 0, _br_n - 1, "inside the fixed INVALID-filled block"),
}
print("  firmware OUT_ADDR_DEFAULT %d | bridge unit_id %d, %d registers served"
      % (_fw_addr, _br_unit, _br_n))
for fn, (want_unit, lo, hi, why) in EXPECT.items():
    r = ET.fromstring(xmls[fn])
    dev = [p for p in r.iter("p") if p.get("n") == "UPS"][0]
    da = [c.get("v") for c in dev if c.get("n") == "deviceAddress"]
    pa = [c for c in dev if c.get("n") == "pingAddress"]
    prt = [c.get("v") for c in dev if c.get("n") == "pingAddressRegType"]
    addr = [d.get("v") for d in pa[0] if d.get("n") == "address"] if pa else []
    fmt = [d.get("v") for d in pa[0] if d.get("n") == "addressFormat"] if pa else []
    off = int(addr[0]) - 30001 if addr else -1
    okd = da == [str(want_unit)]
    okp = bool(addr) and fmt == ["modbus"] and prt == ["input"] and lo <= off <= hi
    print("  %-26s unit %-6s want %-2d : %s" % (fn, da or "ABSENT", want_unit,
                                                "ok" if okd else "WRONG DEVICE"))
    print("  %-26s ping reg %-3d must be %d-%d (%s) : %s"
          % ("", off, lo, hi, why, "ok" if okp else "WOULD FAULT THE DEVICE"))
    if not okd or not okp: bad += 1
# The adapter's ping is only safe while reg_live for 16/17/18 is unconditional.
if not all(x in _src for x in ("p->reg_live[OUT_R_FW_VERSION]   = true;",
                               "p->reg_live[OUT_R_RESET_COUNT]  = true;",
                               "p->reg_live[OUT_R_RESET_REASON] = true;")):
    print("  FAIL reg_live for 16/17/18 is no longer unconditional"); bad += 1
else:
    print("  adapter 16/17/18 still served with no UPS attached : ok")

print()
print("=== command coils: bit order held to the firmware ===")
# Nothing asserted this until 2026-12-11. It was survivable while deep tests
# defaulted off: a transposition sent Self-test down the deep path and the
# gate refused it. With s_deep_enabled = true the same transposition starts a
# real battery discharge on a live site. The code did not get less correct;
# the consequence of the unasserted agreement did.
_MB = os.path.join(FW, "firmware", "components", "out_modbus", "out_modbus.c")
_mb = open(_MB, encoding="utf-8", errors="replace").read()
_base = int(re.search(r"#define CMD_COIL_ADDR\s+(\d+)", _mb).group(1))
_tbl = re.search(r"\} CMD\[\] = \{(.*?)\};", _mb, re.S)
_rows = re.findall(r"\{\s*1u\s*<<\s*(\d+),\s*(OUT_TEST_\w+)", _tbl.group(1) if _tbl else "")
WANT = {"OUT_TEST_QUICK": "StartSelfTest", "OUT_TEST_DEEP": "StartDeepTest",
        "OUT_TEST_STOP": "StopTest"}
if len(_rows) != 3:
    print("  CANNOT VERIFY: parsed %d CMD rows, expected 3" % len(_rows)); bad += 1
else:
    _root = ET.fromstring(xmls["UPS-ModbusRtu.bog"])
    got, fmts = {}, {}
    for p_ in _root.iter("p"):
        if (p_.get("t") or "") == "c:BooleanWritable":
            ext = [c for c in p_ if (c.get("t") or "").endswith("ProxyExt")][0]
            fa = [c for c in ext if c.get("t") == "mc:FlexAddress"][0]
            got[p_.get("n")] = int([c for c in fa if c.get("n") == "address"][0].get("v"))
            fmts[p_.get("n")] = [c for c in fa
                                 if c.get("n") == "addressFormat"][0].get("v")
    print("  CMD_COIL_ADDR %d, firmware bit order: %s"
          % (_base, ", ".join("%s=bit%s" % (w, b) for b, w in _rows)))
    for bit, which in _rows:
        name = WANT[which]
        want = _base + int(bit)   # decimal format: the RAW protocol address
        ok = got.get(name) == want and fmts.get(name) == "decimal"
        print("  %-14s bit %s -> decimal addr %d, bog has %s : %s"
              % (name, bit, want, got.get(name), "ok" if ok else "WRONG COIL"))
        if not ok: bad += 1

print()
print("ALL CHECKS PASS" if bad == 0 else "%d PROBLEM(S)" % bad)
sys.exit(1 if bad else 0)
