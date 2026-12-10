#!/usr/bin/env python3
"""Does this firmware DERIVE its discretes the way the contract says?

The cross-track checks in `ups-modbus-monitoring/tools/cross_track_check.py`
compare addresses, names, units, scales and enumerations between the tracks.
They do not compare derivations, and that is not an oversight anyone chose: on
2026-12-08 a guard was written onto discrete 0 in `out_common.c`, reverted, and
would have passed that suite 18/18 in silence. `out_common.c` is read by three
checks there -- register 9's translation, the comm-OK window and the BACnet
object partition -- and nothing in it parses `p->discrete[...] = ...` at all.
This script is that missing half, for this track only.

WHAT IT ASSERTS, AND WHY IT IS NOT A COPY OF THE OTHER SUITE

README in the contract repo carries the rule, under its discretes table:

    where a track serves the remedy, discrete 0 stays raw

So `OL OFF` reading `Online = true` is correct HERE and wrong on the Windows
bridge, and the divergence is deliberate. This script therefore asserts the
divergence rather than flagging it: discrete 0 must be the raw `OL` bit, AND
the licence for that must hold -- discrete 10 derived from OFF/BYPASS, reaching
BOTH protocol outputs, with register 13 testing not-protecting before online.
Drop any part of the licence and the raw discrete 0 stops being safe, silently,
because a bypassed UPS then reads Online = true with nothing on the bus to
contradict it.

The guarded half of the rule is pinned over there, by `points_selftest.py`
asserting `Online = false` for `OL BYPASS` outright. We do not re-assert it
here: that would be a seventh written copy of the map, which is the problem
this family of tools exists to shrink.

THREE EXIT CODES, ON PURPOSE

    0   every check ran and agreed
    1   DRIFT -- this firmware violates the rule
    2   CANNOT VERIFY -- the contract is unreachable, or its anchors moved, or
        fewer checks ran than expected

2 is the one that matters. A check that cannot find its subject does not
crash: it passes. Every silent failure in this project's history has had that
shape -- an orphaned spec copy read green, thirteen assertions whose subject
moved reported as one ordinary failure, a renamed table compared against
nothing. So the count of checks that ran is pinned, and a missing anchor is
never a pass.

IT READS WORKING TREES, NOT COMMITS, in both repos -- deliberately, to catch
drift before it is pushed, which means a result here can change between two
runs of unchanged code. The provenance line says which revisions were read.

--firmware-only RUNS SIX OF THE EIGHT

The last two checks read the register map in `ups-modbus-monitoring`, which
is a private repo. `.github/workflows/ci.yml` therefore runs this script with
`--firmware-only`: the fork is public, and giving its workflows a token for a
private repo to complete a check is the wrong trade. The six that remain are
the ones that pin the derivations, which is what no other tool reads.

That flag halves the coverage, so it says so -- in the provenance block and
again in the closing line. The count of checks that must run is pinned
separately for each mode, so a green CI log cannot be read as a full run, and
losing a check in either mode is still CANNOT VERIFY.
"""
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

SOURCES = {
    "out_common.c": "firmware/components/out_common/out_common.c",
    "out_common.h": "firmware/components/out_common/include/out_common.h",
    "out_modbus.c": "firmware/components/out_modbus/out_modbus.c",
    "out_bacnet.c": "firmware/components/out_bacnet/out_bacnet.c",
}

#: Pinned as literals, never as len(CHECKS): a count that tracks the list
#: cannot notice a check that went missing from it. The three are
#: cross-checked against each other and against the list's own tags before
#: anything else runs, so adding a check and forgetting a literal is
#: CANNOT VERIFY rather than a quieter green.
EXPECTED_CHECKS = 8
EXPECTED_FIRMWARE_CHECKS = 6
EXPECTED_CONTRACT_CHECKS = 2


class CannotVerify(Exception):
    """The subject or the spec is not where it should be. Never a pass."""


def read(path: Path) -> str:
    if not path.is_file():
        raise CannotVerify("missing: %s" % path)
    return path.read_text(encoding="utf-8", errors="replace")


def git(repo: Path, *args: str) -> str:
    try:
        out = subprocess.run(["git", "-C", str(repo)] + list(args),
                             capture_output=True, text=True, timeout=30)
        return out.stdout.strip() if out.returncode == 0 else "?"
    except Exception:
        return "?"


def flat(text: str) -> str:
    """Whitespace-insensitive, so a reflowed paragraph still matches."""
    return " ".join(text.split())


def assignment(text: str, lhs: str, what: str) -> tuple[str, int]:
    """The right-hand side of `p->discrete[lhs] = ...;` and where it starts.

    Matched across newlines: these expressions get wrapped, and a line-based
    search would have missed the two-line form this very script was written
    after.
    """
    m = re.search(r"p->discrete\[" + re.escape(lhs) + r"\]\s*=\s*(.*?);",
                  text, re.S)
    if not m:
        raise CannotVerify("no assignment to %s found (%s)" % (lhs, what))
    return flat(m.group(1)), m.start()


# --------------------------------------------------------------------------
# the firmware side: is discrete 0 raw, and is the licence for raw intact?
# --------------------------------------------------------------------------

#: Tokens that would make discrete 0 the Windows bridge's derivation instead
#: of ours. Matched as WHOLE IDENTIFIERS, because NST_OFFLINE contains NST_OFF:
#: a substring test would read a redundant "online and not offline" term as an
#: OFF/BYPASS guard that is not there. Split on [A-Za-z0-9_]+ rather than a
#: word-boundary regex, because the first attempt at this fix passed one
#: through a shell heredoc and a non-raw Python string and left literal 0x08
#: bytes in the pattern: the guard test then matched nothing at all.
GUARD_TOKENS = ("not_protecting", "OUT_D_OUTPUT_NOT_PROTECTING",
                "NST_OFF", "NST_BYPASSAUTO", "NST_BYPASSMAN")


def check_discrete_0_is_raw(src, contract):
    """Discrete 0 is the raw OL bit, gated on `ok`, with no OFF/BYPASS term.

    Matched by content, not against one literal string. The first version of
    this check compared the whole right-hand side to
    `ok && (d.status & UPS_STATUS_ONLINE)` and only then looked for guard
    tokens, which was wrong twice over: a harmless reformat of that line --
    added parentheses, a rewrap, a renamed local -- read as a changed
    derivation, and the guard-token test could never run at all, because any
    text that could contain a guard token had already failed the literal
    compare. A check that cannot fire is the defect this tool exists to
    catch, and it shipped inside the tool.
    """
    rhs, _ = assignment(src["out_common.c"], "OUT_D_ONLINE", "discrete 0")
    problems = []
    if "UPS_STATUS_ONLINE" not in rhs:
        problems.append("discrete 0 is not derived from the OL status bit: %r"
                        % rhs)
    words = set(re.findall("[A-Za-z0-9_]+", rhs))
    if "ok" not in words:
        problems.append("discrete 0 is not gated on `ok`, so it would not read "
                        "false with the link down: %r" % rhs)
    hit = [t for t in GUARD_TOKENS if t in words]
    if hit:
        problems.append(
            "discrete 0 carries a not-protecting guard (%s). That is the "
            "Windows bridge's derivation, not this track's: README says raw "
            "where the track serves the remedy, and this track serves it. "
            "Expression: %r" % (", ".join(hit), rhs))
    return problems


def check_discrete_10_is_derived(src, contract):
    """Discrete 10 states the unprotected case positively."""
    rhs, _ = assignment(src["out_common.c"], "OUT_D_OUTPUT_NOT_PROTECTING",
                        "discrete 10")
    missing = [t for t in ("NST_OFF", "NST_BYPASSAUTO", "NST_BYPASSMAN")
               if t not in rhs]
    if missing:
        return ["discrete 10 does not cover %s: %r" % (", ".join(missing), rhs)]
    return []


def check_discrete_enum(src, contract):
    """Discrete 10 is at index 10, and the array is sized for eleven."""
    text = src["out_common.h"]
    m = re.search(r"enum\s*\{[^{}]*?OUT_D_ONLINE\s*=\s*0\s*,(.*?)\}", text, re.S)
    if not m:
        raise CannotVerify("the discrete enum is not where it was in out_common.h")
    members = ["OUT_D_ONLINE"] + [
        w for w in re.findall(r"\b(OUT_D_[A-Z0-9_]+)\b", m.group(1))
    ]
    problems = []
    if len(members) != 11:
        problems.append("the discrete enum holds %d members, expected 11: %s"
                        % (len(members), members))
    elif members[10] != "OUT_D_OUTPUT_NOT_PROTECTING":
        problems.append("index 10 is %s, not OUT_D_OUTPUT_NOT_PROTECTING"
                        % members[10])
    n = re.search(r"#define\s+OUT_DISCRETE_N\s+(\d+)", text)
    if not n:
        raise CannotVerify("OUT_DISCRETE_N is not defined in out_common.h")
    if int(n.group(1)) != 11:
        problems.append("OUT_DISCRETE_N is %s, expected 11" % n.group(1))
    return problems


def _loop_body(text: str, after_header: int) -> str:
    """The loop's own body, brace-matched -- not a fixed window of characters.

    An earlier version read 220 characters past the loop header, which meant a
    harmless numeric loop sitting immediately above a discrete loop borrowed
    the discrete loop's body and read as a truncated one. Matching braces
    costs a dozen lines and removes the adjacency.
    """
    j = text.find(")", after_header)
    if j < 0:
        return ""
    k = j + 1
    while k < len(text) and text[k].isspace():
        k += 1
    if k < len(text) and text[k] == "{":
        depth = 0
        for e in range(k, len(text)):
            if text[e] == "{":
                depth += 1
            elif text[e] == "}":
                depth -= 1
                if depth == 0:
                    return text[k:e + 1]
        return text[k:]
    e = text.find(";", k)
    return text[k:e + 1] if e >= 0 else text[k:]


def _bounded_by_n(text: str, what: str, markers=("discrete[",)) -> list[str]:
    """Loops that TOUCH the discretes must be bounded by the symbol.

    A numeric literal would publish a fixed count that stops tracking the
    enum, which is how the upper discretes would quietly stop reaching a bus.

    Narrowed from "any numerically bounded loop in this file": an unrelated
    `for (int i = 0; i < 6; i++)` added here would have read as a truncated
    discrete loop and failed. A false red is worse than a miss, because it
    teaches people to ignore the tool -- so a loop counts only if its own
    brace-matched body actually touches the discretes.
    """
    bad = []
    for m in re.finditer(
            r"for\s*\(\s*int\s+i\s*=\s*0\s*;\s*i\s*<\s*([A-Za-z0-9_]+)\s*;", text):
        bound = m.group(1)
        body = _loop_body(text, m.end())
        if any(k in body for k in markers) and bound != "OUT_DISCRETE_N":
            bad.append(bound)
    bad = sorted(set(bad))
    if bad:
        return ["%s loops over the discretes with bound(s) %s, not "
                "OUT_DISCRETE_N" % (what, ", ".join(bad))]
    if "OUT_DISCRETE_N" not in text:
        return ["%s never mentions OUT_DISCRETE_N, so it cannot be publishing "
                "all eleven discretes" % what]
    return []


def check_discrete_10_reaches_modbus(src, contract):
    """All eleven discretes reach FC2, and the FC1 mirror copies them."""
    text = src["out_modbus.c"]
    problems = _bounded_by_n(text, "out_modbus.c",
                             markers=("discrete[", "s_disc"))
    if not re.search(r"s_disc\[\s*\(\s*OUT_DISCRETE_N\s*\+\s*7\s*\)\s*/\s*8\s*\]", text):
        problems.append("the FC2 bitfield is no longer sized from "
                        "OUT_DISCRETE_N, so discrete 10 may not fit")
    if not re.search(r"memcpy\s*\(\s*s_coil\s*,\s*s_disc\s*,", text):
        problems.append("the FC1 coil mirror no longer copies the whole "
                        "discrete image")
    return problems


def check_discrete_10_reaches_bacnet(src, contract):
    """Eleven BIs get created, and discrete 10 has its active/inactive text."""
    text = src["out_bacnet.c"]
    problems = _bounded_by_n(text, "out_bacnet.c",
                             markers=("discrete[", "Binary_Input", "BI_TEXT"))
    if not re.search(r"BI_TEXT\[\s*OUT_DISCRETE_N\s*\]", text):
        problems.append("BI_TEXT is no longer sized from OUT_DISCRETE_N")
    if "OUT_D_OUTPUT_NOT_PROTECTING" not in text:
        problems.append("no BI_TEXT entry for OUT_D_OUTPUT_NOT_PROTECTING, so "
                        "BI11 would carry no state text")
    if not re.search(r"Binary_Input_Create\s*\(\s*\(uint32_t\)\s*i\s*\+\s*1\s*\)", text):
        problems.append("the BI instances are no longer created as i + 1, so "
                        "BI numbering may not match the discretes")
    return problems


def check_register_13_order(src, contract):
    """Register 13 must test not-protecting BEFORE online.

    This is the other half of what licenses a raw discrete 0: with the order
    reversed, an OL OFF unit would report NORMAL and the unprotected state
    would exist nowhere on the bus except discrete 10.
    """
    text = src["out_common.c"]
    def at(state):
        m = re.search(r"OUT_R_UPS_STATE\s*\]\s*=\s*OUT_STATE_" + state + r"\s*;", text)
        if not m:
            raise CannotVerify("register 13 has no %s branch" % state)
        return m.start()
    np_at = at("NOT_PROTECTING")
    problems = []
    for later in ("SELF_TEST", "NORMAL"):
        if at(later) < np_at:
            problems.append("register 13 reaches %s before NOT_PROTECTING, so "
                            "an unprotected UPS would report as %s"
                            % (later, later))
    return problems


# --------------------------------------------------------------------------
# the contract side: is the rule we are asserting still the rule?
# --------------------------------------------------------------------------

def check_contract_rule(src, contract):
    """README still carves out the raw case for a track serving the remedy.

    Not a parse of meaning -- a presence check on the spec. If the other track
    rewrites this rule, we must not go on asserting the old one in green.
    """
    text = flat(contract)
    for anchor in ("discrete 0 derives differently on the two tracks",
                   "where a track serves the remedy, discrete 0 stays raw"):
        if anchor not in text:
            raise CannotVerify(
                "README no longer contains %r. The rule this script asserts "
                "may have changed: re-read it before trusting any result "
                "here." % anchor)
    return []


def check_contract_table_row(src, contract):
    """README's discrete 0 row still defers to that prose.

    The row read a plain `OL` in `ups.status` until 2026-12-08 and now reads
    "less OFF/BYPASS (see below)". Either way it must point at the prose; a row
    that states one derivation flatly would mean the carve-out is gone.
    """
    for line in contract.splitlines():
        if re.match(r"\s*\|\s*0\s*\|\s*Online\s*\|", line):
            if "OL" not in line:
                raise CannotVerify("README's discrete 0 row no longer "
                                   "mentions the OL bit: %r" % line.strip())
            if not re.search(r"OFF|BYPASS|see below", line):
                raise CannotVerify(
                    "README's discrete 0 row no longer defers to the prose "
                    "rule: %r. The divergence may have been withdrawn."
                    % line.strip())
            return []
    raise CannotVerify("README has no discretes row for 0")


#: (name, function, does it need the contract repo). The tag is what lets
#: --firmware-only run the first six in CI, where the contract repo is
#: private and absent, without the run being able to pretend it covered
#: the other two.
CHECKS = [
    ("discrete 0 is the raw OL bit",      check_discrete_0_is_raw,          False),
    ("discrete 10 covers OFF and BYPASS", check_discrete_10_is_derived,     False),
    ("the discrete enum and its count",   check_discrete_enum,              False),
    ("discrete 10 reaches Modbus",        check_discrete_10_reaches_modbus, False),
    ("discrete 10 reaches BACnet",        check_discrete_10_reaches_bacnet, False),
    ("register 13 orders worst first",    check_register_13_order,          False),
    ("README still carries the rule",     check_contract_rule,              True),
    ("README's discrete 0 row",           check_contract_table_row,         True),
]


def check_the_counts_agree() -> None:
    """The pinned literals must agree with each other and with the list.

    This checks THIS FILE, not the firmware, and it runs before anything
    else. Every count in this project that went stale did so because
    someone added a subject and left the count behind.
    """
    if EXPECTED_FIRMWARE_CHECKS + EXPECTED_CONTRACT_CHECKS != EXPECTED_CHECKS:
        raise CannotVerify(
            "the pinned counts disagree: %d firmware + %d contract is not %d"
            % (EXPECTED_FIRMWARE_CHECKS, EXPECTED_CONTRACT_CHECKS,
               EXPECTED_CHECKS))
    if len(CHECKS) != EXPECTED_CHECKS:
        raise CannotVerify("CHECKS holds %d entries, not the pinned %d"
                           % (len(CHECKS), EXPECTED_CHECKS))
    tagged = sum(1 for _, _, needs in CHECKS if needs)
    if tagged != EXPECTED_CONTRACT_CHECKS:
        raise CannotVerify(
            "%d checks are tagged as needing the contract, not the pinned %d"
            % (tagged, EXPECTED_CONTRACT_CHECKS))


def find_contract(argv: list[str]) -> Path:
    """argv[1], then $UPS_CONTRACT_REPO, then the sibling checkout.

    A path given on purpose is NOT allowed to fall through to the sibling: a
    wrong path someone typed should fail loudly rather than be quietly
    replaced by a different repo. That is the failure mode that let a run
    print one repo's provenance while reading another's files.
    """
    if len(argv) > 1:
        p = Path(argv[1])
        if not (p / "README.md").is_file():
            raise CannotVerify("no README.md under the path given: %s" % p)
        return p
    env = os.environ.get("UPS_CONTRACT_REPO")
    if env:
        p = Path(env)
        if not (p / "README.md").is_file():
            raise CannotVerify("no README.md under $UPS_CONTRACT_REPO: %s" % p)
        return p
    p = ROOT.parent / "ups-modbus-monitoring"
    if not (p / "README.md").is_file():
        raise CannotVerify(
            "the contract repo is not at %s. Pass its path as an argument or "
            "set UPS_CONTRACT_REPO. This script will not guess." % p)
    return p


def provenance(label: str, repo: Path) -> None:
    rev = git(repo, "rev-parse", "--short", "HEAD")
    branch = git(repo, "rev-parse", "--abbrev-ref", "HEAD")
    dirty = git(repo, "status", "--porcelain")
    mark = " +uncommitted" if dirty and dirty != "?" else ""
    print("  %-9s %s  (%s at %s%s)" % (label, repo, branch, rev, mark))


def main(argv: list[str]) -> int:
    argv = list(argv)
    firmware_only = "--firmware-only" in argv
    if firmware_only:
        argv.remove("--firmware-only")

    contract_repo, contract = None, None
    try:
        check_the_counts_agree()
        src = {k: read(ROOT / v) for k, v in SOURCES.items()}
        if not firmware_only:
            contract_repo = find_contract(argv)
            contract = read(contract_repo / "README.md")
    except CannotVerify as e:
        print("CANNOT VERIFY: %s" % e)
        return 2

    expected = EXPECTED_FIRMWARE_CHECKS if firmware_only else EXPECTED_CHECKS

    print("Derivation check -- read from %s, not from a commit:"
          % ("one working tree" if firmware_only else "two working trees"))
    provenance("firmware", ROOT)
    if contract_repo is not None:
        provenance("contract", contract_repo)
    else:
        print("  %-9s NOT READ -- --firmware-only, so the %d checks that "
              "read it did not run" % ("contract", EXPECTED_CONTRACT_CHECKS))
    print()

    ran, problems = 0, []
    for name, fn, needs in CHECKS:
        if needs and firmware_only:
            continue
        try:
            found = fn(src, contract)
        except CannotVerify as e:
            print("CANNOT VERIFY: %s" % e)
            print("  (%d of %d checks had run)" % (ran, expected))
            return 2
        ran += 1
        if found:
            print("  FAIL  %s" % name)
            for p in found:
                print("        %s" % p)
            problems += found
        else:
            print("  ok    %s" % name)

    print()
    if ran != expected:
        print("CANNOT VERIFY: %d of %d checks ran. A check that does not run "
              "is not a check that passed." % (ran, expected))
        return 2
    if problems:
        print("DRIFT: %d problem(s). This firmware no longer derives its "
              "discretes the way the contract says." % len(problems))
        return 1
    if firmware_only:
        print("All %d firmware-side checks agree. THE CONTRACT SIDE WAS NOT "
              "CHECKED: the rule these assertions enforce is written in the "
              "contract repo README, which this run did not read. A green "
              "--firmware-only run says the firmware still derives its "
              "discretes as it did, not that the contract still asks for it."
              % ran)
        return 0
    print("All %d checks agree: discrete 0 is raw, and the licence for raw "
          "holds." % ran)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
