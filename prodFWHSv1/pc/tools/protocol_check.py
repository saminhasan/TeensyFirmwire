"""Assert that hexlink_hs.h and hexlink_hs.py describe the same protocol.

devFW kept its C++ and Python protocol definitions in sync by hand and they
drifted: SET_PLAYHEAD was writable on the Python side and read-only in the
firmware, so the PC sent parameter writes the slave silently discarded. This
parses the header, evaluates its constant expressions, and compares every
constant and enum against the Python module. Run it as part of the test
suite; a mismatch is a build failure, not a code review problem.

    python -m tools.protocol_check          (from prodFWHSv1/pc)
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

PC_DIR = Path(__file__).resolve().parent.parent
HEADER = PC_DIR.parent / "lib" / "HexlinkHS" / "src" / "hexlink_hs.h"

sys.path.insert(0, str(PC_DIR))

import hexlink_hs as py  # noqa: E402

# Enums that must match member-for-member in both directions.
CHECKED_ENUMS = ("ParamId", "MsgId", "CalPhase", "AxisState", "AxisReason", "DriverResult", "LogLevel")

SCALAR_TYPES = "size_t|uint8_t|uint16_t|uint32_t|int32_t|int|float"

CONSTEXPR_RE = re.compile(
    rf"(?<!\w)constexpr\s+(?:{SCALAR_TYPES})\s+(\w+)\s*=\s*([^;]+);",
    re.DOTALL,
)
ENUM_RE = re.compile(r"enum\s+class\s+(\w+)\s*:\s*\w+\s*\{(.*?)\}\s*;", re.DOTALL)
CAST_RE = re.compile(rf"\(\s*(?:{SCALAR_TYPES})\s*\)")
SCOPE_RE = re.compile(r"\b(\w+)::(\w+)\b")
SAFE_EXPR_RE = re.compile(r"^[0-9a-fA-FxX_\s()+\-*/|&<>~]*$")


class ProtocolMismatch(Exception):
    pass


def strip_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.DOTALL)
    return re.sub(r"//[^\n]*", " ", text)


def evaluate(expr: str, symbols: dict[str, int], enums: dict[str, dict[str, int]]) -> int | None:
    """Evaluate a C++ constant expression using symbols already parsed.

    Returns None for anything outside the arithmetic/bitwise subset the header
    actually uses, so a future non-constant initialiser is skipped rather than
    silently mis-evaluated.
    """
    expr = CAST_RE.sub("", expr).strip()

    def resolve_scope(match: re.Match[str]) -> str:
        enum_name, member = match.group(1), match.group(2)
        value = enums.get(enum_name, {}).get(member)
        return str(value) if value is not None else match.group(0)

    expr = SCOPE_RE.sub(resolve_scope, expr)

    if not SAFE_EXPR_RE.match(re.sub(r"\b[A-Za-z_]\w*\b", "0", expr)):
        return None

    try:
        return int(eval(expr, {"__builtins__": {}}, dict(symbols)))  # noqa: S307
    except Exception:
        return None


def parse_header(path: Path) -> tuple[dict[str, int], dict[str, dict[str, int]]]:
    text = strip_comments(path.read_text(encoding="utf-8"))

    symbols: dict[str, int] = {}
    enums: dict[str, dict[str, int]] = {}

    # Enums and constants can reference each other, so walk the file in source
    # order and build one symbol table incrementally rather than in two passes.
    events: list[tuple[int, str, re.Match[str]]] = []
    events += [(m.start(), "enum", m) for m in ENUM_RE.finditer(text)]
    events += [(m.start(), "const", m) for m in CONSTEXPR_RE.finditer(text)]
    events.sort(key=lambda item: item[0])

    for _, kind, match in events:
        if kind == "enum":
            name, body = match.group(1), match.group(2)
            members: dict[str, int] = {}
            nxt = 0

            for entry in body.split(","):
                entry = entry.strip()
                if not entry:
                    continue

                if "=" in entry:
                    member, _, raw = entry.partition("=")
                    value = evaluate(raw, symbols, enums)
                    if value is None:
                        raise ProtocolMismatch(f"cannot evaluate {name}::{entry}")
                else:
                    member, value = entry, nxt

                members[member.strip()] = value
                nxt = value + 1

            enums[name] = members
            continue

        name, raw = match.group(1), match.group(2)
        value = evaluate(raw, symbols, enums)

        if value is not None:
            symbols[name] = value

    return symbols, enums


def check() -> list[str]:
    if not HEADER.is_file():
        raise ProtocolMismatch(f"header not found: {HEADER}")

    symbols, enums = parse_header(HEADER)
    problems: list[str] = []

    if not symbols:
        raise ProtocolMismatch("parsed no constants from the header - parser is broken")

    for name, expected in sorted(symbols.items()):
        if not hasattr(py, name):
            problems.append(f"constant {name} = {expected} is missing from hexlink_hs.py")
            continue

        actual = getattr(py, name)

        if int(actual) != expected:
            problems.append(f"constant {name}: header={expected} python={int(actual)}")

    for enum_name in CHECKED_ENUMS:
        if enum_name not in enums:
            problems.append(f"enum {enum_name} not found in header")
            continue

        if not hasattr(py, enum_name):
            problems.append(f"enum {enum_name} missing from hexlink_hs.py")
            continue

        header_members = enums[enum_name]
        py_enum = getattr(py, enum_name)
        py_members = {member.name: int(member.value) for member in py_enum}

        for member, value in sorted(header_members.items()):
            if member not in py_members:
                problems.append(f"{enum_name}.{member} = {value} is missing from hexlink_hs.py")
            elif py_members[member] != value:
                problems.append(
                    f"{enum_name}.{member}: header={value} python={py_members[member]}"
                )

        for member, value in sorted(py_members.items()):
            if member not in header_members:
                problems.append(f"{enum_name}.{member} = {value} exists only in hexlink_hs.py")

    problems += check_param_tables(enums)
    return problems


def check_param_tables(enums: dict[str, dict[str, int]]) -> list[str]:
    """Cross-check the Python param tables against the header's ParamId.

    This is the specific class of drift that bit devFW: the enum agreed, but
    the read-only set and the spec table around it did not.
    """
    problems: list[str] = []
    header_params = {name: value for name, value in enums.get("ParamId", {}).items() if name != "COUNT"}

    spec_ids = {int(spec[0]) for spec in py.PARAM_SPECS.values()}
    if spec_ids != set(header_params.values()):
        missing = set(header_params.values()) - spec_ids
        extra = spec_ids - set(header_params.values())
        problems.append(f"PARAM_SPECS does not cover every ParamId (missing={sorted(missing)}, extra={sorted(extra)})")

    # paramIsReadOnly() in the header, read out of its source rather than
    # duplicated here, so adding a read-only param updates both sides at once.
    text = strip_comments(HEADER.read_text(encoding="utf-8"))
    match = re.search(r"inline bool paramIsReadOnly\(ParamId param\)\s*\{(.*?)\}", text, re.DOTALL)

    if not match:
        problems.append("could not find paramIsReadOnly() in the header")
        return problems

    header_readonly = {m.group(2) for m in SCOPE_RE.finditer(match.group(1)) if m.group(1) == "ParamId"}
    py_readonly = {py.PARAM_SPECS[name][0].name for name in py.PARAM_READONLY}

    if header_readonly != py_readonly:
        problems.append(
            f"read-only params disagree: header={sorted(header_readonly)} python={sorted(py_readonly)}"
        )

    for name in py.PARAM_SPECS:
        if py.param_name(name) != name:
            problems.append(f"PARAM_ALIASES does not round-trip canonical name {name!r}")

    return problems


def main() -> int:
    try:
        problems = check()
    except ProtocolMismatch as exc:
        print(f"protocol_check: {exc}")
        return 2

    if problems:
        print(f"protocol_check: {len(problems)} mismatch(es) between hexlink_hs.h and hexlink_hs.py\n")
        for problem in problems:
            print(f"  - {problem}")
        return 1

    print("protocol_check: hexlink_hs.h and hexlink_hs.py agree")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
