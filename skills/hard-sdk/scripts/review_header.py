"""Compare one reviewed C/C++ header with a HARD ELF inventory, without dlopen."""

import argparse
import json
import platform
import re
import sys
from pathlib import Path

from clang import cindex as ci


def qualified(cursor):
    parts = []
    while cursor and cursor.kind != ci.CursorKind.TRANSLATION_UNIT:
        if cursor.spelling:
            parts.append(cursor.spelling)
        cursor = cursor.semantic_parent
    return "::".join(reversed(parts))


def check_fields(record, cpp):
    for role, expected in (
        ("position", "double"),
        ("mode", "int"),
        ("age_ms", "unsigned int"),
    ):
        current = record
        for name in cpp[role].split("."):
            fields = [
                f
                for f in current.get_fields()
                if f.spelling == name
                and f.access_specifier == ci.AccessSpecifier.PUBLIC
            ]
            if len(fields) != 1 or fields[0].is_bitfield():
                raise ValueError("missing or inaccessible field: " + cpp[role])
            current = fields[0].type.get_canonical()
        if current.spelling != expected:
            raise ValueError("unexpected field type: " + cpp[role])


def declarations(header, args, exports, skipped, cpp, constants):
    unit = ci.Index.create().parse(
        str(header), args=args, options=ci.TranslationUnit.PARSE_SKIP_FUNCTION_BODIES
    )
    errors = [str(d) for d in unit.diagnostics if d.severity >= ci.Diagnostic.Error]
    if errors:
        raise ValueError("\n".join(errors[:5]))
    kinds = (ci.CursorKind.FUNCTION_DECL, ci.CursorKind.CXX_METHOD)
    stack = [unit.cursor]
    seen = set()
    while stack:
        cur = stack.pop()
        loc = cur.location
        if loc.file and Path(loc.file.name) != header:
            continue
        if cur.kind in (
            ci.CursorKind.CLASS_TEMPLATE,
            ci.CursorKind.FUNCTION_TEMPLATE,
            ci.CursorKind.CLASS_TEMPLATE_PARTIAL_SPECIALIZATION,
        ):
            skipped.append(loc.line)
            continue
        if cur.kind == ci.CursorKind.ENUM_CONSTANT_DECL:
            constants.append(
                {
                    "name": qualified(cur),
                    "value": cur.enum_value,
                    "line": loc.line,
                    "column": loc.column,
                }
            )
            continue
        if cur.kind not in kinds:
            stack.extend(cur.get_children())
            continue
        if cur.access_specifier in (
            ci.AccessSpecifier.PRIVATE,
            ci.AccessSpecifier.PROTECTED,
        ):
            continue
        name = cur.mangled_name
        if not name or name in seen:
            continue
        if cpp and qualified(cur) == cpp["class"] + "::" + cpp["read"]:
            check_fields(cur.result_type.get_canonical(), cpp)
        seen.add(name)
        yield {
            "name": qualified(cur),
            "line": loc.line,
            "symbol": name,
            "exported": name in exports,
            "result": cur.result_type.get_canonical().spelling,
            "args": [a.type.get_canonical().spelling for a in cur.get_arguments()],
            "variadic": cur.type.is_function_variadic(),
            "method": cur.kind == ci.CursorKind.CXX_METHOD,
            "static": cur.kind == ci.CursorKind.CXX_METHOD and cur.is_static_method(),
        }


def check_cpp(rows, cpp, header):
    if cpp["header"] != header.name:
        raise ValueError("header does not match plan")
    matches = {}
    for role in ("power_on", "power_off", "cancel", "read"):
        name = cpp["class"] + "::" + cpp[role]
        methods = [r for r in rows if r["method"] and r["name"] == name]
        if len(methods) != 1:
            raise ValueError("missing or overloaded method: " + name)
        row = methods[0]
        expected = ["unsigned int"] if role == "read" else []
        if (
            not row["exported"]
            or row["static"]
            or row["variadic"]
            or row["args"] != expected
            or (role != "read" and row["result"] != "int")
        ):
            raise ValueError("unsupported or missing method: " + name)
        matches[role] = row["symbol"]
    return matches


def error_candidates(constants, enum):
    codes = {}
    for entry in constants:
        parent, _, name = entry["name"].rpartition("::")
        if parent != enum:
            continue
        code = entry["value"]
        if code == 0:
            continue
        if not -(2**31) <= code < 2**31 or code in codes:
            raise ValueError("out-of-range or duplicate error code")
        if not re.fullmatch("[A-Za-z_][A-Za-z_0-9]{0,63}", name):
            raise ValueError("unsupported error identifier")
        codes[code] = f"error {code} {name}"
    if not codes:
        raise ValueError("no nonzero codes in requested error enum")
    return list(codes.values())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("header", type=Path)
    parser.add_argument("-I", dest="includes", type=Path, action="append", default=[])
    parser.add_argument("--language", choices=["c", "c++"], default="c++")
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--plan", type=Path, help="JSON from hard check for a C++ bridge"
    )
    group.add_argument(
        "--lifetime", type=Path, help="Reviewed C++ construction and lifecycle roles"
    )
    group.add_argument("--channel", help="candidate C channel export")
    parser.add_argument(
        "--include",
        type=Path,
        action="append",
        default=[],
        help="Prerequisite header for model types",
    )
    parser.add_argument(
        "--example", type=Path, help="Optional C++ source for lexical call evidence"
    )
    group.add_argument(
        "--error-enum", help="Qualified name of a reviewed SDK error enum"
    )
    opts = parser.parse_args()
    if opts.example and not opts.lifetime:
        parser.error("--example requires --lifetime")
    inventory = json.loads(opts.inventory.read_text())
    args = ["-x", opts.language, "-std=c++17" if opts.language == "c++" else "-std=c11"]
    args += ["-I" + str(p.resolve(strict=True)) for p in opts.includes]
    for prerequisite in opts.include:
        args.extend(["-include", str(prerequisite.resolve(strict=True))])
    header = opts.header.resolve(strict=True)
    host = {"x86_64": "X86_64", "aarch64": "Aarch64"}.get(platform.machine())
    if host is None or host != inventory["architecture"]:
        raise ValueError("header review requires a matching x86_64 or aarch64 host")
    lifetime = json.loads(opts.lifetime.read_text()) if opts.lifetime else None
    if (
        isinstance(lifetime, dict)
        and lifetime.get("source", {}).get("kind") == "cpp.session"
    ):
        mapping = lifetime["source"]["plan"]["cpp"]
        if Path(mapping["header"]).name != header.name:
            raise ValueError("header does not match session plan")
        lifetime = {
            k: mapping[k]
            for k in ("ownership", "factory", "connect", "status", "disconnect")
            if k in mapping
        }
        lifetime["types"] = [mapping["class"]]
    if opts.lifetime:
        from review_lifetime import example_sites, review

        if opts.language != "c++":
            raise ValueError("lifetime review requires C++")
        result = review(
            header,
            args,
            set(inventory["exports"]),
            lifetime,
        )
        result.update(executed=False, signature_verified=False, architecture=host)
        if opts.example:
            result["example_call_sites"] = example_sites(
                opts.example.resolve(strict=True), args, result
            )
        print(json.dumps(result))
        if result["matched"] != result["requested"]:
            sys.exit("missing lifecycle exports")
        return
    cpp = None
    if opts.plan:
        cpp = json.loads(opts.plan.read_text())["interface"]["library"]["cpp"]
    skipped, constants = [], []
    rows = sorted(
        declarations(header, args, set(inventory["exports"]), skipped, cpp, constants),
        key=lambda r: r["line"],
    )
    result = {
        "declarations": rows,
        "enum_constants": sorted(
            constants, key=lambda row: (row["line"], row["column"])
        ),
        "skipped_template_lines": sorted(skipped),
        "matched": sum(r["exported"] for r in rows),
        "architecture": inventory["architecture"],
        "signature_verified": False,
        "executed": False,
    }
    if opts.error_enum:
        result["error_candidates"] = error_candidates(
            result["enum_constants"], opts.error_enum
        )
    if opts.plan:
        result["roles"] = check_cpp(rows, cpp, header)
    if opts.channel:
        hits = [
            r
            for r in rows
            if r["symbol"] == opts.channel
            and r["exported"]
            and r["name"] == opts.channel
            and not r["method"]
            and not r["variadic"]
            and r["result"] == "int"
            and r["args"] == ["unsigned int", "double *"]
        ]
        if len(hits) != 1:
            raise ValueError("missing export or unsupported channel declaration")
        result["channel_candidate"] = opts.channel
    print(json.dumps(result))


if __name__ == "__main__":
    try:
        main()
    except (
        OSError,
        ValueError,
        TypeError,
        KeyError,
        ci.TranslationUnitLoadError,
    ) as exc:
        sys.exit(str(exc))
