"""Resolve reviewed C++ lifetime calls in an unsaved Clang translation unit."""

import re
from pathlib import Path

from clang import cindex as ci

IDENT = r"[A-Za-z_][A-Za-z_0-9]*"
NAME = rf"{IDENT}(?:::{IDENT})*"
TYPE = rf"{NAME}(?:<{NAME}(?:,{NAME})*>)?"
OWNERS = {"shared": "shared_ptr", "unique": "unique_ptr"}


def review(header, args, exports, spec):
    if not isinstance(spec, dict) or set(spec) - {
        "types",
        "factory",
        "ownership",
        "connect",
        "status",
        "disconnect",
    }:
        raise ValueError("expected a lifetime review object with known fields")
    types = spec.get("types")
    if (
        not isinstance(types, list)
        or not 1 <= len(types) <= 16
        or any(
            not isinstance(t, str) or len(t) > 256 or not re.fullmatch(TYPE, t)
            for t in types
        )
        or len(set(types)) != len(types)
    ):
        raise ValueError("expected distinct concrete C++ type names")
    ownership = spec.get("ownership")
    if ownership not in (*OWNERS, "direct") or ("factory" in spec) != (
        ownership != "direct"
    ):
        raise ValueError(
            "shared/unique require a factory, direct requires a string constructor"
        )
    roles = ["connect", "disconnect"]
    if "factory" in spec:
        roles.append("factory")
    if "status" in spec:
        roles.append("status")
    names = [spec.get(k) for k in roles]
    if any(not isinstance(n, str) or not re.fullmatch(IDENT, n) for n in names) or len(
        set(names)
    ) != len(names):
        raise ValueError("expected distinct method names")
    if not re.fullmatch(r"[a-zA-Z0-9_.-]+", header.name):
        raise ValueError("unsupported header name")
    source = [
        "#include <string>",
        "#include <memory>",
        "#include <type_traits>",
        f'#include "{header.name}"',
    ]
    expected = {}
    for index, typ in enumerate(types):
        source += [
            f"namespace hard_review_{index} {{",
            f"using Target = ::{typ};",
            "static_assert(std::is_nothrow_destructible_v<Target>);",
            "void inspect(Target& device) {",
        ]

        def call(role, code, kind, typ=typ, source=source):
            source.append(code)
            expected[len(source)] = (typ, role, kind)

        if ownership == "direct":
            call(
                "constructor",
                "Target instance(std::string{});",
                ci.CursorKind.CONSTRUCTOR,
            )
        else:
            owner = OWNERS[ownership]
            call(
                "factory",
                f"auto instance = Target::{spec['factory']}(std::string{{}});",
                ci.CursorKind.CXX_METHOD,
            )
            source.append(
                f"static_assert(std::is_same_v<decltype(Target::{spec['factory']}(std::string{{}})), std::{owner}<Target>>);"
            )
        for role in ("connect", "status", "disconnect"):
            if role in spec:
                call(role, f"(void)device.{spec[role]}();", ci.CursorKind.CXX_METHOD)
        # AST only. No source file or executable is emitted. This expression
        # identifies the destructor symbol, not a suggested call on a smart pointer.
        call("destructor", "device.~Target();", ci.CursorKind.DESTRUCTOR)
        source.append("} }")
    filename = str(header.parent / "hard_review.cpp")
    unit = ci.Index.create().parse(
        filename,
        args=["-I" + str(header.parent), *args],
        unsaved_files=[(filename, "\n".join(source))],
    )
    errors = [str(d) for d in unit.diagnostics if d.severity >= ci.Diagnostic.Error]
    if errors:
        raise ValueError("\n".join(errors[:5]))
    results = {t: {} for t in types}
    for scope in unit.cursor.get_children():
        if not scope.location.file or scope.location.file.name != filename:
            continue
        for call_expr in scope.walk_preorder():
            line = call_expr.location.line
            if call_expr.kind != ci.CursorKind.CALL_EXPR or line not in expected:
                continue
            typ, role, kind = expected[line]
            decl = call_expr.referenced
            if not decl or decl.kind != kind:
                continue
            parent = decl.semantic_parent.type.get_canonical().spelling
            if parent.replace(" ", "") != typ:
                continue
            if kind == ci.CursorKind.CXX_METHOD:
                if decl.spelling != spec[role] or decl.is_static_method() != (
                    role == "factory"
                ):
                    raise ValueError(f"unexpected method for {typ} {role}")
                required = {
                    "connect": "bool",
                    "status": "bool",
                    "disconnect": "void",
                }.get(role)
                if required and decl.result_type.get_canonical().spelling != required:
                    raise ValueError(f"unexpected return for {typ} {role}")
            if decl.type.is_function_variadic():
                raise ValueError("variadic methods are unsupported")
            if role in results[typ]:
                raise ValueError(f"ambiguous {typ} {role}")
            results[typ][role] = {
                "symbol": decl.mangled_name,
                "exported": decl.mangled_name in exports,
                "signature": decl.type.spelling,
                "line": decl.location.line,
                "header": decl.location.file.name,
            }
    for typ, role, _ in expected.values():
        if role not in results[typ]:
            raise ValueError(f"unresolved {typ} {role}")
    return {
        "ownership": ownership,
        "types": results,
        "matched": sum(
            row["exported"] for group in results.values() for row in group.values()
        ),
        "requested": len(expected),
    }


def example_sites(example, args, result):
    """Report lexical call sites only. Branches and aliasing require human review."""
    symbols = {
        detail["symbol"]: (typ, role)
        for typ, roles in result["types"].items()
        for role, detail in roles.items()
    }
    unit = ci.Index.create().parse(str(example), args=args)
    errors = [str(d) for d in unit.diagnostics if d.severity >= ci.Diagnostic.Error]
    if errors:
        raise ValueError("\n".join(errors[:5]))
    sites = []
    stack = [unit.cursor]
    while stack:
        cur = stack.pop()
        loc = cur.location
        if loc.file and Path(loc.file.name) != example:
            continue
        if cur.kind in (
            ci.CursorKind.FUNCTION_TEMPLATE,
            ci.CursorKind.CLASS_TEMPLATE,
            ci.CursorKind.CLASS_TEMPLATE_PARTIAL_SPECIALIZATION,
        ):
            continue
        stack.extend(cur.get_children())
        if cur.kind != ci.CursorKind.CALL_EXPR:
            continue
        decl = cur.referenced
        if not decl or decl.kind not in (
            ci.CursorKind.CXX_METHOD,
            ci.CursorKind.CONSTRUCTOR,
        ):
            continue
        match = symbols.get(decl.mangled_name)
        if match:
            sites.append(
                {
                    "type": match[0],
                    "role": match[1],
                    "line": loc.line,
                    "column": loc.column,
                }
            )
    if not sites:
        raise ValueError("no reviewed calls found in example")
    return sorted(sites, key=lambda site: (site["line"], site["column"]))
