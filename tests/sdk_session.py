"""Exercise the real CLI and compiler with a memory-only C++ library."""

import os
import subprocess
import tempfile
from pathlib import Path

hard = Path(os.environ.get("HARD_BIN", "target/debug/hard")).resolve()
fixture = Path("examples/cpp/lifetime/session.hard").read_text()
spec = fixture.replace("demo::Session<demo::Arm>", "sample::Client<int>")


def run(*args, ok=True, commands=""):
    proc = subprocess.run(
        [hard, *args],
        check=False,
        input=commands,
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert proc.returncode == (0 if ok else 1), (args, proc.stderr, proc.stdout)
    return proc


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    header = root / "session.hpp"
    header.write_bytes(Path("tests/sdk_session.cpp").read_bytes())
    library = root / "session.so"
    subprocess.run(
        [
            "c++",
            "-std=c++17",
            "-shared",
            "-fPIC",
            "-DIMPLEMENT_FIXTURE",
            "-x",
            "c++",
            header,
            "-o",
            library,
        ],
        check=True,
    )
    path = root / "session.hard"
    for bad in [
        spec.replace("cpp factory create", ""),
        spec.replace("session.hpp", "../session.hpp"),
        spec.replace("Client<int>", "Client<int>();"),
        spec.replace("cpp cleanup after_attempt", "cpp cleanup retry"),
        spec.replace("cpp status connected", "cpp status disconnect"),
        spec.replace(
            "cpp connect connect", "cpp connect connect\n        cpp connect next"
        ),
        spec.replace("cpp status connected", "motion wrist -1 1 1 1"),
    ]:
        path.write_text(bad)
        run("check", path, ok=False)

    def attempt(address, ok, commands="status\ndisconnect\n"):
        proc = run(
            "connect",
            path,
            "--address",
            address,
            "--allow-native",
            "--execute",
            ok=ok,
            commands=commands,
        )
        return [
            line for line in proc.stdout.splitlines() if line != '{"connected":true}'
        ]

    start = ["construct", "connect"]
    end = ["disconnect", "destroy"]
    for ownership in ["shared", "unique", "direct"]:
        text = spec.replace("ownership shared", "ownership " + ownership)
        if ownership != "shared":
            text = text.replace(
                "cpp factory create",
                "cpp factory unique" if ownership == "unique" else "",
            )
        path.write_text(text)
        run("build-cpp", path)
        run("inspect", path)
        assert attempt("memory", True) == start + ["status 1", "status 2"] + end
    path.write_text(spec)
    run("inspect", path, ok=False)
    assert attempt("memory", False) == []
    run("build-cpp", path)
    assert not run(
        "connect", path, "--address", "memory", "--allow-native", ok=False
    ).stdout
    assert attempt("null", False) == []
    assert attempt("throw_create", False) == ["construct"]
    for mode in ["reject", "throw_connect"]:
        assert attempt(mode, False) == start + end
    assert attempt("throw_status", False) == start + ["status 1"] + end
    for mode in ["throw_close", "lost"]:
        assert attempt(mode, False) == start + ["status 1", "status 2"] + end
    assert attempt("memory", True, "") == start + ["status 1"] + end
    assert attempt("memory", False, "power\n") == start + ["status 1"] + end
    path.write_text(spec.replace("after_attempt", "after_success"))
    run("build-cpp", path)
    assert attempt("reject", False) == start + ["destroy"]
    assert attempt("memory", True) == start + ["status 1", "status 2"] + end
    path.write_text(spec.replace("cpp factory create", "cpp factory unique"))
    run("build-cpp", path, ok=False)
    run("inspect", path, ok=False)
print(
    "PASS connection ownership, status, failure cleanup, stale bridge and permission checks"
)
