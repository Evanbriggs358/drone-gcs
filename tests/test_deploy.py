"""What is installed on the Raspberry Pi, checked as far as a laptop can."""

from __future__ import annotations

import ast
import io
import re
import sys
import tokenize
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / "deploy"
PI_CODE = sorted(
    p for folder in ("companion", "link", "planning") for p in (ROOT / "gcs" / folder).glob("*.py")
)


def settings(name):
    """The lines of a config file that are not comments."""
    lines = (DEPLOY / name).read_text(encoding="utf-8").splitlines()
    return [line for line in lines if line and not line.startswith("#")]


def test_the_service_does_not_depend_on_a_router():
    """The direct serial link has to work before a router is added, or without one."""
    unit = settings("drone-companion.service")
    assert not [line for line in unit if re.match(r"(Requires|BindsTo|Requisite)=", line)]


def test_the_service_has_no_username_built_in():
    text = "\n".join(settings("drone-companion.service"))
    assert "/home/" not in text and "User=@USER@" in text
    script = (DEPLOY / "install-pi.sh").read_text(encoding="utf-8")
    for part in set(re.findall(r"@[A-Z]+@", text)):
        assert f"s|{part}|" in script


def test_the_service_uses_the_virtual_environment():
    """The system Python cannot have the packages: Bookworm refuses to install them."""
    unit = settings("drone-companion.service")
    assert any(line.startswith("ExecStart=@REPO@/.venv/bin/python ") for line in unit)
    assert "--system-site-packages" in (DEPLOY / "install-pi.sh").read_text(encoding="utf-8")


def test_shell_script_has_linux_line_endings():
    assert b"\r" not in (DEPLOY / "install-pi.sh").read_bytes()


def test_every_package_the_pi_code_imports_is_listed():
    listed = {re.split(r"[><=]", line)[0] for line in settings("requirements-pi.txt")}
    packages = {"PIL": "pillow", "serial": "pyserial", "pydantic": "fastapi", "ifaddr": "zeroconf"}
    for path in PI_CODE:
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom) and not node.level:
                names = [node.module]
            else:
                continue
            for name in (n.split(".")[0] for n in names):
                if name not in sys.stdlib_module_names and name not in ("picamera2", "gcs"):
                    assert packages.get(name, name) in listed, f"{path.name} imports {name}"


@pytest.mark.parametrize("path", PI_CODE, ids=lambda p: f"{p.parent.name}/{p.name}")
def test_pi_code_is_valid_python_3_11(path):
    source = path.read_text(encoding="utf-8")
    ast.parse(source, feature_version=(3, 11))
    if sys.version_info < (3, 12):
        return
    # 3.12 began to allow a string inside an f-string to use the same quotes, or a
    # backslash. The parser above does not notice.
    quotes = []
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        kind = tokenize.tok_name[token.type]
        if kind in ("STRING", "FSTRING_START") and quotes:
            quote = re.sub(r"^[a-zA-Z]*", "", token.string)[0]
            assert quote != quotes[-1], f"line {token.start[0]}"
            assert "\\" not in token.string, f"line {token.start[0]}"
        if kind == "FSTRING_START":
            body = re.sub(r"^[a-zA-Z]*", "", token.string)
            quotes.append(body if len(body) == 3 else body[0])
        elif kind == "FSTRING_END":
            quotes.pop()
