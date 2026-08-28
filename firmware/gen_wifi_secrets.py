"""Generate pico_rmp_car/wifi_secrets.h from the repo-root .env.

The Pico has no filesystem to read a .env from at runtime, so its credentials
have to be compiled in. This script is the seam that lets one .env feed both
halves of the link: the firmware here and the Pi's access point in
raspberry_pi/setup_ap.sh.

    python firmware/gen_wifi_secrets.py           # write the header
    python firmware/gen_wifi_secrets.py --check   # verify only, exit 1 if stale

flash.bat runs it before every compile, so the header cannot lag behind .env.
A stale credential header reports BADAUTH, which looks exactly like a mistyped
AP password.

Entry 0 is the only entry that takes the static IP. That is applied here rather
than left to .env, so it cannot be got wrong by reordering lines.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
ENV = REPO / ".env"
OUT = HERE / "pico_rmp_car" / "wifi_secrets.h"

MAX_ENTRIES = 8

BANNER = """// wifi_secrets.h — GENERATED FILE. Do not edit, do not commit.
//
// Written by firmware/gen_wifi_secrets.py from the repo-root .env, which is
// gitignored. Edit .env and re-run flash.bat; editing this file directly means
// the next flash silently reverts you.
//
// Entry 0 takes the static IP; every later entry is a DHCP fallback.
"""


def read_env(path: Path) -> dict[str, str]:
    """Minimal .env reader: KEY=VALUE, # comments, optional surrounding quotes.

    Not python-dotenv: this runs from a .bat on a machine that may have nothing
    installed. Values are taken literally -- no interpolation, no escapes, since
    a Wi-Fi PSK may contain $ and \\ and must survive unchanged.
    """
    out: dict[str, str] = {}
    if not path.exists():
        return out
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if "=" not in line:
            continue
        key, _, val = line.partition("=")
        key = key.strip()
        val = val.strip()
        if len(val) >= 2 and val[0] == val[-1] and val[0] in "\"'":
            val = val[1:-1]
        out[key] = val
    return out


def c_string(s: str) -> str:
    """Quote for a C string literal. Only \\ and " can break out."""
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def build(env: dict[str, str]) -> tuple[str, list[str]]:
    rows: list[str] = []
    names: list[str] = []
    for i in range(MAX_ENTRIES):
        ssid = env.get(f"WIFI_SSID_{i}", "").strip()
        if not ssid:
            continue
        psk = env.get(f"WIFI_PSK_{i}", "")
        static = "true " if not rows else "false"
        rows.append(f"  {{ {c_string(ssid)}, {c_string(psk)}, {static} }}")
        names.append(ssid)

    if not rows:
        raise SystemExit(
            f"no WIFI_SSID_n set in {ENV}\n"
            "Copy .env.example to .env and fill in at least entry 0."
        )

    body = BANNER + "\n#pragma once\n\n#define WIFI_SECRETS_PRESENT 1\n\n"
    body += "#define WIFI_NETWORK_TABLE \\\n"
    body += ", \\\n".join(rows) + "\n"
    return body, names


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--check", action="store_true",
                   help="verify the header matches .env; do not write")
    args = p.parse_args(argv)

    if not ENV.exists():
        print(f"ERROR: {ENV} not found.", file=sys.stderr)
        print("Copy .env.example to .env and fill in your Wi-Fi credentials.",
              file=sys.stderr)
        return 2

    text, names = build(read_env(ENV))

    if args.check:
        if not OUT.exists() or OUT.read_text(encoding="utf-8") != text:
            print(f"STALE: {OUT.name} does not match .env", file=sys.stderr)
            return 1
        print(f"{OUT.name} is current")
        return 0

    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(text, encoding="utf-8")
    # Names only. Printing a PSK here would put it in every build log and in
    # the scrollback of anyone screen-sharing a flash.
    print(f"wifi_secrets.h <- .env  ({len(names)} networks: {', '.join(names)})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
