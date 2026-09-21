#!/usr/bin/env python3
"""Check a Linux XINGYING/NOKOV acquisition environment and live assets."""

from __future__ import annotations

import argparse
import json
import platform
import struct
import sys
import time
from pathlib import Path


SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_DIR = SCRIPT_DIR.parent
DEFAULT_WHEEL = (
    PROJECT_DIR
    / "vendor"
    / "nokov_python_sdk"
    / "nokovpy-3.0.1-py3-none-any.whl"
)

# The recorder contains the single SDK loader used on both Linux and Windows.
sys.path.insert(0, str(SCRIPT_DIR))
from capture_nokov_hand24 import (  # noqa: E402
    initialize_sdk_client,
    load_sdk,
    read_descriptions,
    selected_rigid_body_names,
    serializable_descriptions,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server", default="10.1.1.198")
    parser.add_argument("--sdk-wheel", type=Path, default=DEFAULT_WHEEL)
    parser.add_argument(
        "--xingying-binary",
        type=Path,
        default=Path("/usr/local/XINGYING/bin/XINGYING"),
    )
    parser.add_argument("--skip-live", action="store_true")
    parser.add_argument(
        "--stream-timeout", type=float, default=2.0, metavar="SECONDS",
        help="wait this long for a live mocap frame after connecting",
    )
    parser.add_argument("--head-rigidbody")
    parser.add_argument(
        "--rigid-body", action="append", default=[],
        help="exact rigid-body name; repeat for a multi-rigid PICO setup",
    )
    parser.add_argument("--hand-markerset", action="append", default=[])
    parser.add_argument("--expected-hand-markers", type=int, default=24)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    failures: list[str] = []
    warnings: list[str] = []

    print(f"Python: {sys.version.split()[0]}")
    print(f"Executable: {sys.executable}")
    print(f"Platform: {platform.platform()}")
    bits = struct.calcsize("P") * 8
    print(f"Python architecture: {bits}-bit")
    if platform.system() != "Linux":
        failures.append("this entry point is for Linux")
    if bits != 64:
        failures.append("NOKOV acquisition requires 64-bit Python")
    if sys.version_info < (3, 10):
        failures.append("Python 3.10 or newer is required")
    elif sys.version_info[:2] not in ((3, 10), (3, 11)):
        warnings.append("the delivered SDK was field-tested with Python 3.10/3.11")

    if args.xingying_binary.is_file():
        print(f"[OK] XINGYING binary: {args.xingying_binary}")
    else:
        failures.append(f"XINGYING binary not found: {args.xingying_binary}")

    try:
        sdk = load_sdk(args.sdk_wheel)
        client = sdk.PySDKClient()
        version = ".".join(str(value) for value in client.PyNokovVersion())
        print(f"[OK] NOKOV SDK native load: {version}")
    except Exception as exc:
        failures.append(f"cannot load NOKOV Linux SDK: {exc}")
        sdk = None
        client = None

    if args.stream_timeout < 0:
        failures.append("stream-timeout must be non-negative")

    if not args.skip_live and client is not None and sdk is not None:
        stream_state = {"frames": 0, "last_frame": None}

        def data_callback(frame_pointer, _user_data) -> None:
            if not frame_pointer:
                return
            stream_state["frames"] += 1
            stream_state["last_frame"] = int(frame_pointer.contents.iFrame)

        # Required ordering for the Linux SDK: its stream receiver is started
        # by Initialize(), so register the callback first.
        try:
            initialize_sdk_client(client, args.server, data_callback)
        except RuntimeError as exc:
            failures.append(
                f"{exc}; start XINGYING and enable SDK/Data Adapter broadcasting"
            )
        else:
            print(f"[OK] connected to XINGYING/NOKOV: {args.server}")
            try:
                descriptions = read_descriptions(client, sdk)
            except Exception as exc:
                failures.append(f"cannot read live asset descriptions: {exc}")
            else:
                print(json.dumps(
                    serializable_descriptions(descriptions),
                    ensure_ascii=False,
                    indent=2,
                ))
                rigid_names = set(descriptions["rigid_bodies"].values())
                for name in selected_rigid_body_names(args):
                    if name not in rigid_names:
                        failures.append(
                            f"rigid body {name!r} is not live; "
                            f"available={sorted(rigid_names)!r}"
                        )
                for name in args.hand_markerset:
                    markers = descriptions["marker_sets"].get(name)
                    if markers is None:
                        failures.append(
                            f"hand MarkerSet {name!r} is not live; "
                            f"available={sorted(descriptions['marker_sets'])!r}"
                        )
                    elif len(markers) != args.expected_hand_markers:
                        failures.append(
                            f"hand MarkerSet {name!r} has {len(markers)} markers; "
                            f"expected {args.expected_hand_markers}"
                        )
            deadline = time.monotonic() + args.stream_timeout
            while stream_state["frames"] == 0 and time.monotonic() < deadline:
                time.sleep(0.02)
            if stream_state["frames"]:
                print(
                    f"[OK] live mocap stream: frames={stream_state['frames']} "
                    f"last_frame={stream_state['last_frame']}"
                )
            else:
                failures.append(
                    "SDK control connection works but no live mocap frames arrived; "
                    "in XINGYING Data Broadcast select the 10.1.1.x NIC, enable "
                    "'Use SDK', and stop/start Live/Play; when XINGYING and this "
                    "client run on the same Linux host, disable SDK, change Mode "
                    "from Multicast to Unicast, enable SDK again, then resume Play"
                )

    for warning in warnings:
        print(f"[WARN] {warning}")
    if failures:
        for failure in failures:
            print(f"[FAIL] {failure}", file=sys.stderr)
        return 2
    mode = "SDK load only" if args.skip_live else "live connection"
    print(f"NOKOV Linux environment: OK ({mode})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
