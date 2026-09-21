#!/usr/bin/env python3
"""Small regression tests for NOKOV capture helpers."""

from argparse import Namespace

from capture_nokov_hand24 import (
    initialize_sdk_client,
    numeric_valid,
    selected_rigid_body_names,
)


class FakeClient:
    def __init__(self) -> None:
        self.calls = []

    def PySetDataCallback(self, callback, user_data):
        self.calls.append(("callback", callback, user_data))
        return 0

    def PySetMulticastAddress(self, address):
        self.calls.append(("multicast", address))
        return 0

    def Initialize(self, server):
        self.calls.append(("initialize", server))
        return 0


def main() -> int:
    client = FakeClient()
    callback = lambda *_args: None
    initialize_sdk_client(client, "10.1.1.198", callback, "239.239.239.52")
    assert [call[0] for call in client.calls] == [
        "callback", "multicast", "initialize"
    ]
    assert client.calls[-1][1] == b"10.1.1.198"

    assert numeric_valid((12.0, -34.0, 56.0))
    assert not numeric_valid((9_999_999.0, 9_999_999.0, 9_999_999.0))
    assert not numeric_valid((float("nan"), 1.0, 2.0))
    assert numeric_valid((100.0, 200.0, 300.0, 0.0, 0.0, 0.0, 1.0), quaternion=True)
    assert not numeric_valid(
        (9_999_999.0, 9_999_999.0, 9_999_999.0, 9_999_999.0, 0.0, 0.0, 1.0),
        quaternion=True,
    )
    assert selected_rigid_body_names(Namespace(rigid_body=[], head_rigidbody="head")) == [
        "head"
    ]
    assert selected_rigid_body_names(
        Namespace(rigid_body=["hmd", "left", "left", "right"], head_rigidbody="legacy")
    ) == ["hmd", "left", "right"]
    print("capture core tests: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
