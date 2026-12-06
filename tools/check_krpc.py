"""Tests the kRPC connection without controlling any vessel."""

import krpc


def main():
    try:
        conn = krpc.connect(name="Python connection test", address="127.0.0.1")
    except OSError as exc:
        print(f"No connection to KSP: {exc}")
        print("Start KSP, load a save and click Start server in the kRPC window.")
        return 1
    try:
        print(f"Connected! kRPC server: {conn.krpc.get_status().version}")
    finally:
        conn.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
