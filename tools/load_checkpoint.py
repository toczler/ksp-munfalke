import sys

import krpc


def main():
    if len(sys.argv) != 2:
        print("Usage: python tools/load_checkpoint.py <save_name>")
        print("Example: python tools/load_checkpoint.py Munfalke-Startbereit")
        return

    save_name = sys.argv[1]
    print("Connecting to kRPC...")
    conn = krpc.connect(name="KSP Checkpoint Loader")
    print("Connected:", conn.krpc.get_status().version)
    print("Loading checkpoint:", save_name)
    conn.space_center.load(save_name)
    conn.close()
    print("Done.")


if __name__ == "__main__":
    main()
