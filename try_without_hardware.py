"""try_without_hardware.py - open the GUI against an emulated timing Pico (no board needed).

    python3 try_without_hardware.py [--board ver2|rev1]

The real firmware (firmware/main.py) runs under tests/fw_host.py with emulated hardware on a pseudo-terminal, and the
GUI starts connected to it, so Run, Upload and the Manual tab all work as on the bench.  macOS and Linux only (it needs
a pty); on Windows use a real Pico.
"""
import argparse, os, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "tests"))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--board", choices=("ver2", "rev1"), default="ver2",
                    help="which timing board the emulated Pico reports (default ver2, the Timing Board VER 2.0)")
    a = ap.parse_args()
    if os.name == "nt":
        sys.exit("The emulated Pico needs a pseudo-terminal (macOS or Linux). On Windows, connect a real Pico.")
    import support
    run_dir = tempfile.mkdtemp(prefix="ppg_try_")
    env = {"PPG_FW_GP20": "0"} if a.board == "ver2" else {}       # VER 2.0's board-ID strap holds GP20 low
    emu = support.FirmwareProcess(run_dir=run_dir, env=env)
    emu.start()
    print(f"emulated timing Pico on {emu.port} (board {a.board}); starting the GUI ...")
    try:
        subprocess.call([sys.executable, os.path.join(HERE, "pico_ppg_software.py"), "--port", emu.port,
                         "--board", a.board])
    finally:
        emu.stop()


if __name__ == "__main__":
    main()
