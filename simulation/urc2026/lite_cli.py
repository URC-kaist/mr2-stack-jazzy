"""Validate Lite options before building or creating a virtual interface."""
import argparse


def parse_args(args=None, *, standalone=False):
    parser = argparse.ArgumentParser(prog="lite_engine.py" if standalone else "run-lite.sh",
                                     allow_abbrev=False, description="MR2 MuJoCo Lite",
                                     epilog=None if standalone else "Use run-lite.sh --build to rebuild without starting.")
    parser.add_argument("mode", choices=("direct", "vcan"), nargs="?", default="direct")
    parser.add_argument("--year", choices=("2026", "2027"), default="2027")
    parser.add_argument("--arm", choices=("none", "legacy", "2027"), default="none")
    parser.add_argument("--cameras", choices=("off", "front", "all", "sbs"), default="all")
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--gui", action="store_true", help="Open the MuJoCo viewer")
    display.add_argument("--headless", dest="gui", action="store_false")
    parser.set_defaults(gui=False)
    if standalone:
        parser.add_argument("--stats")
        parser.add_argument("--no-lander", action="store_true")
    else:
        parser.add_argument("--no-browser", action="store_true")
    options = parser.parse_args(args)
    if options.arm == "2027" and options.year != "2027":
        parser.error("--arm 2027 requires --year 2027")
    return options


if __name__ == "__main__":
    parse_args()
