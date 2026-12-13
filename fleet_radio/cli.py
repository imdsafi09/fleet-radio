"""The fleet-radio command, for use without ROS 2."""

import argparse
import sys
from pathlib import Path

from . import RadioError, __version__
from .bag import run_bag
from .config import Exchange, load
from .report import link_history, picture, print_links, print_topics, save_tables
from .world import Tracks


def _parser():
    p = argparse.ArgumentParser(
        prog="fleet-radio",
        description="A radio between robots: range, walls, limited bandwidth and lost packets.")
    p.add_argument("--version", action="version", version=f"fleet-radio {__version__}")
    commands = p.add_subparsers(dest="command", required=True)
    links = commands.add_parser("links", help="show when the robots can talk to each other")
    links.add_argument("config", help="the settings file")
    links.add_argument("-o", "--out", help="picture to save (default: <settings>_links.png)")
    bag = commands.add_parser("bag", help="send the messages of a bag through the radio")
    bag.add_argument("config", help="the settings file")
    bag.add_argument("bag", help="a bag with every robot's topics, such as bag2fleet makes")
    bag.add_argument("-o", "--out", help="output folder (default: <bag>_radio)")
    bag.add_argument("--distro", default="humble",
                     help="ROS 2 version the bag came from, for older bags (default humble)")
    return p


def _load(path):
    exchange = Exchange(load(path))
    if not isinstance(exchange.config.positions, Tracks):
        raise RadioError("This needs positions from files; live positions only work in ROS 2.")
    return exchange


def _links(args):
    exchange = _load(args.config)
    times, links = link_history(exchange, *exchange.config.positions.span)
    print_links(times, links)
    path = Path(args.out or Path(args.config).with_name(Path(args.config).stem + "_links.png"))
    if picture(path, times, links):
        print(f"\nPicture: {path}")


def _bag(args):
    exchange = _load(args.config)
    source = Path(args.bag)
    out = Path(args.out) if args.out else source.with_name(source.stem + "_radio")
    if out.exists():
        raise RadioError(f"{out} already exists. Choose another name with -o.")
    out.mkdir(parents=True)
    try:
        start, stop = run_bag(source, out / "bag", exchange, args.distro, _progress)
    except BaseException:
        if not any(out.iterdir()):
            out.rmdir()
        raise
    if sys.stdout.isatty():
        print("\rSending 100 %")
    first, last = exchange.config.positions.span
    if last < start or first > stop:
        print("\nWARNING: the positions and the bag are from different times, so the robots\n"
              "  were treated as standing still.")
    times, links = link_history(exchange, start, stop)
    tallies = exchange.radio.tallies()
    print_links(times, links)
    print_topics(tallies)
    save_tables(out, times, links, tallies)
    picture(out / "links.png", times, links)
    print(f"\nSaved in {out}\nPlay it with:\n  ros2 bag play {out / 'bag'} --clock")


def _progress(fraction):
    if sys.stdout.isatty():
        print(f"\rSending {100 * fraction:3.0f} %", end="", flush=True)


def main(argv=None):
    args = _parser().parse_args(argv)
    try:
        (_links if args.command == "links" else _bag)(args)
    except RadioError as error:
        print(f"\nerror: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\nStopped.", file=sys.stderr)
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
