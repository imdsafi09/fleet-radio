"""Say what the radio did, in text, as tables and as a picture."""

import csv

import numpy as np


def pairs(robots):
    return [(a, b) for i, a in enumerate(robots) for b in robots[i + 1:]]


def link_history(exchange, start, stop, step=500_000_000):
    """times, and {pair: rows of (distance, walls, loss)} every half second."""
    times = np.arange(start, stop + 1, step)
    return times, {pair: np.array([exchange.look(*pair, int(t)) for t in times])
                   for pair in pairs(exchange.config.robots)}


def state(loss):
    """0 no link, 1 weak, 2 good."""
    return 0 if loss >= 1 else 1 if loss > 0.05 else 2


def print_links(times, links):
    print(f"\nLinks over {(times[-1] - times[0]) / 1e9:.0f} s"
          "\n                           good    weak   no link   times connected")
    for (a, b), rows in links.items():
        states = np.array([state(v) for v in rows[:, 2]])
        good, weak, none = (100 * np.mean(states == k) for k in (2, 1, 0))
        up = states > 0
        contacts = int(up[0]) + int((up[1:] & ~up[:-1]).sum())
        print(f"  {a + ' - ' + b:22s} {good:4.0f} %  {weak:4.0f} %  {none:6.0f} %   {contacts:8d}")


def print_topics(tallies):
    """One line per topic, all links together."""
    print("\nMessages (each one counts once per robot it is sent to)"
          "\n                           sent  arrived    lost  dropped  waiting  typical delay")
    for topic in sorted({key[2] for key in tallies}):
        own = [t for key, t in tallies.items() if key[2] == topic]

        def total(*names):
            return sum(getattr(t, name) for t in own for name in names)

        delays = [d for t in own for d in t.delays_ns]
        delay = show_time(np.median(delays)) if delays else "-"
        print(f"  {topic:22s} {total('sent'):6d}  {total('arrived'):7d}  "
              f"{total('out_of_range', 'packet_lost'):6d}  {total('replaced', 'expired'):7d}  "
              f"{total('waiting'):7d}  {delay:>13s}")


def show_time(ns):
    return f"{ns / 1e6:.0f} ms" if ns < 1e9 else f"{ns / 1e9:.1f} s"


def save_tables(folder, times, links, tallies):
    with open(folder / "links.csv", "w", encoding="utf-8", newline="") as file:
        table = csv.writer(file, lineterminator="\n")
        table.writerow(["time", "robot_a", "robot_b", "distance_m", "walls", "packets_lost"])
        for (a, b), rows in links.items():
            for t, (distance, walls, loss) in zip(times, rows):
                table.writerow([f"{t // 10**9}.{t % 10**9:09d}", a, b, f"{distance:.2f}",
                                int(walls), f"{loss:.3f}"])
    with open(folder / "messages.csv", "w", encoding="utf-8", newline="") as file:
        table = csv.writer(file, lineterminator="\n")
        names = ["sent", "arrived", "out_of_range", "packet_lost", "replaced", "expired",
                 "waiting", "bytes_sent", "bytes_arrived"]
        table.writerow(["from", "to", "topic", *names, "airtime_s", "median_delay_s",
                        "longest_delay_s"])
        for key, tally in sorted(tallies.items()):
            delays = np.array(tally.delays_ns) / 1e9
            table.writerow([*key, *(getattr(tally, n) for n in names),
                            f"{tally.airtime_ns / 1e9:.3f}",
                            *([f"{np.median(delays):.3f}", f"{delays.max():.3f}"]
                              if len(delays) else ["", ""])])


def picture(path, times, links):
    """A timeline: when could each pair talk? Returns False without matplotlib."""
    try:
        import matplotlib
    except ImportError:
        return False
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch

    ink, soft = "#191919", "#666666"
    colors = ("#ececec", "#9cc4f2", "#1c62b5")  # one hue, light to dark: worse to better
    figure, axis = plt.subplots(figsize=(9, 1.5 + 0.42 * len(links)), layout="constrained")
    seconds = (times - times[0]) / 1e9
    step = seconds[1] - seconds[0] if len(seconds) > 1 else 1.0
    for row, values in enumerate(links.values()):
        states = np.array([state(v) for v in values[:, 2]])
        edges = np.flatnonzero(np.diff(states)) + 1
        for part in np.split(np.arange(len(states)), edges):
            axis.barh(row, len(part) * step, left=seconds[part[0]], height=0.62,
                      color=colors[states[part[0]]])
    axis.set_yticks(range(len(links)), [f"{a} - {b}" for a, b in links])
    axis.invert_yaxis()
    axis.set_xlim(0, seconds[-1] + step)
    axis.set_xlabel("time (s)", color=soft, fontsize=8)
    axis.tick_params(axis="x", length=0, labelsize=8, colors=soft)
    axis.tick_params(axis="y", length=0, labelsize=9, colors=ink)
    for spine in axis.spines.values():
        spine.set_visible(False)
    axis.set_title("When can the robots talk?", loc="left", color=ink, fontsize=12)
    figure.legend([Patch(color=c) for c in reversed(colors)],
                  ["good link", "weak (over 5 % of packets lost)", "no link"],
                  loc="outside lower left", ncols=3, frameon=False, fontsize=8, labelcolor=soft)
    figure.savefig(path, dpi=130, facecolor="white")
    plt.close(figure)
    return True
