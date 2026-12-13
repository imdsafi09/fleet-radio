"""Send the messages of a recorded bag through the radio."""

import shutil
from pathlib import Path

from . import RadioError


def run_bag(source, out, exchange, distro="humble", progress=None):
    """Copy the bag and add what each robot would have received. Returns (start, stop)."""
    try:
        from rosbags.highlevel import AnyReader
        from rosbags.highlevel.anyreader import AnyReaderError
        from rosbags.rosbag2 import ReaderError, StoragePlugin, Writer
        from rosbags.typesys import Stores, get_typestore
    except ImportError:
        raise RadioError("Reading bags needs one more package: pip install rosbags") from None
    source, out = Path(source), Path(out)
    if not source.exists():
        raise RadioError(f"There is no bag at {source}.")
    if out.exists():
        raise RadioError(f"{out} already exists. Choose another name with -o.")
    try:
        store = get_typestore(Stores(f"ros2_{distro}"))
    except ValueError:
        raise RadioError(f"Unknown ROS 2 distribution: {distro}.") from None
    try:
        reader = AnyReader([source], default_typestore=store)
        reader.open()
    except (AnyReaderError, ReaderError, OSError) as error:
        raise RadioError(f"Cannot read {source}: {error}") from None
    try:
        have = {c.topic for c in reader.connections}
        missing = sorted(set(exchange.inputs) - have)
        if len(missing) == len(exchange.inputs):
            raise RadioError("None of the shared topics are in the bag. "
                             f"Looked for: {', '.join(missing)}.")
        if missing:
            print(f"Not in the bag, so never sent: {', '.join(missing)}")
        files = [source] if source.is_file() else list(source.iterdir())
        mcap = any(".mcap" in f.name for f in files)
        writer = Writer(out, version=8,
                        storage_plugin=StoragePlugin.MCAP if mcap else StoragePlugin.SQLITE3)
        done = False
        try:
            with writer:
                _copy(reader, writer, exchange, progress)
            done = True
        finally:
            if not done:
                shutil.rmtree(out, ignore_errors=True)  # only what this run created
        return reader.start_time, reader.end_time
    finally:
        reader.close()


def _copy(reader, writer, exchange, progress):
    topics, skipped = {}, set()

    def write(topic, conn, t, data):
        key = topic, conn.msgtype
        if key not in topics:
            topics[key] = writer.add_connection(topic, conn.msgtype, typestore=reader.typestore,
                                                offered_qos_profiles=conn.ext.offered_qos_profiles)
        writer.write(topics[key], t, data)

    def arrivals(t):
        for when, topic, data, conn in exchange.due(t):
            write(topic, conn, when, data)

    for number, (conn, t, data) in enumerate(reader.messages()):
        arrivals(t)
        if conn.msgtype not in reader.typestore.fielddefs:
            if conn.topic not in skipped:
                skipped.add(conn.topic)
                print(f"Left out {conn.topic}: the bag does not describe {conn.msgtype}")
            continue
        write(conn.topic, conn, t, data)
        if conn.topic in exchange.inputs:
            exchange.heard(t, conn.topic, data, conn)
        if progress and number % 500 == 0:
            progress((t - reader.start_time) / max(reader.duration, 1))
    arrivals(reader.end_time)
