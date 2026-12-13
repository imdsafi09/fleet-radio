# fleet-radio

**A realistic radio between robots, for testing multi-robot SLAM.**

On one computer, every ROS 2 robot hears every other robot instantly and perfectly. Real robots
drive out of range, lose contact behind walls and share a slow channel. fleet-radio puts that
back, so you find out whether your system copes before you take it outside.

![When the robots of the demo can talk](docs/links.png)

A message only gets through if the robots are close enough *at that moment*, with the walls
between them, and if the channel has room for it.

There are two ways to use it:

- **On a recording:** it works out what each robot would have received and writes a new bag.
  ROS 2 does not need to be installed.
- **Live in ROS 2:** a node passes messages between running robots.

## Try it on a recording

This uses a small demo made by [bag2fleet](https://github.com/imdsafi09/bag2fleet), which turns
one robot's recording into several robots.

```bash
git clone https://github.com/imdsafi09/fleet-radio
git clone https://github.com/imdsafi09/bag2fleet
cd fleet-radio
pip install -e ".[bag]" -e ../bag2fleet

python -m bag2fleet.demo demo/office
bag2fleet demo/office -n 3 --route /ground_truth
cp examples/radio.yaml demo/

fleet-radio links demo/radio.yaml                        # who can talk to whom, and when
fleet-radio bag demo/radio.yaml demo/office_fleet/fleet  # send the messages
```

The new folder `demo/office_fleet/fleet_radio` holds:

| File | Contents |
|---|---|
| `bag/` | the original bag plus what each robot received, such as `/robot2/radio/robot1/scan` |
| `links.csv`, `links.png` | distance, walls and packet loss for every pair, over time |
| `messages.csv` | for every link and topic: sent, arrived, lost, delays and airtime used |

## Use it live in ROS 2

```bash
cd ~/ros2_ws/src && git clone https://github.com/imdsafi09/fleet-radio
cd ~/ros2_ws && rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash

ros2 run fleet_radio relay radio.yaml --ros-args -p use_sim_time:=true
```

Leave out `use_sim_time` if your robots run on normal time.

Then let each robot listen to the radio instead of directly to the others. If robot 2 used to
subscribe to `/robot1/scan`, it should now subscribe to `/robot2/radio/robot1/scan`. Any message
type works. Link quality is published on `/radio/status`, and Ctrl+C prints a summary.

Robot positions can come from files, or live from a topic such as a simulator's true position:

```yaml
robots: [robot1, robot2]
positions: {topic: ground_truth}     # /robot1/ground_truth, /robot2/ground_truth
```

The positions must share one common frame. Each robot's own odometry will not do, because every
robot starts counting from zero.

## Settings

```yaml
positions: office_fleet     # a bag2fleet folder, or a folder of robot1.tum, robot2.tum, ...
share:
  - {topic: scan, reliable: false}
  - {topic: points, reliable: true, keep_last: 50}
radio:
  range_m: 40
  wall_db: 5
  bandwidth_mbps: 2
walls: office.yaml          # a saved ROS map (.yaml and .pgm), or lines in metres
```

[examples/radio.yaml](examples/radio.yaml) explains every line. A misspelt setting gives an
error rather than being ignored.

| Under `share` | Meaning | Default |
|---|---|---|
| `reliable` | resend lost packets and wait for a link; if false, send just once | `true` |
| `keep_last` | newest messages to hold while waiting, 0 for all | 10 |
| `expire_s` | give up on messages older than this, 0 for never | 0 |

| Under `radio` | Meaning | Default |
|---|---|---|
| `range_m` | beyond this, in the open, nothing gets through | 30 |
| `wall_db` | how much one wall weakens the signal | 6 |
| `bandwidth_mbps` | usable speed | 20 |
| `shared_channel` | all robots share that speed, or each has its own | `true` |
| `latency_ms`, `jitter_ms` | extra delay, fixed and random | 2, 0 |
| `fading` | how fast the signal drops with distance: 2 in the open, 3 to 4 indoors | 3 |
| `margin_db` | a link with this much signal to spare loses nothing | 10 |
| `always_lost` | share of packets lost even on a perfect link | 0 |

## How the radio works

- **Signal:** it fades by `10 * fading * log10(distance)` decibels, and by `wall_db` for each
  wall on the straight line between the robots. The weaker it gets, the more packets are lost.
- **Packets:** messages are split into packets of 1400 bytes. A message sent once is lost if any
  packet is lost, so big messages suffer most, as on a real network.
- **Resending costs airtime.** A poor link slows everyone down on a shared channel.
- **Taking turns:** long messages are sent in short bursts, so a small one is not stuck behind a
  huge one.
- **Repeatable:** on a recording, the same settings and seed give exactly the same result.

## Part of a toolkit

Four tools that each work alone, and together let you test multi-robot SLAM with one robot's
recording:

1. [bag2fleet](https://github.com/imdsafi09/bag2fleet) splits the recording into several robots and writes down where they really
   were.
2. **fleet-radio** only lets messages through when the robots are in range, with walls, limited
   bandwidth and lost packets.
3. [fleet-score](https://github.com/imdsafi09/fleet-score) tells you how well your SLAM did: is each robot right, and do their maps agree?
   It reads the `messages.csv` made here.
4. [bag2fault](https://github.com/imdsafi09/bag2fault) damages a recording on purpose, to find out which sensor faults break
   your SLAM.

## Know the limits

- **It is a model, not a prediction.** It shows how your system behaves when links are poor, not
  what the signal will be in a particular building. Measure a few real links and adjust
  `range_m` and `wall_db` if you need to match a place.
- **Walls are flat.** They are taken from a 2D map, so floors and height differences only count
  as distance. Solid blocks drawn as outlines count as two walls.
- **Messages go straight from robot to robot.** They are not passed on through a third robot,
  and the same message to two robots is sent twice.
- **Robots can still cheat.** Anything listening to another robot's topic directly bypasses the
  radio. In ROS 2, only the topics you point at the radio go through it.
- **A recording cannot react.** In bag mode the robots drive as they did, whatever they received.

## How it is tested

The radio is checked against results worked out by hand, and with random traffic where every
message must be accounted for. Finished bags are checked using only the files: nothing may
arrive while the robots are out of range, and everything that arrives must match what was sent.

```bash
pip install -e ".[dev]"
pytest test
```

The live node runs in real ROS 2 Humble and Jazzy on every change: two pretend robots start out of
range and then meet, and their messages must wait, arrive in order and come out unchanged. To run
that check yourself, build and source your workspace, then:

```bash
python3 test/ros/check_live.py
```

## License

MIT
