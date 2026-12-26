# Rosbag Extract Audio Video

Extracts audio and video from ROS bag files, including recordings where the camera images and the audio are stored in separate bags. Based on jsk_rosbag_tools.

**Tool** · 2023 · Python · ROS · BSD-3-Clause

## Overview

ROS records sensor data, such as camera images and microphone audio, into bag files. This package turns those recordings into ordinary media files: a video with sound, or audio on its own. It also includes the other bag utilities from jsk_rosbag_tools [1]: converting a video back into a bag, compressing image topics, merging bags, and turning `/tf_static` into `/tf`.

## Changes from jsk_rosbag_tools

- **Separate image and audio bags:** `bag_to_video.py` takes one or more image bags (`--image-bagfiles`) and an optional audio bag (`--audio-bagfile`), and joins the image bags into a single video.
- **Video without audio:** if no audio bag is given, only the video is extracted.
- **Time window:** `--start` and `--end` limit both scripts to part of a recording.
- **All audio topics:** if `--audio-topic` is not given, `bag_to_audio.py` extracts every audio topic in the bag.
- **Output folder:** when the output path is a folder, audio and video are saved there as separate files.
- **VS Code launch configurations** for both scripts, in `.vscode/launch.json`.

## Getting started

### Requirements

- ROS 1 (catkin) with Python 3
- The ROS packages `audio_common_msgs` and `cv_bridge`, and FFmpeg
- `moviepy` (see `requirements.in`)

### Install

Clone the package into a catkin workspace and build it:

```bash
cd ~/catkin_ws/src
git clone https://github.com/ghadj/rosbag-extract-audio-video.git
cd ~/catkin_ws
catkin build rosbag-extract-audio-video
source devel/setup.bash
```

### Extract a video

```bash
python3 scripts/bag_to_video.py \
  --image-bagfiles camera_1.bag camera_2.bag \
  --image-topic /camera/image_raw/compressed \
  --audio-bagfile audio.bag --audio-topic /audio \
  --samplerate 16000 --channels 1 \
  --out output/
```

### Extract audio

```bash
python3 scripts/bag_to_audio.py recording.bag --samplerate 16000 --channels 1 --out output/
```

### Common options

| Option | Meaning |
|---|---|
| `--start`, `--end` | Extract only messages between these ROS timestamps, in seconds |
| `--samplerate`, `--channels` | Audio format, if the bag has no audio info topic |
| `--out` | Output file, or a folder to save separate files in |

Run any script with `-h` for all options. The other tools (`video_to_bag.py`, `compress_imgs.py`, `merge.py`, `tf_static_to_tf.py`) work as described in the [jsk_rosbag_tools documentation](https://github.com/jsk-ros-pkg/jsk_common/tree/master/jsk_rosbag_tools).

## Repository structure

```
scripts/                     command-line tools
  bag_to_video.py, bag_to_audio.py
  video_to_bag.py, compress_imgs.py, merge.py, tf_static_to_tf.py
python/jsk_rosbag_tools/     the library behind the scripts
.vscode/launch.json          debug configurations
package.xml, CMakeLists.txt  catkin package files
```

## Context

Developed in 2023 as a tool for the author's MSc thesis.

## References

1. I. Yanokura. jsk_rosbag_tools. *jsk-ros-pkg/jsk_common*, GitHub. [github.com/jsk-ros-pkg/jsk_common](https://github.com/jsk-ros-pkg/jsk_common/tree/master/jsk_rosbag_tools)

## License

[BSD-3-Clause](LICENSE) © 2023 Georgios Hadjiantonis, for the changes listed above. Based on jsk_rosbag_tools, declared under the BSD license in its `package.xml`.
