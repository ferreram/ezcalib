# EZCALIB

Camera(s) calibration toolbox.

Currently implemented distortion models:

* Radial 1 coef. : k1
* Radial 2 coef. : k1, k2
* Radial 3 coef. : k1, k2, k3

* Radial-Tangential 4 coef. : k1, k2, p1, p2
* Radial-Tangential 5 coef. : k1, k2, k3, p1, p2

* Radial-Tangential 8 coef. : k1, k2, k3, k4, k5, k6, p1, p2

* Kannala-Brandt (large FOV) model : k1, k2, k3, k4

Multi-camera calibration (stereo and N-cameras):

* All cameras are registered with respect to cam0
* Each camera must see the target at the same time as cam0 in several images, or as another camera that is linked to cam0 in this way
* The intrinsics, the transformations between the cameras and the poses of the target are optimized together in the end. Set `refine_intrinsics: 0` in the config file to keep the intrinsics and the distortion of each camera alone: only the transformations and the poses are then optimized, and the uncertainty of the transformations is not given. The cameras whose images do not match, e.g. because they are not synchronized, keep their own calibration and get a warning
* A camera that can not be calibrated, or registered with respect to cam0, is left out with a warning: the results of the other ones are still written

---

## License

EZCalib is released under [GPLv3 license](LICENSE).

---

## Usage

``` bash
$ ./path/to/ezcalib/build/ezcalib config_file_path.yaml  (optionnal: out_calib_file_path.yaml)
```

With `--report out_report_path.json`, the detected corners and their reprojections are also written, for the GUI to display them.

We provide different config files as examples:
- calib_aprilgrid_mono_config.yaml
- calib_chessboard_mono_config.yaml
- calib_chessboard_stereo_config.yaml
- ...

With an AprilGrid, the corner refinement window is adapted to the size of each tag in the images. Its size can be tuned with `subpix_window_ratio` (default: 0.6) in the config file. Set `adaptive_subpix_window: 0` to use a fixed 11x11 px window instead, which shifts the corners of the tags that are smaller than about 40 px.

The initial focal is estimated from the views of the target. `prior_fov` is only used when this fails, so a rough value is enough. Tilt the target in some of the views: the focal can not be estimated if it always faces the camera.

The images blurred by a motion can degrade the calibration a lot, even if the target is detected and the errors stay below 1 px. Set `max_blur: 3.5` in the config file to leave them out. The blur is measured on the edges of the target, as the length in pixels of the motion that gives it, compared to the sharpest images of the same camera: the log lists it for each image. At least 5 images per camera are kept, with a warning if they are too blurry. By default, all the images are used.
- Do not use a much lower value: below about 3 px, losing views is usually worse than the blur
- The images that are out of focus are also rejected, although they degrade the calibration less

For multi-camera setups, we exepect as input one folder per camera with the same image names for images taken simultaneously. 
For instance, for a stereo setup you must provide:

- left_cam:
  - image000.png
  - image001.png
  - image002.png
  - ...
  - imageXXX.png

- right_cam:
  - image000.png
  - image001.png
  - image002.png
  - ...
  - imageXXX.png

Where each pair of imageXXX.png from the different folders will be considered as a stereo pair (i.e. images taken simultaneously).

The log, the output file and the GUI give the error of these image pairs, when the target is placed in each camera from the image of another one (cam0 whenever possible). Unlike the errors of each camera, it is high if the images are not synchronized. Check that it is well below 1 px, and read the warnings at the end of the log.

With a chessboard, use an even number of squares in one direction and an odd one in the other (e.g. 7 x 12). Otherwise, it looks the same upside down and its orientation can differ between the cameras.

The exit code of the program is 0 if everything was estimated, 2 if the results were written but without some of the cameras or transformations, and another value if nothing was written.

### Images from ROS bags

These scripts can also be run [from the GUI](#gui).

Two scripts extract the images of ROS bags into one folder per camera, named so that EZCalib matches the images taken simultaneously: [extract_ros1_bag.py](scripts/extract_ros1_bag.py) for ROS1 (`.bag`) and [extract_ros2_bag.py](scripts/extract_ros2_bag.py) for ROS2 (sqlite3 or mcap). ROS does not need to be installed, only [uv](https://docs.astral.sh/uv/getting-started/installation/), which installs the Python dependencies of the scripts at the first run:

``` bash
$ uv run scripts/extract_ros1_bag.py recording.bag  # lists the image topics
$ uv run scripts/extract_ros1_bag.py recording.bag --topics /left/image_raw /right/image_raw --output images --rate 2
```

Both scripts have the same options. The images of the first topic are written in `images/cam0`, the ones of the second topic in `images/cam1`, and so on. The lines to copy into the config file are printed at the end.

- `--rate 2` keeps about 2 images per second and per camera, preferably the ones that all the cameras have. Without it, all the images are extracted
- `--sync-tolerance` is the maximum time between the images considered as simultaneous, 1 ms by default. The images are matched with the timestamps of their headers, so the frames dropped by a camera do not shift the other ones: the images without counterpart are still written, under a name of their own
- `--overwrite` deletes the images of a previous extraction from the output folder first
- `--bag-time` uses the time at which the messages were recorded instead. It is less accurate, and only meant for headers without valid timestamps

The script prints the time offset between the images of cam0 and the ones of each other camera. If it is above the tolerance, the cameras are probably not synchronized: increasing the tolerance gives a wrong transformation between them, unless the target was still.

`sensor_msgs/Image` (gray, color, Bayer and YUV 4:2:2) and `sensor_msgs/CompressedImage` topics are supported. 16-bit images are stretched to 8 bits.

### GUI

``` bash
$ ./path/to/ezcalib/build/ezcalib_gui  (optionnal: config_file_path.yaml or report_path.json)
```

The GUI edits the config, runs the calibration and displays its results:
- detected corners and reprojections on each image
- undistorted images, which can be exported
- coverage of the field of view
- reprojection errors over the image, along x and y, and for each view
- calibration parameters and their uncertainties

Its `Images from ROS bags...` button runs the [scripts above](#images-from-ros-bags): choose the bags, check the topic of each camera, extract the images, and use them for the calibration. [uv](https://docs.astral.sh/uv/getting-started/installation/) must be installed.

It does not calibrate by itself: it runs the `ezcalib` executable located in the same folder, so the results are the same as from the command line. For an output file `cam_calib.yaml`, the GUI also writes the config that was used to `cam_calib_config.yaml` and the detailed results to `cam_calib_report.json`. The exact command is shown at the top of the log.

![GUI](doc/gui.png)

---

## Dependencies


* OpenCV 3 or 4
* Ceres (v2.1 or higher) : https://github.com/ceres-solver/ceres-solver
* Sophus : https://github.com/strasdat/Sophus
* PoseLib (v3, not released yet: `build.sh` uses commit [6a636b1](https://github.com/PoseLib/PoseLib/commit/6a636b1d84273d5e3ba97676463476569611572a)) : https://github.com/PoseLib/PoseLib
* Qt 5 or 6 (optional, for the GUI) : `sudo apt install qt6-base-dev` or `qtbase5-dev`. Without it, or with `cmake .. -DEZCALIB_BUILD_GUI=OFF`, only the command line program is built.

---

## Install

For convenience, we provide a script to build the application:

``` bash
$ chmod +x build.sh
$ ./build.sh
```

If you wish to use your own version of Opencv, Ceres, Sophus and PoseLib, you can skip this step and build manually:

``` bash
$ mkdir build
$ cd build
$ cmake ..
$ make -j$(nproc)
```

To check the build, run `ctest --output-on-failure` from the build folder. It calibrates synthetic images with a known ground truth.

### Docker

The [Dockerfile](Dockerfile) builds an image with the command line program, the GUI and all their dependencies:

``` bash
$ docker build -t ezcalib .
```

Then, from the folder that contains your images and your config file:

``` bash
$ docker run --rm --init --user $(id -u):$(id -g) -v "$PWD:$PWD" -w "$PWD" ezcalib config_file_path.yaml out_calib_file_path.yaml
```

Only the current folder is visible from the container, under the same path: the absolute paths of the config file stay valid as long as they are inside this folder. If the images are elsewhere, add their folder with `-v /path/to/images:/path/to/images:ro`.

The image also contains the scripts for the ROS bags:

``` bash
$ docker run --rm --init --user $(id -u):$(id -g) -v "$PWD:$PWD" -w "$PWD" --entrypoint uv ezcalib \
    run --script /usr/local/share/ezcalib/scripts/extract_ros1_bag.py recording.bag
```

To run the GUI, on Linux with an X server:

``` bash
$ docker run --rm --init --user $(id -u):$(id -g) -v "$PWD:$PWD" -w "$PWD" \
    -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix --entrypoint ezcalib_gui ezcalib
```

If the connection to the display is refused, run `xhost +local:` first. The display options are also required by the command line program with `debug: 1`, which shows the detections in a window.

---

## To come

* More images input (videos, ...)
* Better multi-camera calibration
