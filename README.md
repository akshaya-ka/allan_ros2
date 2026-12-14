# Allan ROS2 

ROS2 package for analysing noise parameters in IMU's using allan deviation. Designed for use with Kalibr and PX4. 

Note : This package is under development. If you find any bugs or errors create an issue, or even better a PR fixing it.


# Features 
1. Outputs noise parameters file for use with [Kalibr](https://github.com/ethz-asl/kalibr), Follows the [Kalibr IMU Noise Model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model).
2. Supports ```sensor_msgs/Imu```, ```px4_msgs/SensorCombined```, ```px4_msgs/VehicleImuStatus``` to read PX4-ROS2 bags, No conversion required.

# Usage 

This package has been tested with ROS2 Foxy and Humble

For ROS2 Jazzy switch to this [branch](https://github.com/CruxDevStuff/allan_ros2/tree/jazzy?tab=readme-ov-file)

## Build
```bash 
   # create a new ros2 workspace 
   mkdir ~/allan_ws && cd ~/allan_ws
   mkdir src && cd src
   
   # clone 'px4_msgs' 
   git clone https://github.com/PX4/px4_msgs.git
   
   # clone the package
   git clone https://github.com/CruxDevStuff/allan_ros2
   
   cd ~/allan_ws
   
   # install dependencies
   rosdep install --from-paths src -y --ignore-src
   
   # build the workspace
   colcon build 
```
## Configure
Populate the parameters in ```~/allan_ws/src/allan_ros2/config/config.yaml``` with the appropriate values for you bag. [example configuration files](https://github.com/CruxDevStuff/allan_ros2_dev/tree/main/config)
```yaml
allan_node:
  ros__parameters:
     topic: # /your/topic 
     bag_path: # path/to/bag_folder (sqlite3 or mcap), or a single .db3 / .mcap file
     msg_type: # use 'ros' / 'px4_sensorcombined' / 'px4_vehicleimustatus' 
     publish_rate: # imu publish rate (hz) 
     sample_rate: # keep equal to publish_rate; if lower, every publish_rate/sample_rate messages are averaged into one sample
     tau_min: # shortest averaging time in seconds, e.g. 0.01 (write with a decimal point)
     tau_max: # longest averaging time in seconds, e.g. 2000.0; keep below 1/10 of the bag length
     taus_per_decade: # number of log-spaced averaging times per factor of 10, e.g. 20
```
The averaging times are log-spaced block sizes between `tau_min` and `tau_max`. Each tau is the block size divided by the sample rate measured from the bag (logged as `Measured sample rate`), so dropped messages do not skew tau. The node warns if the measured rate differs from `publish_rate / sample_rate` settings by more than 1%. Defaults if not set: `tau_min` 0.1, `tau_max` 100.0, `taus_per_decade` 20.
A `sample_rate` below `publish_rate` averages groups of messages rather than dropping them: dropping would leave the white noise of the dropped messages unaveraged and raise the noise density by sqrt(`publish_rate`/`sample_rate`) (see the sampling note in the Kalibr [IMU Noise Model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model)). Averaging only removes the averaging times shorter than one group. The computation takes seconds even at full rate, so keeping `sample_rate` equal to `publish_rate` is simplest.
Note : Requires rebuilding after configuration ```colcon build --packages-select allan_ros2```. This will be fixed in a future release.
## Run 
Launch the node 
```bash
   # requires building after changing config
   colcon build --packages-select allan_ros2
   
   # source the workspace 
   source ~/allan_ws/install/setup.bash
   
   # launch the node 
   ros2 launch allan_ros2 allan_node.py
```
## Output 
The node outputs ```deviation.csv``` and contains the computed raw deviation values for all 6 axis. The last column is the number of independent blocks averaged for that row; rows built from few blocks are noisy. 
It also writes ```deviation_info.yaml``` with the topic and the IMU rate measured from the bag, which ```analysis.py``` copies into ```imu.yaml```. The node exits when it is done (exit code 0, or 1 if nothing was computed).

### Launch output
```
[allan_node-1] [INFO] [1673168790.110605813] [allan_node]: IMU Topic set to : # topic in config.yaml
[allan_node-1] [INFO] [1673168790.110669795] [allan_node]: Sample rate set to : # sample rate in config.yaml
[allan_node-1] [INFO] [1673168790.111149862] [rosbag2_storage]: Opened database # path set in config.yaml
[allan_node-1] [INFO] [1673168793.933100186] [allan_node]: Bag length (Seconds): # detected bag length 
[allan_node-1] [INFO] [1673168793.933151985] [allan_node]: Sampling data from bag...
[allan_node-1] [INFO] [1673168799.354297658] [allan_node]: Total samples : # samples taken from bag 
[allan_node-1] [INFO] [1673168799.354340691] [allan_node]: Computing variance and deviation
[allan_node-1] [INFO] [1673168804.424160542] [allan_node]: DONE, deviation output logged to 'deviation.csv'
```

### Example ```deviation.csv```

No header row. Columns: tau (s), Allan deviation of accel x/y/z (m/s^2), of gyro x/y/z (deg/s), number of blocks.
```
0.01000000000000000194,0.02499462,0.0250205,0.02499571,0.1082045,0.1082561,0.1081746,1100000
0.1125000000000000167,0.007430423,0.007452334,0.007456939,0.03219439,0.03232134,0.03227258,97777
11.22000000000000242,0.0007820957,0.0007690848,0.0007585547,0.003262177,0.00325173,0.003223211,980
1000.000000000000114,0.001537004,0.001841916,0.0007159974,0.002707406,0.002521043,0.004045054,11
```
### Noise parameters
To obtain the noise paramaters run ```analysis.py``` with deviation data. 
```analysis.py``` outputs ```imu.yaml``` and deviation plots. ```imu.yaml``` contains the ```random_walk``` and ```noise_density``` values for the IMU and follows the kalibr [IMU Noise Model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model) 
```bash
python3 src/allan_ros2/scripts/analysis.py --data deviation.csv
```
Each term is fitted only where the curve has that term's slope: white noise (slope -1/2, read at 1 s), random walk (slope +1/2, read at 3 s), bias instability (lowest point). When the curve never shows a term's slope, the term is printed and written to ```imu.yaml``` as an approximate upper limit instead of a fit; every value is labelled `measured` or `upper limit`. Options: `--wn-range TAU_MIN TAU_MAX` / `--rw-range TAU_MIN TAU_MAX` to fit on a fixed tau range, `--show` to display the plots (they are always saved).
The values describe the IMU at rest at constant temperature, so they are optimistic: the [Kalibr wiki](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model) suggests inflating them before calibration, by 10x or more for low-cost MEMS IMUs. The random walk is read from the longest averaging times, which rest on few blocks; record 15-24 hours (at least 3) so that its +1/2 slope is visible and it is `measured` rather than an `upper limit`.
`rostopic` and `update_rate` in ```imu.yaml``` come from `--config` when given (this package's `config.yaml`, or a yaml with `imu_topic` and `imu_rate`), otherwise from the ```deviation_info.yaml``` next to the data file. Without either they are placeholders marked `#Make sure this is correct`.
### Example ```imu.yaml```
```yaml
#Accelerometers
accelerometer_noise_density: 1.86e-03   # noise density (continuous-time)
accelerometer_random_walk:   4.33e-04   # bias random walk

#Gyroscopes
gyroscope_noise_density:     1.87e-04   # noise density (continuous-time)
gyroscope_random_walk:       2.66e-05   # bias random walk

rostopic: '/your/imu/topic'
update_rate: 193.0012                   # measured by allan_node
```
### Plots
<img src="assets/gyro.png"/>
<img src="assets/acceleration.png"/>

# Acknowledgements 
Thanks to [Russell Buchanan](https://raabuchanan.com/). Computation code adapted from [allan_variance_ros](https://github.com/ori-drs/allan_variance_ros)
