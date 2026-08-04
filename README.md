# GUIDE: A Ground Robot Localization Dataset with <u>G</u>round-Truth <u>U</u>ncertainty <u>I</u>n <u>D</u>egraded <u>E</u>nvironment

## INTRODUCTION

### Abstract:

Robust and accurate simultaneous localization and mapping (SLAM) in real-world environments remains a challenging problem, particularly under sensor degradation conditions. Existing public datasets provide limited coverage of degradation scenarios and often lack the sensor diversity required for evaluating modern multi-modal fusion localization systems. Moreover, although high-precision reference trajectories are commonly provided, the uncertainty associated with ground-truth is typically ignored during accuracy evaluation. In this paper, we present a novel robot dataset. This dataset is collected under various degradation scenarios and integrates diverse multi-modal sensors, including RGB stereo cameras with different baselines, heterogeneous LiDARs, consumer- and navigation-grade inertial measurement units, and global navigation satellite system receivers, all of which are hardware-synchronized and well calibrated. Furthermore, we provide ground-truth poses with uncertainty and propose an uncertainty-aware accuracy evaluation metric. By disentangling ground‑truth uncertainty from algorithmic localization error, the metric offers a more principled and rigorous assessment of the algorithm’s intrinsic accuracy. Overall, 22 sequences are generated, spanning a total trajectory length of about 15.3 kilometers. We evaluate several state-of-the-art SLAM systems on the proposed dataset using both conventional and uncertainty-aware metrics, demonstrating its usability and unique capacity for benchmarking SLAM systems in degraded environments.

### Main Contributions:

- We present GUIDE, a novel multi-sensor dataset with <u>G</u>round-truth <u>U</u>ncertainty for robot localization <u>I</u>n <u>D</u>egraded <u>E</u>nvironments. Its data collection scenarios are systematically designed according to various sensor degradation combinations, covering a wide range of challenging conditions for visual, LiDAR, and GNSS.
- We provide data from a diverse set of sensors, uniquely including raw GNSS observations from base and rover stations as well as dual‑modal LiDAR data, facilitating research on fusion‑based localization methods in degraded scenarios, such as large‑scale and unstructured scenarios.
- We provide ground‑truth poses with associated uncertainty and propose an uncertainty‑aware evaluation metric that explicitly disentangles ground‑truth uncertainty from the localization algorithm’s own error, enabling a more faithful assessment of its intrinsic accuracy.
- Several state-of-the-art SLAM systems are benchmarked on the proposed dataset, highlighting the challenges posed by environments with sensor degradation.

## SENSOR SETUP

### Acquisition Platform:

The acquisition platform is equipped with a diverse suite of sensors, including monocular and stereo vision systems, consumer-grade and navigation-grade IMUs. Notably, it is equipped with both mechanical and solid-state 3D LiDARs to provide dual-modal LiDAR data, as well as a high-precision GNSS/INS system to provide raw GNSS observations.



Figure 1. **Acquisition platform and time synchronization.** (a) illustrates the design of the data acquisition platform, as well as the layout and coordinate system of all sensors. (b) illustrates the time synchronization system and data flow.

### Sensor Specifications:

| Sensors/Devices          | Model               | Specification                                                | ROS Message Type               |
| ------------------------ | ------------------- | ------------------------------------------------------------ | ------------------------------ |
| Stereo Camera (L)$^{1}$  | Basler acA1920-40gc | B$^{3}$=30cm, 1920$\times$1200, 1/1.2$^{\prime\prime}$, $84.0^{\circ}\times65.5^{\circ}$, 20Hz | sensor\_msgs/CompressedImage   |
| Stereo Camera (S)$^{2}$  | Bumblebee@2-08S2    | B=12cm, 1024$\times$768, 1/3$^{\prime\prime}$, $97.0^{\circ}\times66^{\circ}$, 20Hz | sensor\_msgs/CompressedImage   |
| Spinning LiDAR           | Velodyne VLP-32C    | 32C, $360^{\circ}\times 40^{\circ}$, $\pm2cm@200m$, 10Hz     | sensor\_msgs/PonitCloud2       |
| Solid-state LiDAR        | Livox HAP (TX)      | $120^{\circ}\times 25^{\circ}$, $\pm2cm@150m$, 10Hz          | livox\_ros\_driver2/CustomMsg  |
| GNSS (Base station)      | NovAtel PwrPak7     | RTK $1cm+1ppm$, no IMU                                       | novatel\_oem7\_msgs/Oem7RawMsg |
| GNSS/INS (Rover station) | NovAtel PwrPak7D-E2 | Dual antenna GNSS, PPS output, RTK $1cm+1ppm$                | novatel\_oem7\_msgs/Oem7RawMsg |
| Navigation IMU           | Epson G370          | 6-axis, 200Hz, NovAtel built-in                              | sensor\_msgs/Imu               |
| Consumer IMU             | BMI088              | 6-axis, 200Hz, Livox HAP built-in                            | sensor\_msgs/Imu               |
| Industrial PC            | Advantech MIC-770   | Intel i7-9700E, 32GB DDR4, 1TB SSD                           | -                              |
| Robot Chassis            | AgileX Scout 2.0    | 4WD, $930\times699\times349mm$, 67kg, 1.5m/s, $<30^{\circ}$  | -                              |

$^{1}$L: Long baseline. $^{2}$S: Short baseline. $^{3}$B: Baseline

We have released two sequences, Building02_part.bag and MeadWood02_part.bag[(baidu)](https://pan.baidu.com/s/1hkpzzfjHsreBUiq2YtIHxQ?pwd=v68y), and all sequences will be released after the paper is accepted.

## DATA SEQUENCES

An overview of GUIDE:

| Sequences/State |         Feature       | Duration/s | Distance/m | Size  |          Degradation          |
| --------------- | :-------------------: | :--------: | :--------: | :---: | :---------------------------: |
| **Building02**  |  building,vegetation  |   286.30   |   370.65   | 19.8  |         Non-Degraded          |
| **Building03**  |    building, dark     |   265.40   |   358.26   | 16.8  |           Low-Light           |
| **Building05**  |       building        |   216.32   |   257.74   | 14.3  |      Signal Obstruction       |
| **Building07**  |    building, dark     |   223.60   |   301.92   | 16.2  | Low-Light, Signal Obstruction |
| **Street01**    | road, car, vegetation |   447.39   |   481.26   | 29.7  |         Non-Degraded          |
| **Street04**    | road, car, vegetation |   173.84   |   206.58   | 11.7  |         Non-Degraded          |
| **Meadow01**    | meadows, tree, sun    |   374.84   |   564.51   | 54.1  | Low Texture, Similar Texture  |
| **Meadow02**    | meadows, tree, sun    |   399.04   |   363.93   | 35.3  | Low Texture, Similar Texture  |
| **MeadWood01**  | meadows, woods, backlighting, person |   581.31   | 608.74 | 47.4  | Similar Texture, Illumination Change, Dynamic |
| **MeadWood02**  |  meadows, woods, sun  |   660.30   |   705.68   | 53.4  | Similar Texture, Illumination Change       |
| **MeadWood03**  | meadows, woods, backlighting, dusk |   501.05   | 447.94 | 35.5  | Similar Texture, Illumination Change, Open Space |
| **MeadWood04**  |  meadows, woods, dark              |   416.43   | 454.28 | 25.1  | Low Texture, Low-Light, Open Space |
| **MeadWood05**  | meadows, woods, dark  |   673.64   |   662.93   | 32.6  |  Low-Light, Open Space        |
| **Park01**      | park, bush, snow, person, cloudy, long |  2633.97   |  3404.65   | 164.0 | Weak Geometric, Signal Obstruction, Dynamic |
| **Park02**      | park, bush, snow, person, cloudy | 367.15 | 440.55 | 25.7 | Illumination Change, Similar Texture, Dynamic, weak Geometric |
| **Park03**      | park, bush, snow, person, cloudy | 812.21 | 1033.05 | 53.0  | Similar Texture, Dynamic, weak Geometric  |
| **Park04**      | park, bush, snow, dusk, person         |   846.74   | 1063.64 | 53.7  | Similar Texture, Low-Light, Weak Geometric, Dynamic |
| **Park05**      | park, bush, snow                       | 888.58 | 1060.54 | 64.8 | Similar Texture, Weak Texture |
| **Park06**      | park, bush, snow, road                 | 986.84 | 1312.71 | 70.5 | Similar Texture, Structure-Unstructure switch |
| **Park07**      | park, bush, snow                       | 1331.90 | 1679.08 | 96.6 | Similar Texture, Weak Geometric |
| **Park08**      | park, bush, snow, long | 1577.52 | 2081.36 | 104.9 | Illumination Change, Weak Geometric, Signal Obstruction |
| **Wasteland01** |    wasteland, snow    |   823.00   |  1015.40   | 49.7  | Low Texture, Open Space, Weak Geometric       |


## ACCURACY EVALUATION METRICS

We have released U-ATE and U-RPE evaluation code, you can use this code to evaluate:

- U-ATE

```bash
python evcste/main_evcs_uate.py tum <GT_file> <est_file> -a -p
```

- U-RPE

```bash
python evcste/main_evcs_urpe.py tum <GT_file> <est_file> -a -u m
```

