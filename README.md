# LiDAR_Utils_Lib

## Introduction
This library provides common functions for LiDAR point cloud processing.

## Content
- [Common](#common)
    - [Merge](#merge)
- [EOP](#eop)
    - [EOP Calibration Dynamic](#eop-calibration-dynamic)
    - [EOP Calibration Static](#eop-calibration-static)
    - [Transform EOP](#transform-eop)
    - [Get Raw Extrinsics From FLU](#get-raw-extrinsics-from-flu)
    - [Print EOP](#print-eop)
    - [Get Extrinsics](#get-extrinsics)
- [Filter](#filter)
    - [Crop](#crop)
    - [Denoise](#denoise)
    - [Extract Ground](#extract-ground)
    - [Remove Artifact](#remove-artifact)
    - [Downsample](#downsample)
    - [Remove NaN](#remove-nan)
- [IO](#io)
    - [Read Content](#read-content)
    - [Read File](#read-file)
    - [Save File](#save-file)
- [Registration](#registration)
    - [GICP](#gicp)
    - [NDT](#ndt)
- [Transform](#transform)
    - [Direct Georeference](#direct-georeference)
    - [Motion Compensate](#motion-compensate)
    - [Motion Compensate And DG](#motion-compensate-and-dg)
    - [WGS84 To ENU](#wgs84-to-enu)

## Functions
- ### Common
    - #### [Merge](#merge)
        - Intro: Merge two point clouds with voxelization.
        - Usage: 
            - `void mergeCloud(CloudType::Ptr &base_cloud, const CloudType::ConstPtr &other_cloud, float voxelSize)`
- ### EOP
    - #### [EOP Calibration Dynamic](#eop-calibration-dynamic)
        - Intro: Dynamic EOP calibration of GNSS and LiDAR.
        - Usage: 
            - `Eigen::Matrix4d eopCalibDynamic(const std::vector<Eigen::Matrix4d> &gps_relative_motions, const std::vector<Eigen::Matrix4d> &lidar_relative_motions)`
    - #### [EOP Calibration Static](#eop-calibration-static)
        - Intro: Static EOP calibration of GNSS and LiDAR.
        - Usage: 
            - `Eigen::Matrix4d eopCalibStatic(const std::vector<Eigen::Matrix4d> &absolute_extrinsics)`
    - #### [Transform EOP](#transform-eop)
        - Intro: Transform an EOP calibration matrix by an external offset (Leverarm in meters, Boresight in degrees). Useful for shifting the base frame (e.g., GNSS -> LiDAR to VehicleCenter -> LiDAR).
        - Usage:
            - `Eigen::Matrix4d transformEOP(const Eigen::Matrix4d &eop, const Eigen::Vector3d &out_la, const Eigen::Vector3d &out_bs)`
    - #### [Get Raw Extrinsics From FLU](#get-raw-extrinsics-from-flu)
        - Intro: Converts a fully transformed FLU Extrinsics matrix back into the raw `params.yaml` format using sensor-specific coordinate mappings (e.g. Ouster BRU, Velodyne RFU).
        - Usage:
            - `Eigen::Matrix4d getRawExtrinsicsFromFLU(SensorType type, const Eigen::Matrix4d &flu_ext)`
    - #### [Print EOP](#print-eop)
        - Intro: Print the EOP parameters (Leverarm, Boresight, Quaternion, Rotation Matrix) cleanly to the console.
        - Usage:
            - `void printEOP(const Eigen::Matrix4d &eop, const std::string &sensor_name, DCMOrder order = DCMOrder::ZYX)`
    - #### [Get Extrinsics](#get-extrinsics)
        - Intro: Get the transformation matrix between two sensors.
        - Usage: 
            - `Eigen::Matrix4d getExtrinsics(SensorType type, const Eigen::Vector3d &trans, const Eigen::Vector3d &rot)`
        - Parameter:
            - `type`: The type of the sensor.
            - `trans`: The translation between the two sensors.
            - `rot`: The rotation between the two sensors.
- ### Filter
    - #### [Crop](#crop)
        - Intro: Cuboid geometric cropping.
        - Usage: 
            - `void cropCloud(CloudType::Ptr &cloud, const Eigen::Vector3f &minBound, const Eigen::Vector3f &maxBound)`
            - `void cropCloud(CloudType::Ptr &cloud, std::vector<double> &timestamps, const Eigen::Vector3f &minBound, const Eigen::Vector3f &maxBound)`
    - #### [Denoise](#denoise)
        - Intro: Guided Filter for denoising.
        - Usage: 
            - `void denoiseCloud(CloudType::Ptr &cloud, float radius, float epsilon)`
    - #### [Extract Ground](#extract-ground)
        - Intro: Extracts ground and non-ground points using RANSAC plane fitting.
        - Usage: 
            - `void extractGround(const CloudType::Ptr &cloudIn, CloudType::Ptr &groundCloud, CloudType::Ptr &nonGroundCloud, double distanceThreshold = 0.2, int maxIterations = 100)`
    - #### [Remove Artifact](#remove-artifact)
        - Intro: Removes ghost artifacts.
        - Usage: 
            - `void removeArtifactCloud(CloudType::Ptr &cloud)`
            - `void removeArtifactCloud(CloudType::Ptr &cloud, std::vector<double> &timestamps)`
    - #### [Downsample](#downsample)
        - Intro: Downsample the point cloud with voxel size.
        - Usage:
            - `void downsampleCloud(CloudType::Ptr &cloud, float voxelSize)`
            - `void downsampleCloud(CloudType::Ptr &cloud, std::vector<double> &timestamps, float voxelSize)`
    - #### [Remove NaN](#remove-nan)
        - Intro: Remove NaN points from the point cloud.
        - Usage: 
            - `void removeNaNCloud(CloudType::Ptr &cloud)`
            - `void removeNaNCloud(CloudType::Ptr &cloud, std::vector<double> &timestamps)`
- ### IO
    - #### [Read Content](#read-content)
        - Intro: Read the content of the directory.
        - Usage: 
            - `void readContent(const std::string &path, std::vector<LidarContent> &file_list)`
    - #### [Read File](#read-file)
        - Intro: Read the point cloud from a file.
        - Usage:
            - `void readFile(CloudType::Ptr &cloud, std::string &filepath, FileFormat format)`
            - `void readFile(CloudType::Ptr &cloud, std::vector<double> &timestamps, std::string &filepath, FileFormat format)`
    - #### [Save File](#save-file)
        - Intro: Save the point cloud to a file.
        - Usage:
            - `void saveFile(CloudType::Ptr &cloud, std::string &filepath, FileFormat format)`
- ### Registration
    - #### [GICP](#gicp)
        - Intro: Generalized Iterative Closest Point (GICP) based point cloud registration.
        - Usage:
            - `double GICP(CloudType::Ptr &cloud, CloudType::Ptr &map, Eigen::Matrix4d &in_transform, Eigen::Matrix4d &out_transform, const RegistrationConfig &config = RegistrationConfig())`
    - #### [NDT](#ndt)
        - Intro: Normal Distributions Transform (NDT) based point cloud registration.
        - Usage:
            - `double NDT(CloudType::Ptr &cloud, CloudType::Ptr &map, Eigen::Matrix4d &in_transform, Eigen::Matrix4d &out_transform, const RegistrationConfig &config = RegistrationConfig())`
- ### Transform
    - #### [Direct Georeference](#direct-georeference)
        - Intro: Direct Georeference of the point cloud.
        - Usage:
            - `void directGeoreference(CloudType::Ptr &inCloud, CloudType::Ptr &outCloud, Eigen::Matrix4d &trans)`
    - #### [Motion Compensate](#motion-compensate)
        - Intro: Deskews a scan into the scan-start frame using IMU gyro rotation and a selectable translation source (`GNSS_TRANS`, `ODOM_TRANS`, or `IMU_ACC_TRANS`).
        - Usage:
            - `void motionCompensate(CloudType::Ptr &cloud, const std::vector<double> &timestamps, const std::vector<ImuSample> &imu, MotionMethod method, const std::vector<GnssSample> &gnss = {}, const std::vector<OdomSample> &odom = {}, const Eigen::Matrix3d &R_vehicle_from_world = Eigen::Matrix3d::Identity(), const Eigen::Vector3d &v0_vehicle = Eigen::Vector3d::Zero())`
    - #### [Motion Compensate And DG](#motion-compensate-and-dg)
        - Intro: Motion compensation and direct georeferencing of the point cloud (supports both pose-interpolation and pluggable IMU + GNSS/odometer/accel modes).
        - Usage:
            - `void motionCompensateAndDG(CloudType::Ptr &cloud, const std::vector<double> &timestamps, const Eigen::VectorXd &posCurr, const Eigen::VectorXd &posNext, bool motionEnable)`
            - `void motionCompensateAndDG(CloudType::Ptr &cloud, const std::vector<double> &timestamps, const std::vector<ImuSample> &imu, MotionMethod method, const Eigen::Matrix4d &T_vehicle_to_world, const std::vector<GnssSample> &gnss = {}, const std::vector<OdomSample> &odom = {}, const Eigen::Vector3d &v0_vehicle = Eigen::Vector3d::Zero(), bool motionEnable = true)`
    - #### [WGS84 To ENU](#wgs84-to-enu)
        - Intro: Converts a WGS84 geodetic coordinate (lat/lon in degrees, height in meters) to local ENU meters relative to a reference origin.
        - Usage:
            - `Eigen::Vector3d wgs84ToEnu(double lat_deg, double lon_deg, double h, double lat0_deg, double lon0_deg, double h0)`

## Reference
1. PCL documentation: https://pointclouds.org/documentation/
2. PDAL documentation: https://pdal.io/en/latest/download.html
3. OMP documentation: https://www.openmp.org/documentation/
4. Point Cloud Denoise: https://github.com/aipiano/guided-filter-point-cloud-denoise.git
5. Small GICP lib: https://github.com/koide3/small_gicp.git
