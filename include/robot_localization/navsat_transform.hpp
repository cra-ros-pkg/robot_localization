/*
 * Copyright (c) 2014, 2015, 2016 Charles River Analytics, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above
 * copyright notice, this list of conditions and the following
 * disclaimer in the documentation and/or other materials provided
 * with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 * contributors may be used to endorse or promote products derived
 * from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
#ifndef ROBOT_LOCALIZATION__NAVSAT_TRANSFORM_HPP_
#define ROBOT_LOCALIZATION__NAVSAT_TRANSFORM_HPP_

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "Eigen/Dense"
#include "GeographicLib/Geocentric.hpp"
#include "GeographicLib/LocalCartesian.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/timer.hpp"
#include "robot_localization/srv/from_ll.hpp"
#include "robot_localization/srv/from_ll_array.hpp"
#include "robot_localization/srv/set_datum.hpp"
#include "robot_localization/srv/set_utm_zone.hpp"
#include "robot_localization/srv/to_ll.hpp"
#include "robot_localization/srv/to_ll_array.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2/LinearMath/Vector3.hpp"
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

namespace robot_localization
{

/// \brief Computes the ECEF to ENU transform for a given geodetic origin
/// \param lat0_deg Latitude of origin in degrees
/// \param lon0_deg Longitude of origin in degrees
/// \param h0_m Altitude of origin in meters
/// \return Transform from ECEF (earth) frame to local ENU frame
tf2::Transform computeEarthToCartesian(double lat0_deg, double lon0_deg, double h0_m);

class NavSatTransform : public rclcpp_lifecycle::LifecycleNode
{
public:
  /**
   * @brief Constructor
   */
  explicit NavSatTransform(const rclcpp::NodeOptions &);

  /**
   * @brief Destructor
   */
  ~NavSatTransform() override;

  //! @brief Lifecycle transition callback for Configuring state
  //!
  //! Loads parameters and prepares the filter for activation
  //!
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &)override;

  //! @brief Lifecycle transition callback for Activating state
  //!
  //! Creates publishers, subscribers, services, and starts the filter timer
  //!
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &)override;

  //! @brief Lifecycle transition callback for Deactivating state
  //!
  //! Stops the filter timer and deactivates publishers
  //!
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &)override;

  //! @brief Lifecycle transition callback for CleaningUp state
  //!
  //! Cleans up resources and resets the filter
  //!
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State &)override;

  //! @brief Lifecycle transition callback for ShuttingDown state
  //!
  //! Performs final cleanup before node shutdown
  //!
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State &)override;

  //! @brief Lifecycle transition callback for any error
  //!
  //! Performs cleanup in case of error
  //!
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_error(const rclcpp_lifecycle::State &)override;

private:
  /**
   * @brief Callback for computing and publish transform
   */
  void transformCallback();

  /**
   * @brief Computes the transform from the Cartesian frame to the odom frame
   */
  void computeTransform();

  /**
   * @brief Callback for the datum service
   */
  bool datumCallback(
    const std::shared_ptr<robot_localization::srv::SetDatum::Request> request,
    std::shared_ptr<robot_localization::srv::SetDatum::Response>);

  //! @brief Callback for the to Lat Long service
  //!
  bool toLLCallback(
    const std::shared_ptr<robot_localization::srv::ToLL::Request> request,
    std::shared_ptr<robot_localization::srv::ToLL::Response> response);

  //! @brief Callback for the to Lat Long Array service
  //!
  bool toLLArrayCallback(
    const std::shared_ptr<robot_localization::srv::ToLLArray::Request> request,
    std::shared_ptr<robot_localization::srv::ToLLArray::Response> response);

  //! @brief Callback for the from Lat Long service
  //!
  bool fromLLCallback(
    const std::shared_ptr<robot_localization::srv::FromLL::Request> request,
    std::shared_ptr<robot_localization::srv::FromLL::Response> response);

  //! @brief Callback for the from Lat Long Array service
  //!
  bool fromLLArrayCallback(
    const std::shared_ptr<robot_localization::srv::FromLLArray::Request> request,
    std::shared_ptr<robot_localization::srv::FromLLArray::Response> response);

  //! @brief Method for convert point from Lat Lon to the map coordinates system
  //!
  geometry_msgs::msg::Point
  fromLL(const geographic_msgs::msg::GeoPoint & geo_point);

  /**
   * @brief Callback for the UTM zone service
   */
  bool setUTMZoneCallback(
    const std::shared_ptr<robot_localization::srv::SetUTMZone::Request> request,
    std::shared_ptr<robot_localization::srv::SetUTMZone::Response>);

  /**
   * @brief Given the pose of the navsat sensor in the Cartesian frame, removes
   * the offset from the vehicle's centroid and returns the Cartesian-frame pose
   * of said centroid.
   */
  void getRobotOriginCartesianPose(
    const tf2::Transform & gps_cartesian_pose,
    tf2::Transform & robot_cartesian_pose,
    const rclcpp::Time & transform_time);

  /**
   * @brief Given the pose of the navsat sensor in the world frame, removes the
   * offset from the vehicle's centroid and returns the world-frame pose of said
   * centroid.
   */
  void getRobotOriginWorldPose(
    const tf2::Transform & gps_odom_pose,
    tf2::Transform & robot_odom_pose,
    const rclcpp::Time & transform_time);

  /**
   * @brief Callback for the GPS fix data
   * @param[in] msg The NavSatFix message to process
   */
  void gpsFixCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);

  /**
   * @brief Callback for the IMU data
   * @param[in] msg The IMU message to process
   */
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  /**
   * @brief Callback for the odom data
   * @param[in] msg The odometry message to process
   */
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

  /**
   * @brief Callback for parameters update
   * @param[in] msg The parameter list to update
   */
  rcl_interfaces::msg::SetParametersResult parametersCallback(
    const std::vector<rclcpp::Parameter> & parameters);

  /**
   * @brief Converts the odometry data back to GPS and broadcasts it
   * @param[out] filtered_gps The NavSatFix message to prepare
   */
  bool prepareFilteredGps(sensor_msgs::msg::NavSatFix * filtered_gps);

  /**
   * @brief Prepares the GPS odometry message before sending
   * @param[out] gps_odom The odometry message to prepare
   */
  bool prepareGpsOdometry(nav_msgs::msg::Odometry * gps_odom);

  /**
   * @brief Used for setting the GPS data that will be used to compute the
   * transform
   * @param[in] msg The NavSatFix message to use in the transform
   */
  void setTransformGps(const sensor_msgs::msg::NavSatFix::SharedPtr & msg);

  /**
   * @brief Used for setting the odometry data that will be used to compute the
   * transform
   * @param[in] msg The odometry message to use in the transform
   */
  void setTransformOdometry(const nav_msgs::msg::Odometry::SharedPtr & msg);

  /**
   * @brief Transforms the passed in pose from Cartesian to map frame
   *  @param[in] cartesian_pose the pose in Cartesian frame to use to transform
   */
  nav_msgs::msg::Odometry
  cartesianToMap(const tf2::Transform & cartesian_pose) const;

  /**
   * @brief Transforms the passed in point from map frame to lat/long
   * @param[in] point the point in map frame to use to transform
   */
  void mapToLL(
    const tf2::Vector3 & point, double & latitude, double & longitude,
    double & altitude) const;

  /**
   * @brief Sets the manual datum pose to be used by the transform computation
   */
  void setManualDatum();

  /**
   * @brief Frame ID of the robot's body frame
   *
   * This is needed for obtaining transforms from the robot's body frame to the
   * frames of sensors (IMU and GPS)
   */
  std::string base_link_frame_id_;

  /**
   * @brief Whether or not we broadcast the Cartesian transform
   */
  bool broadcast_cartesian_transform_;

  /**
   * @brief Whether to broadcast the Cartesian transform as parent frame,
   * default as child
   */
  bool broadcast_cartesian_transform_as_parent_frame_;

  /**
   * @brief TimerBase for publish callback
   */
  rclcpp::Service<robot_localization::srv::SetDatum>::SharedPtr datum_srv_;

  /**
   * @brief Service for to Lat Long
   */
  rclcpp::Service<robot_localization::srv::ToLL>::SharedPtr to_ll_srv_;

  /**
   * @brief Service for to Lat Long Array
   */
  rclcpp::Service<robot_localization::srv::ToLLArray>::SharedPtr to_ll_array_srv_;

  /**
   * @brief Service for from Lat Long
   */
  rclcpp::Service<robot_localization::srv::FromLL>::SharedPtr from_ll_srv_;

  /**
   * @brief Service for from Lat Long Array
   */
  rclcpp::Service<robot_localization::srv::FromLLArray>::SharedPtr
    from_ll_array_srv_;

  /**
   * @brief Service for set UTM zone
   */
  rclcpp::Service<robot_localization::srv::SetUTMZone>::SharedPtr
    set_utm_zone_srv_;

  /**
   * @brief Navsatfix publisher
   */
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::NavSatFix>::SharedPtr filtered_gps_pub_;

  /**
   * @brief The frame_id of the GPS message (specifies mounting location)
   */
  std::string gps_frame_id_;

  /**
   * @brief GPS odometry publisher
   */
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr gps_odom_pub_;

  /**
   * @brief GPS Subscription
   */
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;

  /**
   * @brief Timestamp of the latest good GPS message
   *
   * We assign this value to the timestamp of the odometry message that we
   * output
   */
  rclcpp::Time gps_update_time_;

  /**
   * @brief Whether or not we have new GPS data
   *
   * We only want to compute and broadcast our transformed GPS data if it's new.
   * This variable keeps track of that.
   */
  bool gps_updated_;

  /**
   * @brief Whether or not the GPS fix is usable
   */
  bool has_transform_gps_;

  /**
   * @brief Signifies that we have received a usable IMU message
   */
  bool has_transform_imu_;

  /**
   * @brief Signifies that we have received a usable odometry message
   */
  bool has_transform_odom_;

  /**
   * @brief IMU Subscription
   */
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  /**
   * @brief Parameters Callback handle
   */
  OnSetParametersCallbackHandle::SharedPtr parameters_callback_handle_;
  /**
   * @brief Covariance for most recent odometry data
   */
  Eigen::MatrixXd latest_odom_covariance_;

  /**
   * @brief Covariance for most recent GPS/UTM/LocalCartesian data
   */
  Eigen::MatrixXd latest_cartesian_covariance_;

  /**
   * @brief Latest GPS data, stored as Cartesian coords
   */
  tf2::Transform latest_cartesian_pose_;

  /**
   * @brief Latest odometry pose data
   */
  tf2::Transform latest_world_pose_;

  /**
   * @brief Parameter that specifies the magnetic declination for the robot's
   * environment.
   */
  double magnetic_declination_;

  /**
   * @brief Odometry Subscription
   */
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  /**
   * @brief Timestamp of the latest good odometry message
   *
   * We assign this value to the timestamp of the odometry message that we
   * output
   */
  rclcpp::Time odom_update_time_;

  /**
   * @brief Whether or not we have new odometry data
   *
   * If we're creating filtered GPS messages, then we only want to broadcast
   * them when new odometry data arrives.
   */
  bool odom_updated_;

  /**
   * @brief Whether or not we publish filtered GPS messages
   */
  bool publish_gps_;

  /**
   * @brief Transform buffer for managing coordinate transforms
   */
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

  /**
   * @brief Transform listener for receiving transforms
   */
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  /**
   * @brief Whether or not we've computed a good heading
   */
  bool transform_good_;

  /**
   * @brief Timer
   */
  rclcpp::TimerBase::SharedPtr timer_;

  /**
   * @brief Latest IMU orientation
   */
  tf2::Quaternion transform_orientation_;

  /**
   * @brief Parameter that specifies the how long we wait for a transform to
   * become available.
   */
  tf2::Duration transform_timeout_;

  /**
   * @brief Holds the Cartesian (UTM or local ENU) pose that is used to compute
   * the transform
   */
  tf2::Transform transform_cartesian_pose_;

  /**
   * @brief Latest IMU orientation
   */
  tf2::Transform transform_world_pose_;

  /**
   * @brief Whether we use a Local Cartesian (tangent plane ENU) or the UTM
   * coordinates as our cartesian
   */
  bool use_local_cartesian_;

  /**
   * @brief Whether we want to force the user's UTM zone and not rely on current
   * GPS data for determining it
   */
  bool force_user_utm_;

  //! @brief Local Cartesian projection around gps origin
  //!
  GeographicLib::LocalCartesian gps_local_cartesian_;

  /**
   * @brief Whether we get our datum from the first GPS message or from the
   * set_datum service/parameter
   */
  bool use_manual_datum_;

  /**
   * @brief Whether we get the transform's yaw from the odometry or IMU source
   */
  bool use_odometry_yaw_;

  /**
   * @brief Used for publishing static transforms
   */
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;

  /**
   * @brief UTM's meridian convergence
   *
   * Angle between projected meridian (True North) and Cartesian's grid Y-axis.
   * For Cartesian projection (Ellipsoidal Transverse Mercator) it is zero on
   * the equator and non-zero everywhere else. It increases as the poles are
   * approached or as we're getting farther from central meridian.
   */
  double utm_meridian_convergence_;

  /**
   * @brief Holds the cartesian->odom transform
   */
  tf2::Transform cartesian_world_transform_;

  /**
   * @brief Holds the odom->Cartesian transform for filtered GPS broadcast
   */
  tf2::Transform cartesian_world_trans_inverse_;

  /**
   * @brief @brief the UTM zone (zero means UPS)
   */
  int utm_zone_;

  /**
   * @brief hemisphere (true means north, false means south)
   */
  bool northp_;

  /**
   * @brief Frame ID of the GPS odometry output
   *
   * This will just match whatever your odometry message has
   */
  std::string world_frame_id_;

  /**
   * @brief IMU's yaw offset
   *
   * Your IMU should read 0 when facing *magnetic* north. If it doesn't, this
   * (parameterized) value gives the offset (NOTE: if you have a magenetic
   * declination, use the parameter setting for that).
   */
  double yaw_offset_;

  /**
   * @brief Whether or not to report 0 altitude
   *
   * If this parameter is true, we always report 0 for the altitude of the
   * converted GPS odometry message.
   */
  bool zero_altitude_;

  /**
   * @brief Manual datum pose to be used by the transform computation
   *
   * Then manual datum requested by a service request (or configuration) is
   * stored here until the odom message is received, and the manual datum pose
   * can be set.
   */
  geographic_msgs::msg::GeoPose manual_datum_geopose_;

  /**
   * @brief Earth frame ID for ECEF coordinates
   */
  std::string earth_frame_id_;

  /**
   * @brief Whether or not we broadcast the earth transform
   * @note Only valid when use_local_cartesian_ is true.
   *       Earth transforms are not supported with UTM coordinates.
   */
  bool broadcast_earth_transform_;

  /**
   * @brief Transform from earth to cartesian (ECEF to local/UTM)
   * Note: This is the mathematical transform E2C, inverted when published to TF
   */
  tf2::Transform earth_cartesian_transform_;

  /**
   * @brief Origin GPS coordinates for earth frame computation
   */
  double origin_latitude_;
  double origin_longitude_;
  double origin_altitude_;
};

}  // namespace robot_localization

#endif  // ROBOT_LOCALIZATION__NAVSAT_TRANSFORM_HPP_
