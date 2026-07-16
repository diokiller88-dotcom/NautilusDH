#include "nautilus_location/location_node.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <utility>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "nautilus_location/pose_tools.hpp"

namespace nautilus_location
{

LocationNode::LocationNode(
  const rclcpp::NodeOptions & options,
  std::shared_ptr<LocationAlgorithm> algorithm)
: Node("location_node", options),
  mode_(ParseMode(declare_parameter<std::string>("mode", "offline"))),
  algorithm_(std::move(algorithm)),
  prior_map_(std::make_shared<PointCloud>()),
  frame_id_(declare_parameter<std::string>("frame_id", "map")),
  sensor_frame_id_(declare_parameter<std::string>("sensor_frame_id", "livox_frame")),
  offset_x_(declare_parameter<double>("manual_offset_x", 0.5)),
  offset_y_(declare_parameter<double>("manual_offset_y", -0.8)),
  offset_yaw_(declare_parameter<double>("manual_offset_yaw", 0.0))
{
  if (!algorithm_) {
    algorithm_ = std::make_shared<InterfaceOnlyLocationAlgorithm>();
  }

  sampling_config_.max_distance = declare_parameter<double>("sampling.max_distance", 10.0);
  sampling_config_.min_z = declare_parameter<double>("sampling.min_z", 0.2);
  sampling_config_.max_z = declare_parameter<double>("sampling.max_z", 2.5);
  sampling_config_.thickness = declare_parameter<double>("sampling.thickness", 0.2);
  sampling_config_.yaw_bins = static_cast<std::size_t>(std::max(
      std::int64_t{1}, declare_parameter<std::int64_t>("sampling.yaw_bins", 720)));
  sampling_config_.z_bins = static_cast<std::size_t>(std::max(
      std::int64_t{1}, declare_parameter<std::int64_t>("sampling.z_bins", 50)));

  const auto pcd_file = declare_parameter<std::string>("pcd_file", "1.pcd");
  const auto livox_topic =
    declare_parameter<std::string>("livox_topic", "livox/lidar");
  const auto initial_pose_topic =
    declare_parameter<std::string>("initial_pose_topic", "/initialpose");

  rclcpp::QoS latched_qos(1);
  latched_qos.reliable().transient_local();
  prior_map_publisher_ =
    create_publisher<sensor_msgs::msg::PointCloud2>("location/prior_map", latched_qos);
  query_cloud_publisher_ =
    create_publisher<sensor_msgs::msg::PointCloud2>("location/query_cloud", latched_qos);
  aligned_cloud_publisher_ =
    create_publisher<sensor_msgs::msg::PointCloud2>("location/aligned_cloud", latched_qos);
  initial_pose_publisher_ =
    create_publisher<geometry_msgs::msg::PoseStamped>("location/initial_pose", latched_qos);
  reference_pose_publisher_ =
    create_publisher<geometry_msgs::msg::PoseStamped>("location/reference_pose", latched_qos);
  final_pose_publisher_ =
    create_publisher<geometry_msgs::msg::PoseStamped>("location/final_pose", latched_qos);
  marker_publisher_ =
    create_publisher<visualization_msgs::msg::MarkerArray>("location/markers", latched_qos);

  initial_pose_subscription_ =
    create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    initial_pose_topic, rclcpp::QoS(10),
    std::bind(&LocationNode::InitialPoseCallback, this, std::placeholders::_1));

  if (mode_ == Mode::kOnline) {
    livox_subscription_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
      livox_topic, rclcpp::SensorDataQoS(),
      std::bind(&LocationNode::LivoxCallback, this, std::placeholders::_1));
  }

  const auto resolved_pcd = ResolvePcdPath(pcd_file);
  std::string error_message;
  if (!LoadPriorPcd(resolved_pcd, prior_map_.get(), &error_message)) {
    RCLCPP_ERROR(get_logger(), "Prior PCD load failed: %s", error_message.c_str());
  } else {
    const builtin_interfaces::msg::Time stamp = now();
    prior_map_publisher_->publish(ToPointCloud2(*prior_map_, frame_id_, stamp));
    RCLCPP_INFO(
      get_logger(), "Loaded prior PCD '%s' with %zu points",
      resolved_pcd.c_str(), prior_map_->size());
  }

  if (mode_ == Mode::kOnline) {
    initial_pose_.header.frame_id = frame_id_;
    initial_pose_.header.stamp = now();
    initial_pose_.pose.position.x = declare_parameter<double>("initial_x", 0.0);
    initial_pose_.pose.position.y = declare_parameter<double>("initial_y", 0.0);
    initial_pose_.pose.position.z = declare_parameter<double>("initial_z", 0.0);
    SetPoseYaw(declare_parameter<double>("initial_yaw", 0.0), &initial_pose_.pose);
    has_initial_pose_ = true;
    PublishInitialAndReference();
  }

  RCLCPP_INFO(
    get_logger(),
    "Location interface ready in %s mode. pcd='%s', initial_pose='%s', livox='%s', sensor_frame='%s', algorithm='%s'",
    mode_ == Mode::kOnline ? "online" : "offline", resolved_pcd.c_str(),
    initial_pose_topic.c_str(), livox_topic.c_str(), sensor_frame_id_.c_str(),
    algorithm_->Name().c_str());
  if (mode_ == Mode::kOffline) {
    RCLCPP_INFO(
      get_logger(),
      "Offline /initialpose is the reference/actual pose; initial guess offset=(%.3f, %.3f, %.3f rad)",
      offset_x_, offset_y_, offset_yaw_);
  } else {
    RCLCPP_INFO(
      get_logger(), "Online /initialpose updates the initial localization guess");
  }
  RCLCPP_WARN(
    get_logger(),
    "The default localization algorithm is intentionally not implemented; reference and initial poses are visualized, but no final pose is fabricated.");
}

LocationNode::Mode LocationNode::ParseMode(const std::string & mode)
{
  std::string normalized = mode;
  std::transform(
    normalized.begin(), normalized.end(), normalized.begin(),
    [](const unsigned char value) {return static_cast<char>(std::tolower(value));});
  if (normalized == "online") {
    return Mode::kOnline;
  }
  if (normalized == "offline") {
    return Mode::kOffline;
  }
  throw std::invalid_argument("location mode must be 'online' or 'offline', got: " + mode);
}

std::string LocationNode::ResolvePcdPath(const std::string & path) const
{
  const std::filesystem::path input(path);
  if (input.is_absolute() || std::filesystem::exists(input)) {
    return input.string();
  }
  return (
    std::filesystem::path(ament_index_cpp::get_package_share_directory("data")) /
    "pcd" / input).string();
}

void LocationNode::InitialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
{
  if (!msg) {
    return;
  }
  geometry_msgs::msg::PoseStamped selected_pose;
  selected_pose.header = msg->header;
  selected_pose.pose = msg->pose.pose;
  if (selected_pose.header.frame_id.empty()) {
    selected_pose.header.frame_id = frame_id_;
  }
  if (selected_pose.header.frame_id != frame_id_ || !IsFinitePose(selected_pose)) {
    RCLCPP_ERROR(get_logger(), "Selected pose must be finite and use frame '%s'", frame_id_.c_str());
    return;
  }

  algorithm_->Reset();
  has_final_pose_ = false;
  if (mode_ == Mode::kOnline) {
    initial_pose_ = selected_pose;
    has_initial_pose_ = true;
    has_reference_pose_ = false;
    PublishInitialAndReference();
    RCLCPP_INFO(
      get_logger(), "Updated online initial guess: (%.3f, %.3f, %.3f rad)",
      initial_pose_.pose.position.x, initial_pose_.pose.position.y,
      YawFromPose(initial_pose_.pose));
    return;
  }

  reference_pose_ = selected_pose;
  initial_pose_ = ApplyMapFrameOffset(
    reference_pose_, offset_x_, offset_y_, offset_yaw_);
  has_reference_pose_ = true;
  has_initial_pose_ = true;
  PublishInitialAndReference();

  auto sampled_cloud = ExtractSurfaceCloud(prior_map_, reference_pose_, sampling_config_);
  if (sampled_cloud->empty()) {
    RCLCPP_WARN(get_logger(), "Offline surface sampling produced an empty cloud");
    return;
  }
  RCLCPP_INFO(
    get_logger(),
    "Offline sample: reference=(%.3f, %.3f), initial=(%.3f, %.3f), points=%zu",
    reference_pose_.pose.position.x, reference_pose_.pose.position.y,
    initial_pose_.pose.position.x, initial_pose_.pose.position.y,
    sampled_cloud->size());
  RunLocation(sampled_cloud, selected_pose.header.stamp);
}

void LocationNode::LivoxCallback(
  const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg)
{
  if (mode_ != Mode::kOnline || !msg || prior_map_->empty() || !has_initial_pose_) {
    return;
  }
  auto query_cloud = std::make_shared<PointCloud>();
  std::string error_message;
  if (!ConvertLivoxToPointCloud(*msg, query_cloud.get(), &error_message)) {
    RCLCPP_WARN(get_logger(), "Livox conversion failed: %s", error_message.c_str());
    return;
  }
  RunLocation(query_cloud, msg->header.stamp);
}

void LocationNode::RunLocation(
  const PointCloud::ConstPtr & query_cloud,
  const builtin_interfaces::msg::Time & stamp)
{
  if (!query_cloud || query_cloud->empty() || prior_map_->empty() || !has_initial_pose_) {
    return;
  }

  PublishQueryCloud(query_cloud, initial_pose_, stamp, query_cloud_publisher_);

  LocationRequest request;
  request.prior_map = prior_map_;
  request.query_cloud = query_cloud;
  request.initial_pose = initial_pose_;
  request.initial_pose.header.stamp = stamp;

  LocationResult result;
  const auto status = algorithm_->Locate(request, &result);
  if (status != LocationStatus::kSuccess) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Location algorithm '%s' returned '%s'; no final pose was published",
      algorithm_->Name().c_str(), ToString(status));
    return;
  }

  if (result.final_pose.header.frame_id.empty()) {
    result.final_pose.header.frame_id = frame_id_;
  }
  if (result.final_pose.header.stamp.sec == 0 && result.final_pose.header.stamp.nanosec == 0) {
    result.final_pose.header.stamp = stamp;
  }
  if (result.final_pose.header.frame_id != frame_id_ || !IsFinitePose(result.final_pose)) {
    RCLCPP_ERROR(get_logger(), "Location algorithm returned an invalid final pose");
    return;
  }

  final_pose_ = result.final_pose;
  has_final_pose_ = true;
  final_pose_publisher_->publish(final_pose_);
  PublishQueryCloud(query_cloud, final_pose_, stamp, aligned_cloud_publisher_);
  PublishMarkers();
}

void LocationNode::PublishInitialAndReference()
{
  if (has_initial_pose_) {
    initial_pose_publisher_->publish(initial_pose_);
  }
  if (has_reference_pose_) {
    reference_pose_publisher_->publish(reference_pose_);
  }
  PublishMarkers();
}

void LocationNode::PublishMarkers()
{
  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  markers.markers.push_back(clear);

  if (has_initial_pose_) {
    markers.markers.push_back(MakePoseArrow(0, "initial", initial_pose_, 1.0F, 0.55F, 0.0F));
    markers.markers.push_back(MakePoseLabel(1, "initial", initial_pose_, 1.0F, 0.55F, 0.0F));
  }
  if (has_reference_pose_) {
    markers.markers.push_back(MakePoseArrow(10, "reference", reference_pose_, 1.0F, 0.0F, 0.0F));
    markers.markers.push_back(MakePoseLabel(11, "reference", reference_pose_, 1.0F, 0.0F, 0.0F));
  }
  if (has_final_pose_) {
    markers.markers.push_back(MakePoseArrow(20, "final", final_pose_, 0.0F, 1.0F, 0.0F));
    markers.markers.push_back(MakePoseLabel(21, "final", final_pose_, 0.0F, 1.0F, 0.0F));
  }
  marker_publisher_->publish(markers);
}

void LocationNode::PublishQueryCloud(
  const PointCloud::ConstPtr & query_cloud,
  const geometry_msgs::msg::PoseStamped & pose,
  const builtin_interfaces::msg::Time & stamp,
  const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & publisher)
{
  auto map_cloud = TransformLocalCloudToMap(query_cloud, pose);
  if (!map_cloud->empty()) {
    publisher->publish(ToPointCloud2(*map_cloud, frame_id_, stamp));
  }
}

visualization_msgs::msg::Marker LocationNode::MakePoseArrow(
  const int id,
  const std::string & name,
  const geometry_msgs::msg::PoseStamped & pose,
  const float red,
  const float green,
  const float blue) const
{
  visualization_msgs::msg::Marker marker;
  marker.header = pose.header;
  marker.ns = "location_pose";
  marker.id = id;
  marker.type = visualization_msgs::msg::Marker::ARROW;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose = pose.pose;
  marker.pose.position.z += 0.25;
  marker.scale.x = 1.2;
  marker.scale.y = 0.18;
  marker.scale.z = 0.18;
  marker.color.r = red;
  marker.color.g = green;
  marker.color.b = blue;
  marker.color.a = 1.0F;
  marker.text = name;
  return marker;
}

visualization_msgs::msg::Marker LocationNode::MakePoseLabel(
  const int id,
  const std::string & name,
  const geometry_msgs::msg::PoseStamped & pose,
  const float red,
  const float green,
  const float blue) const
{
  visualization_msgs::msg::Marker marker;
  marker.header = pose.header;
  marker.ns = "location_label";
  marker.id = id;
  marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose = pose.pose;
  marker.pose.position.z += 0.9;
  marker.scale.z = 0.35;
  marker.color.r = red;
  marker.color.g = green;
  marker.color.b = blue;
  marker.color.a = 1.0F;
  marker.text = name;
  return marker;
}

}  // namespace nautilus_location
