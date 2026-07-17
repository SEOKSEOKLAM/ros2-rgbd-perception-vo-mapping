#include "rgbd_vo_core/vo.hpp"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <string>

#include <cv_bridge/cv_bridge.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <message_filters/subscriber.hpp>
#include <message_filters/sync_policies/approximate_time.hpp>
#include <message_filters/synchronizer.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/features2d.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace {

geometry_msgs::msg::Pose poseMessage(const Eigen::Isometry3d& transform) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();
  const auto quaternion = rgbd_vo_core::TrajectoryWriter::normalizedQuaternion(transform.rotation());
  pose.orientation.x = quaternion.x();
  pose.orientation.y = quaternion.y();
  pose.orientation.z = quaternion.z();
  pose.orientation.w = quaternion.w();
  return pose;
}

class RgbdVoNode : public rclcpp::Node {
 public:
  RgbdVoNode() : Node("rgbd_vo_node") {
    world_frame_ = declare_parameter("world_frame", "vo_world");
    camera_frame_ = declare_parameter("camera_frame", "camera_link");
    publish_tf_ = declare_parameter("publish_tf", true);
    publish_debug_ = declare_parameter("publish_debug", true);
    const auto configured_path_length = declare_parameter<std::int64_t>("max_path_length", 2000);
    max_path_length_ = static_cast<std::size_t>(std::max<std::int64_t>(1, configured_path_length));
    const double sync_tolerance = declare_parameter("sync_tolerance_seconds", 0.025);

    rgbd_vo_core::OrbConfig orb;
    orb.nfeatures = declare_parameter("orb.nfeatures", 2000);
    orb.scale_factor = static_cast<float>(declare_parameter("orb.scale_factor", 1.2));
    orb.nlevels = declare_parameter("orb.nlevels", 8);
    orb.edge_threshold = declare_parameter("orb.edge_threshold", 31);
    orb.first_level = declare_parameter("orb.first_level", 0);
    orb.wta_k = declare_parameter("orb.wta_k", 2);
    orb.score_type = declare_parameter("orb.score_type", 0);
    orb.patch_size = declare_parameter("orb.patch_size", 31);
    orb.fast_threshold = declare_parameter("orb.fast_threshold", 20);
    orb.use_clahe = declare_parameter("orb.use_clahe", false);
    rgbd_vo_core::MatcherConfig matcher;
    matcher.ratio_threshold = static_cast<float>(declare_parameter("matcher.ratio_threshold", 0.75));
    matcher.use_mutual_check = declare_parameter("matcher.use_mutual_check", true);
    matcher.max_hamming_distance = declare_parameter("matcher.max_hamming_distance", 64);
    rgbd_vo_core::DepthConfig depth;
    depth.depth_scale = declare_parameter("depth.scale", 0.0002);
    depth.min_depth = declare_parameter("depth.min", 0.2);
    depth.max_depth = declare_parameter("depth.max", 5.0);
    rgbd_vo_core::PnPConfig pnp;
    pnp.min_correspondences = declare_parameter("pnp.min_correspondences", 15);
    pnp.min_inliers = declare_parameter("pnp.min_inliers", 12);
    pnp.min_inlier_ratio = declare_parameter("pnp.min_inlier_ratio", 0.25);
    pnp.ransac_iterations = declare_parameter("pnp.ransac_iterations", 200);
    pnp.reprojection_error_px = static_cast<float>(declare_parameter("pnp.reprojection_error_px", 3.0));
    pnp.confidence = declare_parameter("pnp.confidence", 0.999);
    pnp.pnp_method = declare_parameter("pnp.method", 1);
    pnp.enable_refine_lm = declare_parameter("pnp.enable_refine_lm", true);
    pnp.random_seed = static_cast<unsigned int>(declare_parameter("random_seed", 7));
    rgbd_vo_core::MotionConfig motion;
    motion.min_inliers = declare_parameter("motion.min_inliers", 12);
    motion.min_inlier_ratio = declare_parameter("motion.min_inlier_ratio", 0.25);
    motion.max_reprojection_rmse_px = declare_parameter("motion.max_reprojection_rmse_px", 3.0);
    motion.max_translation_m = declare_parameter("motion.max_translation_m", 0.25);
    motion.max_rotation_deg = declare_parameter("motion.max_rotation_deg", 25.0);

    extractor_ = std::make_unique<rgbd_vo_core::OrbFeatureExtractor>(orb);
    matcher_ = std::make_unique<rgbd_vo_core::FeatureMatcher>(matcher);
    depth_builder_ = std::make_unique<rgbd_vo_core::DepthCorrespondenceBuilder>(depth);
    pnp_ = std::make_unique<rgbd_vo_core::PnPPoseEstimator>(pnp);
    motion_validator_ = std::make_unique<rgbd_vo_core::MotionValidator>(motion);

    odometry_publisher_ = create_publisher<nav_msgs::msg::Odometry>("/vo/odometry", 10);
    path_publisher_ = create_publisher<nav_msgs::msg::Path>("/vo/path", 10);
    diagnostics_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/vo/diagnostics", 10);
    keypoints_publisher_ = create_publisher<sensor_msgs::msg::Image>("/vo/debug/keypoints", 2);
    matches_publisher_ = create_publisher<sensor_msgs::msg::Image>("/vo/debug/matches", 2);
    if (publish_tf_) tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    color_subscriber_.subscribe(this, "/camera/color/image_raw", rmw_qos_profile_sensor_data);
    depth_subscriber_.subscribe(this, "/camera/depth/image_raw", rmw_qos_profile_sensor_data);
    info_subscriber_.subscribe(this, "/camera/camera_info", rmw_qos_profile_sensor_data);
    synchronizer_ = std::make_shared<Synchronizer>(SyncPolicy(20), color_subscriber_, depth_subscriber_, info_subscriber_);
    synchronizer_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(sync_tolerance));
    synchronizer_->registerCallback(std::bind(&RgbdVoNode::callback, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
  }

 private:
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
      sensor_msgs::msg::Image, sensor_msgs::msg::Image, sensor_msgs::msg::CameraInfo>;
  using Synchronizer = message_filters::Synchronizer<SyncPolicy>;

  void callback(const sensor_msgs::msg::Image::ConstSharedPtr& color_message,
                const sensor_msgs::msg::Image::ConstSharedPtr& depth_message,
                const sensor_msgs::msg::CameraInfo::ConstSharedPtr& info_message) {
    rgbd_vo_core::FrameData current;
    try {
      current.color = cv_bridge::toCvCopy(color_message, sensor_msgs::image_encodings::BGR8)->image;
      current.depth = cv_bridge::toCvCopy(depth_message)->image;
    } catch (const cv_bridge::Exception& error) {
      publishDiagnostic(color_message->header.stamp, rgbd_vo_core::TrackingState::LOST,
                        std::string("cv_bridge_error:") + error.what());
      return;
    }
    current.timestamp = rclcpp::Time(color_message->header.stamp).seconds();
    current.frame_index = frame_index_++;
    current.camera = {info_message->k[0], info_message->k[4], info_message->k[2], info_message->k[5],
                      static_cast<int>(info_message->width), static_cast<int>(info_message->height)};
    if (!current.camera.valid()) {
      publishDiagnostic(color_message->header.stamp, rgbd_vo_core::TrackingState::LOST, "invalid_camera_info");
      return;
    }
    auto current_features = extractor_->extract(current);
    if (publish_debug_) publishKeypoints(*color_message, current.color, current_features);
    if (!initialized_) {
      reference_frame_ = current;
      reference_features_ = current_features;
      initialized_ = true;
      state_machine_.initialize();
      publishPose(color_message->header.stamp, accumulator_.pose());
      publishDiagnostic(color_message->header.stamp, state_machine_.state(), "initialized");
      return;
    }
    auto matches = matcher_->match(reference_features_, current_features);
    if (publish_debug_) publishMatches(*color_message, current, current_features, matches.matches);
    matches = depth_builder_->build(matches, reference_features_, current_features,
                                    reference_frame_.depth, current.camera);
    const auto estimate = pnp_->estimate(matches.points_previous_3d, matches.points_current_2d, current.camera);
    std::string reason;
    if (!motion_validator_->validate(estimate, &reason)) {
      const auto state = state_machine_.update(false);
      publishDiagnostic(color_message->header.stamp, state, reason);
      return;
    }
    const bool degraded = estimate.inlier_ratio < 0.4;
    const auto state = state_machine_.update(true, degraded);
    const auto pose = accumulator_.accumulate(estimate.T_current_previous);
    reference_frame_ = current;
    reference_features_ = current_features;
    publishPose(color_message->header.stamp, pose);
    publishDiagnostic(color_message->header.stamp, state, "tracking");
  }

  void publishPose(const builtin_interfaces::msg::Time& stamp, const Eigen::Isometry3d& transform) {
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = world_frame_;
    odometry.child_frame_id = camera_frame_;
    odometry.pose.pose = poseMessage(transform);
    odometry.pose.covariance[0] = -1.0;  // Unknown: no statistical covariance model is claimed.
    odometry.twist.covariance[0] = -1.0;
    odometry_publisher_->publish(odometry);
    geometry_msgs::msg::PoseStamped stamped_pose;
    stamped_pose.header = odometry.header;
    stamped_pose.pose = odometry.pose.pose;
    path_.header = odometry.header;
    path_.poses.push_back(stamped_pose);
    if (path_.poses.size() > max_path_length_) path_.poses.erase(path_.poses.begin());
    path_publisher_->publish(path_);
    if (tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = odometry.header;
      tf.child_frame_id = camera_frame_;
      tf.transform.translation.x = stamped_pose.pose.position.x;
      tf.transform.translation.y = stamped_pose.pose.position.y;
      tf.transform.translation.z = stamped_pose.pose.position.z;
      tf.transform.rotation = stamped_pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }
  }

  void publishDiagnostic(const builtin_interfaces::msg::Time& stamp,
                         rgbd_vo_core::TrackingState state, const std::string& reason) {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = stamp;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "rgbd_visual_odometry";
    status.hardware_id = "software";
    status.level = state == rgbd_vo_core::TrackingState::LOST ?
        diagnostic_msgs::msg::DiagnosticStatus::ERROR :
        (state == rgbd_vo_core::TrackingState::DEGRADED ? diagnostic_msgs::msg::DiagnosticStatus::WARN :
         diagnostic_msgs::msg::DiagnosticStatus::OK);
    status.message = rgbd_vo_core::toString(state) + ":" + reason;
    array.status.push_back(status);
    diagnostics_publisher_->publish(array);
  }

  void publishKeypoints(const sensor_msgs::msg::Image& source, const cv::Mat& color,
                        const rgbd_vo_core::FeatureFrame& features) {
    auto image = extractor_->drawKeypoints(color, features);
    if (!image.empty()) keypoints_publisher_->publish(*cv_bridge::CvImage(source.header, "bgr8", image).toImageMsg());
  }

  void publishMatches(const sensor_msgs::msg::Image& source,
                      const rgbd_vo_core::FrameData& current,
                      const rgbd_vo_core::FeatureFrame& current_features,
                      const std::vector<cv::DMatch>& matches) {
    cv::Mat image;
    cv::drawMatches(reference_frame_.color, reference_features_.keypoints, current.color,
                    current_features.keypoints, matches, image);
    if (!image.empty()) matches_publisher_->publish(*cv_bridge::CvImage(source.header, "bgr8", image).toImageMsg());
  }

  std::string world_frame_, camera_frame_;
  bool publish_tf_{true}, publish_debug_{true}, initialized_{false};
  std::size_t max_path_length_{2000}, frame_index_{0};
  message_filters::Subscriber<sensor_msgs::msg::Image> color_subscriber_, depth_subscriber_;
  message_filters::Subscriber<sensor_msgs::msg::CameraInfo> info_subscriber_;
  std::shared_ptr<Synchronizer> synchronizer_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr keypoints_publisher_, matches_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  nav_msgs::msg::Path path_;
  std::unique_ptr<rgbd_vo_core::OrbFeatureExtractor> extractor_;
  std::unique_ptr<rgbd_vo_core::FeatureMatcher> matcher_;
  std::unique_ptr<rgbd_vo_core::DepthCorrespondenceBuilder> depth_builder_;
  std::unique_ptr<rgbd_vo_core::PnPPoseEstimator> pnp_;
  std::unique_ptr<rgbd_vo_core::MotionValidator> motion_validator_;
  rgbd_vo_core::PoseAccumulator accumulator_;
  rgbd_vo_core::VoStateMachine state_machine_;
  rgbd_vo_core::FrameData reference_frame_;
  rgbd_vo_core::FeatureFrame reference_features_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RgbdVoNode>());
  rclcpp::shutdown();
  return 0;
}
