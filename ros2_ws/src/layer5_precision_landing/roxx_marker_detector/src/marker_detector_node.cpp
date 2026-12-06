// roxx_marker_detector/marker_detector_node.cpp
//
// Detects the nested ArUco pad and publishes LandingTargetPose, in *odom*.
//
// WHICH ARUCO IMPLEMENTATION, AND WHERE IT STOPS
// ----------------------------------------------
// OpenCV's `aruco` module does corner extraction (`detectMarkers`) and the planar PnP
// solve (`solvePnP` with SOLVEPNP_IPPE_SQUARE). Everything after that is ours
// (marker_pose.hpp), because a library's confidence measure does not know that this
// marker lies on a floor, that a flipped solution is physically impossible, or that the
// same four corners fitting well at 8 px apart means nothing.
//
// WHY THE NESTED MARKER, IN ONE SENTENCE
// --------------------------------------
// The outer 6x6 (0.24 m) is legible at 4.5 m and the inner 4x4 (0.10 m) is legible at
// 0.4 m; one code cannot span that 11:1 range in a 640x480 stream, and the descent needs
// both ends of it.
//
// FRAME OF THE OUTPUT
// -------------------
// The published pose is the marker in **odom**, never map. This node must not consult map
// at all: map's definition is the marker's position, so asking this node for a map-frame
// pose is circular (see LandingTargetPose.msg, which documents the correction).

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/bool.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "roxx_interfaces/msg/landing_target_pose.hpp"
#include "roxx_marker/marker_pose.hpp"

namespace roxx_marker
{

class MarkerDetectorNode : public rclcpp::Node
{
public:
  MarkerDetectorNode()
  : rclcpp::Node("roxx_marker_detector")
  {
    outer_id_ = declare_parameter<int>("outer_marker_id", 0);
    inner_id_ = declare_parameter<int>("inner_marker_id", 1);
    geometry_.outer_size_m = declare_parameter<double>("outer_size_m", 0.240);
    geometry_.inner_size_m = declare_parameter<double>("inner_size_m", 0.100);
    geometry_.gap_m = declare_parameter<double>("marker_gap_m", 0.030);

    min_confidence_landing_ = declare_parameter<double>("min_confidence_landing", 0.55);
    min_confidence_anchor_ = declare_parameter<double>("min_confidence_anchor", 0.75);
    max_anchor_range_m_ = declare_parameter<double>("max_anchor_range_m", 3.0);
    camera_pitch_down_rad_ = declare_parameter<double>("camera_pitch_down_rad", 0.2618);
    camera_forward_m_ = declare_parameter<double>("camera_forward_m", 0.100);
    camera_up_m_ = declare_parameter<double>("camera_up_m", 0.030);
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");

    outer_dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
    inner_dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/oak/rgb/image_raw", rclcpp::SensorDataQoS(),
      std::bind(&MarkerDetectorNode::on_image, this, std::placeholders::_1));
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/oak/rgb/camera_info", rclcpp::SensorDataQoS(),
      std::bind(&MarkerDetectorNode::on_info, this, std::placeholders::_1));

    target_pub_ = create_publisher<roxx_interfaces::msg::LandingTargetPose>(
      "/roxx/landing/target", rclcpp::QoS(5));
    seen_pub_ = create_publisher<std_msgs::msg::Bool>("/roxx/landing/marker_seen", 5);

    RCLCPP_INFO(get_logger(),
      "marker detector: outer id %d (%.3f m), inner id %d (%.3f m); anchor needs "
      "conf >= %.2f within %.1f m; camera pitched %.1f deg down",
      outer_id_, geometry_.outer_size_m, inner_id_, geometry_.inner_size_m,
      min_confidence_anchor_, max_anchor_range_m_,
      camera_pitch_down_rad_ * 180.0 / M_PI);
  }

private:
  void on_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    k_.fx = msg->k[0];
    k_.fy = msg->k[4];
    k_.cx = msg->k[2];
    k_.cy = msg->k[5];
    have_info_ = true;
  }

  void on_image(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (!have_info_) {
      return;
    }
    cv::Mat frame;
    try {
      frame = cv::Mat(
        static_cast<int>(msg->height), static_cast<int>(msg->width),
        CV_8UC3, const_cast<uint8_t *>(msg->data.data()), msg->step);
    } catch (const cv::Exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "cannot wrap image: %s", e.what());
      return;
    }

    bool inner_seen = false;
    const auto det = detect(frame, &inner_seen);

    std_msgs::msg::Bool seen;
    seen.data = det.valid;
    seen_pub_->publish(seen);

    if (!det.valid) {
      return;
    }

    // ---- pose in the optical frame -> odom -------------------------------
    // The detector's PnP gives the marker in the camera's optical frame. Compose:
    //   odom_T_marker = odom_T_base * base_T_oakd * oakd_T_optical * optical_T_marker
    // The base->oakd mount offset and the 15-degree tilt come from the URDF and TF, not
    // from parameters, so a mount change is a URDF change and nothing else.
    geometry_msgs::msg::TransformStamped odom_T_base;
    try {
      odom_T_base = tf_buffer_->lookupTransform(
        odom_frame_, base_frame_, msg->header.stamp, rclcpp::Duration::from_seconds(0.05));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "no %s -> %s transform: %s", odom_frame_.c_str(), base_frame_.c_str(), e.what());
      return;
    }

    roxx_interfaces::msg::LandingTargetPose out;
    out.header.stamp = msg->header.stamp;
    out.header.frame_id = odom_frame_;
    out.marker_id = static_cast<uint16_t>(inner_seen ? inner_id_ : outer_id_);
    out.confidence = static_cast<float>(det.confidence);
    out.valid_for_origin_anchor = valid_for_origin_anchor(
      det, max_anchor_range_m_, min_confidence_anchor_);
    out.valid_for_landing = valid_for_landing(det, inner_seen, min_confidence_landing_);

    // Ground range and bearing in the *body* frame, which is what the landing controller
    // uses so that a map correction mid-descent cannot invalidate it.
    out.range_m = static_cast<float>(det.ground_range_m);
    out.bearing_rad = static_cast<float>(det.bearing_rad);

    // The full pose in odom. The marker's position is computed in the optical frame by
    // PnP; converting it needs the *whole* camera chain (base -> oakd_link ->
    // oakd_link_optical), which is exactly what the URDF and the static TF publisher
    // already provide. Doing that arithmetic by hand here would duplicate the URDF and
    // would break silently the day the mount changes.
    geometry_msgs::msg::PointStamped optical_pt;
    optical_pt.header = msg->header;
    optical_pt.header.frame_id = "oakd_link_optical";
    optical_pt.point.x = det.x;
    optical_pt.point.y = det.y;
    optical_pt.point.z = det.z_optical_m;

    geometry_msgs::msg::PointStamped odom_pt;
    try {
      odom_pt = tf_buffer_->transform(
        optical_pt, odom_frame_, rclcpp::Duration::from_seconds(0.05));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "cannot transform marker from optical to %s: %s", odom_frame_.c_str(), e.what());
      return;
    }
    out.pose.position = odom_pt.point;

    // Orientation: for a floor marker only the yaw about the world vertical is
    // meaningful, and it is the direction from the camera footprint to the marker. A
    // full quaternion here would encode the marker's tilt, which is a mounting error,
    // not information.
    const double yaw = std::atan2(
      odom_pt.point.y - odom_T_base.transform.translation.y,
      odom_pt.point.x - odom_T_base.transform.translation.x);
    out.pose.orientation.x = 0.0;
    out.pose.orientation.y = 0.0;
    out.pose.orientation.z = std::sin(yaw * 0.5);
    out.pose.orientation.w = std::cos(yaw * 0.5);

    // Pixel-space error of the marker centre from the frame centre, normalised. The
    // controller uses this before the PnP pose is stable enough to trust.
    const double frame_cx = k_.cx, frame_cy = k_.cy;
    out.pixel_error_x = static_cast<float>(
      std::clamp((det.px_centre - frame_cx) / std::max(1.0, frame_cx), -1.0, 1.0));
    out.pixel_error_y = static_cast<float>(
      std::clamp((det.py_centre - frame_cy) / std::max(1.0, frame_cy), -1.0, 1.0));

    target_pub_->publish(out);
  }

  /// Detect both codes and pick the best pose.
  MarkerPose detect(const cv::Mat & frame, bool * inner_seen)
  {
    MarkerPose best;
    *inner_seen = false;

    // The two codes are tried independently. The inner one wins when both are visible,
    // because it is the one with the better corner geometry at close range -- and at
    // close range the outer one is partly out of frame.
    for (int pass = 0; pass < 2; ++pass) {
      const bool try_inner = (pass == 1);
      const auto & dict = try_inner ? inner_dict_ : outer_dict_;
      const int want_id = try_inner ? inner_id_ : outer_id_;
      const double size_m = try_inner ? geometry_.inner_size_m : geometry_.outer_size_m;

      std::vector<int> ids;
      std::vector<std::vector<cv::Point2f>> corners;
      cv::aruco::detectMarkers(frame, dict, corners, ids);

      int idx = -1;
      for (std::size_t i = 0; i < ids.size(); ++i) {
        if (ids[i] == want_id) {
          idx = static_cast<int>(i);
          break;
        }
      }
      if (idx < 0) {
        continue;
      }

      const auto & c = corners[static_cast<std::size_t>(idx)];
      std::array<Vec2, 4> image_corners{};
      for (int i = 0; i < 4; ++i) {
        image_corners[i].x = c[i].x;
        image_corners[i].y = c[i].y;
      }

      // Model corners, in the marker's own plane, centred on its origin, in the same
      // order OpenCV returns them (clockwise from top-left in image coordinates).
      const double h = size_m / 2.0;
      std::array<Vec2, 4> model = {{
        {-h, -h}, {h, -h}, {h, h}, {-h, h}}};

      std::vector<cv::Point3f> obj;
      for (const auto & m : model) {
        obj.emplace_back(static_cast<float>(m.x), static_cast<float>(m.y), 0.0f);
      }
      std::vector<cv::Point2f> img;
      for (const auto & m : image_corners) {
        img.emplace_back(static_cast<float>(m.x), static_cast<float>(m.y));
      }

      cv::Mat rvec, tvec;
      const cv::Mat cam = (cv::Mat_<double>(3, 3) <<
        k_.fx, 0, k_.cx,
        0, k_.fy, k_.cy,
        0, 0, 1);
      const cv::Mat dist = cv::Mat::zeros(5, 1, CV_64F);
      if (!cv::solvePnP(obj, img, cam, dist, rvec, tvec, false,
        cv::SOLVEPNP_IPPE_SQUARE))
      {
        continue;
      }

      cv::Mat R;
      cv::Rodrigues(rvec, R);

      MarkerPose p;
      p.valid = true;
      p.x = tvec.at<double>(0);
      p.y = tvec.at<double>(1);
      p.z_optical_m = tvec.at<double>(2);
      p.z = p.z_optical_m;

      // Ground range: the horizontal component of the marker in the *body* frame. The
      // camera looks 15 degrees down, so the optical Z is not the ground range.
      const double ct = std::cos(camera_pitch_down_rad_);
      const double st = std::sin(camera_pitch_down_rad_);
      const double body_forward = p.z_optical_m * ct - p.y * st;
      const double body_right = p.x;
      p.ground_range_m = std::hypot(body_forward, body_right);
      p.bearing_rad = std::atan2(body_right, std::max(1e-6, body_forward));

      // Reprojection error from the actual solve.
      double Rm[9];
      for (int r = 0; r < 3; ++r) {
        for (int cc = 0; cc < 3; ++cc) {
          Rm[r * 3 + cc] = R.at<double>(r, cc);
        }
      }
      const double t[3] = {p.x, p.y, p.z_optical_m};
      p.reprojection_rms_px = reprojection_rms(image_corners, model, k_, Rm, t);

      // Apparent size: the mean edge length of the outer quad, in pixels.
      double edge = 0.0;
      for (int i = 0; i < 4; ++i) {
        edge += std::hypot(
          image_corners[(i + 1) % 4].x - image_corners[i].x,
          image_corners[(i + 1) % 4].y - image_corners[i].y);
      }
      edge /= 4.0;

      // Mean of the four corners: the marker centre in pixels.
      for (int i = 0; i < 4; ++i) {
        p.px_centre += image_corners[i].x / 4.0;
        p.py_centre += image_corners[i].y / 4.0;
      }

      p.confidence = pose_confidence(p.reprojection_rms_px, edge);
      p.position_sigma_m = position_sigma_from_size(p.ground_range_m, edge);

      if (!try_inner) {
        // The outer code is kept only if the inner one is not available.
        if (best.confidence <= 0.0) {
          best = p;
        }
      } else {
        *inner_seen = true;
        // Prefer the inner marker when it beats the outer one outright; if it is worse,
        // the inner code was probably a false positive and the outer pose stands.
        if (!best.valid || p.confidence > best.confidence) {
          best = p;
        }
      }
    }
    return best;
  }

  Intrinsics k_{};
  MarkerGeometry geometry_{};
  bool have_info_{false};
  int outer_id_{0}, inner_id_{1};
  double min_confidence_landing_{0.55};
  double min_confidence_anchor_{0.75};
  double max_anchor_range_m_{3.0};
  double camera_pitch_down_rad_{0.2618};
  double camera_forward_m_{0.100};
  double camera_up_m_{0.030};
  std::string base_frame_{"base_link"}, odom_frame_{"odom"};

  cv::Ptr<cv::aruco::Dictionary> outer_dict_;
  cv::Ptr<cv::aruco::Dictionary> inner_dict_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<roxx_interfaces::msg::LandingTargetPose>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr seen_pub_;
};

}  // namespace roxx_marker

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<roxx_marker::MarkerDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
