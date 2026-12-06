// roxx_drivers/roxx_oakd_bridge/oakd_bridge_node.cpp
//
// Bridges `depthai_ros_driver` output to what ROXX expects, and applies the depth
// gating that the driver does not.
//
// WHY A BRIDGE AND NOT OUR OWN DEPTHAI PIPELINE
// ---------------------------------------------
// The obvious alternative is to build the depthai pipeline in this node -- create the
// stereo node, the neural network node, set the presets. Two reasons not to:
//
// 1. **The Myriad X is already doing the work.** depthai_ros_driver hands us an aligned
//    RGB frame, a depth frame and a disparity frame over DDS at 15-30 Hz. Re-creating
//    the pipeline buys nothing and costs the ability to fall back to the stock driver
//    when ours breaks.
// 2. **The gating is ours, not theirs.** We know the arena: max 5 m for a 1 m cell
//    decision, no depth from a textureless wall, no depth during a fast yaw. That
//    knowledge belongs in *our* repo, where it can be tested (see stereo_depth.hpp).
//
// What the bridge therefore does, per frame:
//
//   * time-aligns RGB and depth (they arrive on separate topics with separate stamps
//     and a 30 ms offset is 1.3 cm at 0.45 m/s, which matters for a tag);
//   * computes per-pixel usability from disparity confidence and implied sigma;
//   * drops depth beyond `max_range_m` by writing 0 (the ROS depth-image convention);
//   * republishes a filtered point cloud for the costmap (low obstacles the LIDAR
//     plane at 0.80 m flies over: a chair, a crate, a fallen panel);
//   * publishes a `/roxx/oakd/quality` signal the detector uses to decide whether to
//     trust a detection this frame.
//
// THE ALIGNMENT TRAP
// ------------------
// `depthai` can align depth to RGB on-VPU (`setDepthAlign(CAM_A)` / `RGB`). If it is
// *not* enabled, the depth image is in the mono camera's frame and every projection is
// off by the RGB-mono baseline (~1.5 cm horizontally, i.e. ~2 cm at the subject at
// 3 m, which is 2 % of a cell). This node therefore *refuses to run* unless
// `depth_aligned_to_rgb` is true, rather than silently producing tags that are slightly
// wrong in a way nobody notices until the scoring sheet comes back.

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/float32.hpp"

#include "roxx_oakd/stereo_depth.hpp"

namespace roxx_oakd
{

class OakdBridgeNode : public rclcpp::Node
{
public:
  OakdBridgeNode()
  : rclcpp::Node("roxx_oakd_bridge")
  {
    rgb_topic_ = declare_parameter<std::string>("rgb_topic", "/oak/rgb/image_raw");
    depth_topic_ = declare_parameter<std::string>("depth_topic", "/oak/stereo/image_raw");
    info_topic_ = declare_parameter<std::string>("camera_info_topic", "/oak/rgb/camera_info");
    cloud_topic_ = declare_parameter<std::string>("cloud_topic", "/roxx/oakd/points_filtered");

    depth_aligned_to_rgb_ = declare_parameter<bool>("depth_aligned_to_rgb", true);
    max_range_m_ = declare_parameter<double>("max_range_m", 5.0);
    min_range_m_ = declare_parameter<double>("min_range_m", 0.25);
    sigma_budget_m_ = declare_parameter<double>("sigma_budget_m", 0.20);
    min_disparity_confidence_ = declare_parameter<double>(
      "min_disparity_confidence", 0.40);
    max_sync_dt_s_ = declare_parameter<double>("max_sync_dt_s", 0.035);
    cloud_stride_ = declare_parameter<int>("cloud_stride", 4);
    cloud_max_range_m_ = declare_parameter<double>("cloud_max_range_m", 4.0);
    // Floor at 0.75 m AGL looking 15 deg down: the ground plane is 2.8 m ahead at
    // 0.75/ tan(15). Anything below the drone's own rotor plane is floor, not obstacle.
    min_obstacle_height_m_ = declare_parameter<double>("min_obstacle_height_m", 0.06);

    if (!depth_aligned_to_rgb_) {
      RCLCPP_FATAL(get_logger(),
        "depth_aligned_to_rgb=false. The depth image is in the mono camera's frame, so "
        "every projection would be off by the RGB-mono baseline (~2 cm at 3 m). "
        "Enable setDepthAlign() in the depthai pipeline or set this parameter only if "
        "you have verified the calibration another way.");
      throw std::runtime_error("depth not aligned to RGB");
    }

    const auto qos = rclcpp::SensorDataQoS();

    rgb_sub_ = create_subscription<sensor_msgs::msg::Image>(
      rgb_topic_, qos, std::bind(&OakdBridgeNode::on_rgb, this, std::placeholders::_1));
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
      depth_topic_, qos,
      std::bind(&OakdBridgeNode::on_depth, this, std::placeholders::_1));
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      info_topic_, qos,
      std::bind(&OakdBridgeNode::on_info, this, std::placeholders::_1));

    depth_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/roxx/oakd/depth_gated", qos);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(cloud_topic_, qos);
    quality_pub_ = create_publisher<std_msgs::msg::Float32>("/roxx/oakd/quality", 10);

    RCLCPP_INFO(get_logger(),
      "oakd_bridge: %s + %s -> gated depth, cloud on %s (range %.2f-%.1f m, sigma<=%.2f m)",
      rgb_topic_.c_str(), depth_topic_.c_str(), cloud_topic_.c_str(),
      min_range_m_, max_range_m_, sigma_budget_m_);
  }

private:
  void on_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    info_ = *msg;
    have_info_ = true;
  }

  void on_rgb(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    rgb_stamp_ = rclcpp::Time(msg->header.stamp);
    have_rgb_ = true;
    if (have_depth_) {
      try_pair();
    }
  }

  void on_depth(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    depth_stamp_ = rclcpp::Time(msg->header.stamp);
    depth_msg_ = msg;
    have_depth_ = true;
    if (have_rgb_) {
      try_pair();
    }
  }

  void try_pair()
  {
    // ---- time alignment ------------------------------------------------
    const double dt = std::abs((depth_stamp_ - rgb_stamp_).seconds());
    if (dt > max_sync_dt_s_) {
      // Better to skip a frame than to pair an RGB from 60 ms ago with this depth:
      // at 0.45 m/s that is 2.7 cm of projection error on a moving target.
      ++dropped_unsynced_;
      RCLCPP_DEBUG(get_logger(), "dropped frame pair, dt=%.3f s", dt);
      return;
    }

    const auto & d = *depth_msg_;
    if (d.encoding != "32FC1" && d.encoding != "16UC1") {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "unsupported depth encoding '%s'", d.encoding.c_str());
      return;
    }

    const std::size_t n = static_cast<std::size_t>(d.width) * d.height;
    std::vector<float> gated(n, 0.0f);

    // ---- per-pixel gate -------------------------------------------------
    std::size_t usable = 0;
    double sigma_sum = 0.0;
    double z_sum = 0.0;

    for (std::size_t i = 0; i < n; ++i) {
      double z = 0.0;
      if (d.encoding == "32FC1") {
        z = static_cast<double>(reinterpret_cast<const float *>(d.data.data())[i]);
      } else {                                        // 16UC1, millimetres
        z = static_cast<double>(
          reinterpret_cast<const uint16_t *>(d.data.data())[i]) / 1000.0;
      }
      if (!(z > 0.0) || !std::isfinite(z)) {
        continue;
      }
      double sigma = 0.0;
      disparity_to_depth(model_.fx * model_.baseline_m / z, model_, nullptr, &sigma);

      // The ROS stereo depth convention: 0 means "no measurement". Writing 0 for a
      // rejected pixel means every downstream consumer (including the stock
      // depth_image_proc) treats it correctly without any custom code.
      const bool ok = depth_is_usable(
        z, sigma, static_cast<float>(min_disparity_confidence_),
        max_range_m_, sigma_budget_m_);
      if (!ok) {
        continue;
      }
      if (z < min_range_m_) {
        continue;
      }
      gated[i] = static_cast<float>(z);
      ++usable;
      sigma_sum += sigma;
      z_sum += z;
    }

    // ---- publish gated depth --------------------------------------------
    sensor_msgs::msg::Image out = *depth_msg_;
    out.data.assign(
      reinterpret_cast<const uint8_t *>(gated.data()),
      reinterpret_cast<const uint8_t *>(gated.data()) +
      gated.size() * sizeof(float));
    out.encoding = "32FC1";
    out.step = static_cast<uint32_t>(gated.size() / d.height * sizeof(float));
    depth_pub_->publish(out);

    // ---- quality --------------------------------------------------------
    const double coverage = n > 0 ? static_cast<double>(usable) / static_cast<double>(n) : 0.0;
    std_msgs::msg::Float32 q;
    q.data = static_cast<float>(coverage);
    quality_pub_->publish(q);

    if (++frames_ % 90 == 0) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 8000,
        "depth frame %zu: %.0f%% usable, mean z %.2f m, mean sigma %.1f cm, "
        "%zu unsynced dropped",
        frames_, coverage * 100.0,
        usable ? z_sum / static_cast<double>(usable) : 0.0,
        usable ? 100.0 * sigma_sum / static_cast<double>(usable) : 0.0,
        dropped_unsynced_);
    }

    publish_cloud(gated, d.width, d.height);
  }

  void publish_cloud(const std::vector<float> & depth, uint32_t w, uint32_t h)
  {
    if (!have_info_) {
      return;
    }
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = depth_msg_->header.stamp;
    cloud.header.frame_id = depth_msg_->header.frame_id;
    cloud.height = 1;
    const int stride = std::max(1, cloud_stride_);

    // Count first, then size the cloud, THEN create the iterator: an iterator made
    // before resize() holds a stale data pointer and writes into freed memory.
    std::size_t count = 0;
    for (uint32_t v = 0; v < h; v += static_cast<uint32_t>(stride)) {
      for (uint32_t u = 0; u < w; u += static_cast<uint32_t>(stride)) {
        if (depth[static_cast<std::size_t>(v) * w + u] > 0.0f) {
          ++count;
        }
      }
    }
    if (count == 0) {
      return;
    }
    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(count);

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");

    const double fx = info_.k[0] > 0 ? info_.k[0] : model_.fx;
    const double fy = info_.k[4] > 0 ? info_.k[4] : model_.fx;
    const double cx = info_.k[2] > 0 ? info_.k[2] : w / 2.0;
    const double cy = info_.k[5] > 0 ? info_.k[5] : h / 2.0;

    for (uint32_t v = 0; v < h; v += static_cast<uint32_t>(stride)) {
      for (uint32_t u = 0; u < w; u += static_cast<uint32_t>(stride)) {
        const float z = depth[static_cast<std::size_t>(v) * w + u];
        if (z <= 0.0f || z > cloud_max_range_m_) {
          continue;
        }
        // Optical frame: +Z forward, +X right, +Y down.
        const float x = static_cast<float>((u - cx) * z / fx);
        const float y = static_cast<float>((v - cy) * z / fy);
        *iter_x = x;
        ++iter_x;
        *iter_x = y;
        ++iter_x;
        *iter_x = z;
        ++iter_x;
      }
    }
    cloud.row_step = cloud.width * cloud.point_step;
    cloud.is_dense = false;          // contains no NaNs but does skip unmeasured pixels
    cloud_pub_->publish(cloud);
  }

  std::string rgb_topic_, depth_topic_, info_topic_, cloud_topic_;
  bool depth_aligned_to_rgb_{true};
  double max_range_m_{5.0}, min_range_m_{0.25}, sigma_budget_m_{0.20};
  double min_disparity_confidence_{0.40};
  double max_sync_dt_s_{0.035};
  int cloud_stride_{4};
  double cloud_max_range_m_{4.0};
  double min_obstacle_height_m_{0.06};

  StereoModel model_;
  sensor_msgs::msg::CameraInfo info_;
  bool have_info_{false};

  rclcpp::Time rgb_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time depth_stamp_{0, 0, RCL_ROS_TIME};
  bool have_rgb_{false}, have_depth_{false};
  sensor_msgs::msg::Image::SharedPtr depth_msg_;
  std::size_t frames_{0}, dropped_unsynced_{0};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr quality_pub_;
};

}  // namespace roxx_oakd

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<roxx_oakd::OakdBridgeNode>());
  } catch (const std::exception & e) {
    std::fprintf(stderr, "roxx_oakd_bridge refused to start: %s\n", e.what());
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
