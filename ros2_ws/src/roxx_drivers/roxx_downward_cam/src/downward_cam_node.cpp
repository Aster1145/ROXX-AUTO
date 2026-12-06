// roxx_drivers/roxx_downward_cam/downward_cam_node.cpp
//
// Publishes the downward camera's frames plus a quality verdict the landing controller
// can act on.
//
// WHY THE VERDICT IS A SEPARATE TOPIC
// -----------------------------------
// The landing controller must not look at pixels. If it did, "is this frame usable" would
// be answered in two places -- here and there -- and the two answers would disagree at
// exactly the moment it matters (a bright pad, a prop-shadow, a dim floor). One
// implementation, in image_quality.cpp, tested directly. The controller subscribes to
// /roxx/downward/quality and nothing else from this node.
//
// The verdict is latched: a controller that starts subscribing mid-descent must see the
// current answer immediately rather than waiting for the next frame. It is also stamped
// with the *frame* time, not the publish time, because the whole point of the staleness
// check is that those two are not the same thing.

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

#include "roxx_downward_cam/image_quality.hpp"

namespace roxx_downward_cam
{

class DownwardCamNode : public rclcpp::Node
{
public:
  DownwardCamNode()
  : rclcpp::Node("roxx_downward_cam")
  {
    QualityParams p;
    p.min_sharpness = declare_parameter<double>("min_sharpness", p.min_sharpness);
    p.min_mean = declare_parameter<double>("min_mean", p.min_mean);
    p.max_mean = declare_parameter<double>("max_mean", p.max_mean);
    p.max_age_s = declare_parameter<double>("max_age_s", p.max_age_s);
    p.min_edge_fraction = declare_parameter<double>("min_edge_fraction", p.min_edge_fraction);
    p.min_structure_ratio = declare_parameter<double>("min_structure_ratio",
                                                      p.min_structure_ratio);
    params_ = p;

    const double lock_low = declare_parameter<double>("lock_low", 70.0);
    const double lock_high = declare_parameter<double>("lock_high", 190.0);
    const auto lock_frames = declare_parameter<int>("lock_frames", 4);
    const auto release_frames = declare_parameter<int>("lock_release_frames", 10);
    lock_ = ExposureLock(lock_low, lock_high, lock_frames, release_frames);

    publish_image_ = declare_parameter<bool>("publish_image", true);

    // A transient-local verdict: the landing controller may subscribe late, and "no
    // message yet" must never be interpretable as "the image is fine".
    auto latched = rclcpp::QoS(1).transient_local();
    good_pub_ = create_publisher<std_msgs::msg::Bool>("/roxx/downward/usable", latched);
    reason_pub_ = create_publisher<std_msgs::msg::String>("/roxx/downward/reason", latched);

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/roxx/downward/image_raw", rclcpp::SensorDataQoS(),
      std::bind(&DownwardCamNode::on_image, this, std::placeholders::_1));

    if (publish_image_) {
      image_pub_ = create_publisher<sensor_msgs::msg::Image>(
        "/roxx/downward/image_checked", rclcpp::SensorDataQoS());
    }

    // The frame watchdog. If the camera stalls, no verdict is published, and a controller
    // holding the last latched "usable: true" would descend on a stale image. So silence
    // is made explicit: after max_age_s with no frame, publish usable=false.
    const auto period_ms = static_cast<int>(params_.max_age_s * 1000.0 / 2.0);
    watchdog_ = create_wall_timer(
      std::chrono::milliseconds(std::max(period_ms, 20)),
      std::bind(&DownwardCamNode::check_staleness, this));

    RCLCPP_INFO(get_logger(),
      "downward cam gate: sharpness >= %.4f, mean in [%.0f, %.0f], structure >= %.2f, "
      "max age %.2fs", params_.min_sharpness, params_.min_mean, params_.max_mean,
      params_.min_structure_ratio, params_.max_age_s);
  }

private:
  /// Convert to mono8 into a reusable buffer. The IMX708 is a colour sensor; the marker
  /// detector wants luminance, and a grey image is a third of the bandwidth over CSI.
  bool to_gray(const sensor_msgs::msg::Image & msg, GrayView & out)
  {
    const int w = static_cast<int>(msg.width);
    const int h = static_cast<int>(msg.height);
    if (w < 3 || h < 3) {
      return false;
    }
    gray_.resize(static_cast<size_t>(w) * h);

    const bool rgb8 = msg.encoding == "rgb8" || msg.encoding == "bgr8";
    if (msg.encoding == "mono8") {
      for (int y = 0; y < h; ++y) {
        const uint8_t * row = msg.data.data() + static_cast<size_t>(y) * msg.step;
        for (int x = 0; x < w; ++x) {
          gray_[static_cast<size_t>(y) * w + x] = row[x];
        }
      }
    } else if (rgb8) {
      const bool bgr = msg.encoding == "bgr8";
      for (int y = 0; y < h; ++y) {
        const uint8_t * row = msg.data.data() + static_cast<size_t>(y) * msg.step;
        for (int x = 0; x < w; ++x) {
          const uint8_t * px = row + 3 * x;
          const int r = bgr ? px[2] : px[0];
          const int g = px[1];
          const int b = bgr ? px[0] : px[2];
          // Rec.601 luma, integer. The marker is black on white, so luma is what the
          // corner detector sees; a channel average would shift the edges by up to a
          // pixel on a coloured pad.
          gray_[static_cast<size_t>(y) * w + x] =
            static_cast<uint8_t>((299 * r + 587 * g + 114 * b) / 1000);
        }
      }
    } else {
      RCLCPP_WARN_ONCE(get_logger(), "unsupported encoding '%s' (want mono8/rgb8/bgr8)",
        msg.encoding.c_str());
      return false;
    }
    out.data = gray_.data();
    out.width = w;
    out.height = h;
    out.stride = w;
    return true;
  }

  void on_image(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    const double stamp = rclcpp::Time(msg->header.stamp).seconds();
    const double now = now().seconds();

    GrayView view;
    if (!to_gray(*msg, view)) {
      publish(false, "unsupported_encoding");
      return;
    }

    const auto report = assess(view, stamp, now, params_);
    last_frame_s_ = now;
    have_frame_ = true;

    // The lock is driven by the *mean of the frame we are about to reject or accept*.
    // Driving it from a separate exposure metering path would let the two disagree.
    const bool apply_lock = lock_.update(report.mean);
    if (apply_lock) {
      RCLCPP_INFO(get_logger(),
        "exposure stable at mean %.0f after %d frames; LOCK and hold it for the descent",
        report.mean, lock_.in_window_frames());
      // The actual V4L2 ioctl lives in the camera driver; this node publishes the
      // decision so the driver (or the operator, with v4l2-ctl) can apply it. Keeping the
      // policy here means it is testable without a camera.
      auto msg_out = std_msgs::msg::Bool();
      msg_out.data = true;
      if (!lock_pub_) {
        lock_pub_ = create_publisher<std_msgs::msg::Bool>(
          "/roxx/downward/lock_exposure", rclcpp::QoS(1).transient_local());
      }
      lock_pub_->publish(msg_out);
    }

    publish(report.usable_for_landing, report.reason());

    if (image_pub_) {
      // Republish with the quality verdict in the header frame_id suffix? No -- frame_id
      // is a transform name and must stay "down_cam_link_optical". Consumers that want
      // the verdict subscribe to the verdict topic.
      image_pub_->publish(*msg);
    }

    if (!report.usable_for_landing) {
      RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 1000,
        "downward frame rejected: %s (sharp %.4f, mean %.0f, structure %.2f)",
        report.reason(), report.sharpness, report.mean, report.structure_ratio);
    }
  }

  void check_staleness()
  {
    if (!have_frame_) {
      // No frame since startup. Do not claim the image is fine.
      publish(false, "no_frames");
      return;
    }
    const double age = now().seconds() - last_frame_s_;
    if (age > params_.max_age_s) {
      publish(false, "camera_stalled");
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
        "downward camera silent for %.2f s: landing must not proceed on a stale image",
        age);
    }
  }

  void publish(bool usable, const char * reason)
  {
    if (usable == last_usable_ && reason == last_reason_) {
      return;                      // no change: do not spam the latched topics
    }
    last_usable_ = usable;
    last_reason_ = reason;
    auto b = std_msgs::msg::Bool();
    b.data = usable;
    good_pub_->publish(b);
    auto r = std_msgs::msg::String();
    r.data = reason;
    reason_pub_->publish(r);
  }

  QualityParams params_{};
  ExposureLock lock_{};
  bool publish_image_{true};
  std::vector<uint8_t> gray_;
  bool have_frame_{false};
  double last_frame_s_{0.0};
  bool last_usable_{false};
  const char * last_reason_{""};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr good_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr reason_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr lock_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};

}  // namespace roxx_downward_cam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<roxx_downward_cam::DownwardCamNode>());
  rclcpp::shutdown();
  return 0;
}
