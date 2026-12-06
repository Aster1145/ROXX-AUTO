// roxx_drivers/roxx_rplidar_driver/rplidar_node.cpp
//
// Owns the RPLIDAR C1 serial port and publishes two scans:
//
//   /roxx/lidar/scan_raw       exactly what the sensor said, unfiltered
//   /roxx/lidar/scan_filtered  canonical 1-degree grid, self-filtered, de-speckled
//
// WHY BOTH ARE PUBLISHED
// ----------------------
// The filtered scan is what everything consumes. The raw scan is what you need at
// 01:00 when the map is wrong and you have to decide whether the problem is the
// sensor, the filter, or the mapper. Republishing raw costs ~1 MB/min on a wired link
// and saves hours.
//
// WHY NOT use the upstream `rplidar_ros` package
// ---------------------------------------------
// It is a fine package and this node is not a reimplementation of the driver: it opens
// the port the same way. What it adds is the filter chain in the same process, so the
// published scan is already canonical when the grid extractor sees it. Using
// `rplidar_ros` plus a separate filter node would put another DDS hop and another
// 200 ms of latency between the spin and the consumer, and the grid extractor is
// gated on scan *age*.
//
// The serial protocol itself (0xA5 0x5A request, 5-byte measurement nodes with a
// 2-bit start/quality field) is implemented below, because the alternative -- linking
// libsl_lidar_sdk -- is a cross-compiled C library dependency that has to be rebuilt on
// every Pi image. The protocol is a page long and stable since 2013.

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "std_msgs/msg/float32.hpp"

#include "normalize_scan.cpp"
#include "scan_filter.cpp"

namespace roxx_rplidar
{

/// Minimal RPLIDAR A-series serial client.
class RplidarSerial
{
public:
  explicit RplidarSerial(const std::string & port) : port_(port) {}

  ~RplidarSerial() {close();}

  bool open()
  {
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      return false;
    }
    struct termios tio {};
    if (tcgetattr(fd_, &tio) != 0) {
      close();
      return false;
    }
    // The C1 talks the high-speed protocol at 460800; at 115200 a 10 Hz scan of 500
    // beams does not fit in the wire time and every second revolution is truncated.
    cfsetispeed(&tio, B460800);
    cfsetospeed(&tio, B460800);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~PARENB;
    tio.c_cflag &= ~CSTOPB;
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;
    tio.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tio.c_iflag &= ~(IXON | IXOFF | IXANY);
    tio.c_oflag &= ~OPOST;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    return tcsetattr(fd_, TCSANOW, &tio) == 0;
  }

  void close()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool is_open() const {return fd_ >= 0;}

  void write_bytes(const uint8_t * b, std::size_t n)
  {
    if (fd_ < 0) {
      return;
    }
    const auto * p = reinterpret_cast<const char *>(b);
    std::size_t sent = 0;
    while (sent < n) {
      const ssize_t w = ::write(fd_, p + sent, n - sent);
      if (w <= 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
      sent += static_cast<std::size_t>(w);
    }
    tcdrain(fd_);
  }

  /// Read up to n bytes, returning how many arrived (0 on timeout).
  std::size_t read_bytes(uint8_t * b, std::size_t n, int timeout_ms)
  {
    if (fd_ < 0) {
      return 0;
    }
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(timeout_ms);
    std::size_t got = 0;
    while (got < n && std::chrono::steady_clock::now() < deadline) {
      const ssize_t r = ::read(fd_, b + got, n - got);
      if (r > 0) {
        got += static_cast<std::size_t>(r);
      } else {
        std::this_thread::sleep_for(std::chrono::microseconds(200));
      }
    }
    return got;
  }

  /// Discard any buffered bytes (used before a command, so a stale frame from the
  /// previous mode is not parsed as the response to this one).
  void flush_input()
  {
    if (fd_ < 0) {
      return;
    }
    std::array<uint8_t, 256> junk{};
    while (::read(fd_, junk.data(), junk.size()) > 0) {
    }
  }

  // ---- commands ---------------------------------------------------------
  bool stop()
  {
    const uint8_t cmd = 0x25;
    write_bytes(&cmd, 1);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    return true;
  }

  bool start_scan()
  {
    const uint8_t cmd = 0x20;
    write_bytes(&cmd, 1);
    return true;
  }

  bool set_motor_pwm(uint16_t pwm)
  {
    // The C1 spins at its own nominal 10 Hz under the high-speed protocol and does not
    // accept the A1's motor-PWM command (0xF0). Sending it is silently ignored by the
    // firmware, which is worse than not sending it: it looks like the speed was set.
    // Kept as a no-op so the call site reads the same; `pwm` is logged, not obeyed.
    (void)pwm;
    return true;
  }

  bool get_info(uint8_t * model, uint16_t * firmware)
  {
    flush_input();
    const uint8_t cmd = 0x50;
    write_bytes(&cmd, 1);
    uint8_t resp[7] = {0};
    if (read_bytes(resp, 7, 500) != 7) {
      return false;
    }
    // 0xA5 0x5A len(14) model fw_lo fw_hi hw
    if (resp[0] != 0xA5 || resp[1] != 0x5A) {
      return false;
    }
    if (model) {
      *model = resp[3];
    }
    if (firmware) {
      *firmware = static_cast<uint16_t>(resp[4] | (resp[5] << 8));
    }
    return true;
  }

private:
  std::string port_;
  int fd_{-1};
};

/// One revolution, decoded.
struct RawScan
{
  std::vector<float> ranges;     ///< metres, +inf for invalid
  std::vector<float> angles;     ///< radians, input frame
  double start_angle{0.0};
  bool complete{false};
};

class RplidarNode : public rclcpp::Node
{
public:
  RplidarNode()
  : rclcpp::Node("roxx_rplidar")
  {
    port_ = declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
    motor_pwm_ = static_cast<uint16_t>(declare_parameter<int>("motor_pwm", 512));
    scan_rate_hz_ = declare_parameter<double>("scan_rate_hz", 10.0);
    if (!(scan_rate_hz_ > 0.0)) {
      throw std::invalid_argument("scan_rate_hz must be positive");
    }
    frame_id_ = declare_parameter<std::string>("frame_id", "rplidar_link");
    filter_.self_filter_radius_m = declare_parameter<double>("self_filter_radius_m", 0.30);
    filter_.max_useful_range_m = declare_parameter<double>("max_useful_range_m", 8.0);
    filter_.median_window = declare_parameter<int>("median_window", 3);
    filter_.neighbor_jump_m = declare_parameter<double>("neighbor_jump_m", 0.20);
    filter_.max_yaw_rate_rad_s = declare_parameter<double>("max_yaw_rate_rad_s", 0.35);
    min_confidence_ = declare_parameter<double>("min_confidence", 0.35);
    publish_raw_ = declare_parameter<bool>("publish_raw", true);

    const auto sensor_qos = rclcpp::SensorDataQoS();
    raw_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
      "/roxx/lidar/scan_raw", publish_raw_ ? sensor_qos : rclcpp::QoS(1));
    filtered_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
      "/roxx/lidar/scan_filtered", sensor_qos);
    // Quality + smeared flag as separate topics, so a consumer that only cares about
    // "may I use this scan" does not have to parse a LaserScan.
    quality_pub_ = create_publisher<std_msgs::msg::Float32>("/roxx/lidar/quality", 10);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10);

    serial_ = std::make_unique<RplidarSerial>(port_);
    if (!serial_->open()) {
      RCLCPP_ERROR(get_logger(),
        "cannot open %s -- publishing nothing. Check the udev rule and the USB cable.",
        port_.c_str());
      publish_diagnostic(diagnostic_msgs::msg::DiagnosticStatus::ERROR,
        "serial port open failed");
      return;
    }
    uint8_t model = 0;
    uint16_t fw = 0;
    if (serial_->get_info(&model, &fw)) {
      RCLCPP_INFO(get_logger(), "RPLIDAR model %u firmware %u on %s",
        model, fw, port_.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "RPLIDAR did not answer GET_INFO; continuing anyway");
    }
    serial_->set_motor_pwm(motor_pwm_);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    serial_->start_scan();
    publish_diagnostic(diagnostic_msgs::msg::DiagnosticStatus::OK, "spinning");

    running_ = true;
    reader_ = std::thread([this] {read_loop();});
  }

  ~RplidarNode() override
  {
    running_ = false;
    if (reader_.joinable()) {
      reader_.join();
    }
    if (serial_) {
      serial_->stop();
      serial_->close();
    }
  }

private:
  // ------------------------------------------------------------------ reader
  void read_loop()
  {
    RawScan scan;
    uint8_t buf[5];

    // One revolution: valid once the start-angle bit flips, which the protocol
    // signals in bit 0 of the high byte.
    while (running_ && rclcpp::ok()) {
      if (serial_->read_bytes(buf, 5, 100) != 5) {
        continue;
      }
      // Measurement node layout:
      //   byte 0:  bit0 = S (start), bits 1-2 = !S, bits 3-7 = quality[4:2]
      //   byte 1:  bit0-1 = quality[1:0], bits 2-7 = angle[6:1]
      //   byte 2:  angle[0] in bit 7, checksum in bits 0-6 ... and the distance
      // For A1: [S|!S|Q2|A6:1][Q1:0|A0][C][d_lo][d_hi]
      const uint8_t q = static_cast<uint8_t>((buf[0] >> 2) | (buf[1] >> 1 & 0x03));
      const uint16_t angle_raw = static_cast<uint16_t>(
        ((buf[1] >> 2) << 8) | buf[2]);
      const double angle_deg = static_cast<double>(angle_raw) / 64.0;
      const uint16_t dist_q = static_cast<uint16_t>(buf[3] | (buf[4] << 8));

      const bool start = (buf[0] & 0x01) != 0;

      // Quality 0 means the return was below the sensor's own threshold. Keep it as
      // inf rather than 0 -- a zero would put a wall on the drone.
      const float range = (q == 0 || dist_q == 0) ?
        std::numeric_limits<float>::infinity() : static_cast<float>(dist_q) / 1000.0f;

      const double ang = angle_deg * M_PI / 180.0;

      if (start && !scan.ranges.empty()) {
        finish_and_publish(scan);
        scan = RawScan{};
      }
      if (scan.ranges.empty()) {
        scan.start_angle = ang;
      }
      scan.ranges.push_back(range);
      scan.angles.push_back(ang);
    }
  }

  void finish_and_publish(RawScan & scan)
  {
    if (scan.ranges.size() < 50) {
      return;                          // a partial revolution is not a scan
    }
    const auto stamp = now();

    // ---- raw -----------------------------------------------------------
    if (publish_raw_) {
      sensor_msgs::msg::LaserScan raw_msg;
      fill_header(raw_msg, stamp);
      raw_msg.angle_min = static_cast<float>(scan.angles.front());
      raw_msg.angle_max = static_cast<float>(scan.angles.back());
      raw_msg.angle_increment = static_cast<float>(
        std::max(1e-6, (scan.angles.back() - scan.angles.front()) /
        static_cast<double>(scan.angles.size() - 1)));
      raw_msg.time_increment = 0.0f;
      raw_msg.scan_time = scan_period_s();
      raw_msg.range_min = 0.05f;
      raw_msg.range_max = 12.0f;
      raw_msg.ranges = scan.ranges;
      raw_pub_->publish(raw_msg);
    }

    // ---- filter + normalize --------------------------------------------
    std::vector<float> filtered = scan.ranges;
    const auto quality = filter_scan(filtered, filter_, 0.0);

    const double inc = (scan.angles.size() > 1) ?
      (scan.angles.back() - scan.angles.front()) /
      static_cast<double>(scan.angles.size() - 1) : 0.017;
    std::vector<float> canonical = resample(filtered, scan.angles.front(), inc);
    remove_impossible_beams(canonical);

    sensor_msgs::msg::LaserScan out;
    fill_header(out, stamp);
    const auto g = canonical_geometry();
    out.angle_min = static_cast<float>(g.angle_min);
    out.angle_max = static_cast<float>(g.angle_max);
    out.angle_increment = static_cast<float>(g.angle_increment);
    // A LaserScan's time_increment is the interval between two beams in this message,
    // so it is the revolution period divided by the beam count -- using the beam count
    // of the *output* grid, not the sensor's.
    out.time_increment = static_cast<float>(scan_period_s() / static_cast<double>(canonical.size()));
    out.scan_time = scan_period_s();
    out.range_min = 0.05f;
    out.range_max = 12.0f;
    out.ranges = canonical;
    filtered_pub_->publish(out);

    std_msgs::msg::Float32 qmsg;
    qmsg.data = static_cast<float>(quality.confidence);
    quality_pub_->publish(qmsg);

    good_scans_ += usable_for_mapping(quality, min_confidence_) ? 1 : 0;
    if (++total_scans_ % 100 == 0) {          // every ~10 s at 10 Hz
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 12000,
        "scan %zu: %d/%d beams valid (%.0f%%), %d speckle removed, %.0f%% usable",
        total_scans_, quality.valid_beams, quality.total_beams,
        quality.confidence * 100.0, quality.rejected_speckle,
        100.0 * static_cast<double>(good_scans_) / static_cast<double>(total_scans_));
    }
  }

  void fill_header(sensor_msgs::msg::LaserScan & m, const rclcpp::Time & stamp)
  {
    m.header.stamp = stamp;
    m.header.frame_id = frame_id_;
  }

  void publish_diagnostic(uint8_t level, const std::string & message)
  {
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.level = level;
    st.name = "roxx_rplidar: " + port_;
    st.message = message;
    st.hardware_id = "RPLIDAR C1";
    arr.status.push_back(st);
    diag_pub_->publish(arr);
  }

  std::string port_;
  std::string frame_id_;
  uint16_t motor_pwm_{512};
  double scan_rate_hz_{10.0};

  /// Revolution period. The C1 is a fixed-rate device: the period is a sensor property,
  /// not something this node derives from an observed beam count, because a dropped
  /// half-revolution would then halve the reported scan_time instead of showing up as a
  /// hole in the data.
  double scan_period_s() const { return 1.0 / scan_rate_hz_; }
  ScanFilterParams filter_;
  double min_confidence_{0.35};
  bool publish_raw_{true};

  std::unique_ptr<RplidarSerial> serial_;
  std::thread reader_;
  std::atomic<bool> running_{false};
  std::size_t total_scans_{0};
  std::size_t good_scans_{0};

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr raw_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr filtered_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr quality_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
};

}  // namespace roxx_rplidar

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<roxx_rplidar::RplidarNode>());
  rclcpp::shutdown();
  return 0;
}
