// Gazebo Harmonic (gz-transport13) sensor exporter for FAST-LIO ROS 1 input.
//
// This deliberately contains no ROS dependency: Gazebo Harmonic is on the
// Ubuntu 22.04 host while ROS 1 Noetic is in fastlio_dev. It sends a compact,
// length-delimited binary protocol over a TCP connection bound to loopback.
// gazebo_ros1_receiver.py is the matching ROS 1 endpoint.

#include <arpa/inet.h>
#include <csignal>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <errno.h>
#include <iostream>
#include <memory>
#include <mutex>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

#include <gz/msgs/clock.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

namespace {
constexpr uint8_t kProtocolVersion = 2;
constexpr uint8_t kClock = 1;
constexpr uint8_t kImu = 2;
constexpr uint8_t kLidar = 3;
constexpr uint8_t kGroundTruth = 4;
constexpr size_t kMaxPayloadBytes = 16U * 1024U * 1024U;

uint64_t hostToNetwork64(uint64_t value) {
  const uint32_t high = htonl(static_cast<uint32_t>(value >> 32U));
  const uint32_t low = htonl(static_cast<uint32_t>(value & 0xffffffffU));
  return (static_cast<uint64_t>(low) << 32U) | high;
}

void appendU16(std::vector<uint8_t> &out, uint16_t value) {
  value = htons(value);
  const auto *bytes = reinterpret_cast<const uint8_t *>(&value);
  out.insert(out.end(), bytes, bytes + sizeof(value));
}

void appendU32(std::vector<uint8_t> &out, uint32_t value) {
  value = htonl(value);
  const auto *bytes = reinterpret_cast<const uint8_t *>(&value);
  out.insert(out.end(), bytes, bytes + sizeof(value));
}

void appendI64(std::vector<uint8_t> &out, int64_t value) {
  const uint64_t network = hostToNetwork64(static_cast<uint64_t>(value));
  const auto *bytes = reinterpret_cast<const uint8_t *>(&network);
  out.insert(out.end(), bytes, bytes + sizeof(network));
}

void appendDouble(std::vector<uint8_t> &out, double value) {
  uint64_t bits = 0;
  static_assert(sizeof(bits) == sizeof(value), "double must be 64-bit");
  std::memcpy(&bits, &value, sizeof(bits));
  bits = hostToNetwork64(bits);
  const auto *bytes = reinterpret_cast<const uint8_t *>(&bits);
  out.insert(out.end(), bytes, bytes + sizeof(bits));
}

void appendFloat(std::vector<uint8_t> &out, float value) {
  uint32_t bits = 0;
  static_assert(sizeof(bits) == sizeof(value), "float must be 32-bit");
  std::memcpy(&bits, &value, sizeof(bits));
  appendU32(out, bits);
}

void appendString(std::vector<uint8_t> &out, const std::string &value) {
  if (value.size() > UINT16_MAX) {
    throw std::runtime_error("frame string exceeds protocol limit");
  }
  appendU16(out, static_cast<uint16_t>(value.size()));
  out.insert(out.end(), value.begin(), value.end());
}

class TcpWriter {
 public:
  TcpWriter(std::string host, uint16_t port) : host_(std::move(host)), port_(port) {}
  ~TcpWriter() { closeSocket(); }

  void send(uint8_t type, const std::vector<uint8_t> &payload) {
    if (payload.size() > kMaxPayloadBytes) {
      std::cerr << "dropping oversized payload: " << payload.size() << " bytes\n";
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!connectIfNeeded()) {
      return;
    }
    std::vector<uint8_t> frame;
    frame.reserve(12 + payload.size());
    frame.insert(frame.end(), {'F', 'L', 'I', 'O'});
    frame.push_back(kProtocolVersion);
    frame.push_back(type);
    appendU16(frame, 0);
    appendU32(frame, static_cast<uint32_t>(payload.size()));
    frame.insert(frame.end(), payload.begin(), payload.end());
    if (!sendAll(frame.data(), frame.size())) {
      std::cerr << "bridge TCP connection lost; waiting for receiver reconnect\n";
      closeSocket();
    }
  }

 private:
  bool connectIfNeeded() {
    if (fd_ >= 0) {
      return true;
    }
    fd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (fd_ < 0) {
      std::perror("socket");
      return false;
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port_);
    if (inet_pton(AF_INET, host_.c_str(), &address.sin_addr) != 1) {
      std::cerr << "invalid IPv4 receiver address: " << host_ << "\n";
      closeSocket();
      return false;
    }
    if (connect(fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0) {
      closeSocket();
      return false;
    }
    std::cerr << "connected to ROS 1 receiver at " << host_ << ':' << port_ << "\n";
    return true;
  }

  bool sendAll(const uint8_t *data, size_t remaining) {
    while (remaining > 0) {
      const ssize_t sent = ::send(fd_, data, remaining, MSG_NOSIGNAL);
      if (sent <= 0) {
        return false;
      }
      data += sent;
      remaining -= static_cast<size_t>(sent);
    }
    return true;
  }

  void closeSocket() {
    if (fd_ >= 0) {
      close(fd_);
      fd_ = -1;
    }
  }

  std::string host_;
  uint16_t port_;
  int fd_{-1};
  std::mutex mutex_;
};

std::vector<uint8_t> timestampPayload(int64_t sec, int32_t nsec) {
  std::vector<uint8_t> out;
  out.reserve(12);
  appendI64(out, sec);
  appendU32(out, static_cast<uint32_t>(nsec));
  return out;
}

class Exporter {
 public:
  Exporter(std::string host, uint16_t port, std::string model)
      : writer_(std::move(host), port), model_(std::move(model)) {}

  void clockCallback(const gz::msgs::Clock &message) {
    writer_.send(kClock, timestampPayload(message.sim().sec(), message.sim().nsec()));
    ++clock_count_;
  }

  void imuCallback(const gz::msgs::IMU &message) {
    std::vector<uint8_t> out = timestampPayload(message.header().stamp().sec(),
                                                message.header().stamp().nsec());
    appendString(out, "base_link");
    appendDouble(out, message.orientation().w());
    appendDouble(out, message.orientation().x());
    appendDouble(out, message.orientation().y());
    appendDouble(out, message.orientation().z());
    appendDouble(out, message.angular_velocity().x());
    appendDouble(out, message.angular_velocity().y());
    appendDouble(out, message.angular_velocity().z());
    appendDouble(out, message.linear_acceleration().x());
    appendDouble(out, message.linear_acceleration().y());
    appendDouble(out, message.linear_acceleration().z());
    writer_.send(kImu, out);
    ++imu_count_;
  }

  void lidarCallback(const gz::msgs::PointCloudPacked &message) {
    if (message.is_bigendian()) {
      std::cerr << "dropping unsupported big-endian PointCloudPacked message\n";
      return;
    }
    const auto findFloat32Offset = [&message](const char *name, bool required) {
      for (int index = 0; index < message.field_size(); ++index) {
        const auto &field = message.field(index);
        if (field.name() == name) {
          if (field.datatype() != gz::msgs::PointCloudPacked_Field_DataType_FLOAT32 || field.count() != 1) {
            throw std::runtime_error(std::string("unsupported PointCloudPacked field: ") + name);
          }
          return static_cast<int>(field.offset());
        }
      }
      return required ? -1 : -2;
    };
    const int x_offset = findFloat32Offset("x", true);
    const int y_offset = findFloat32Offset("y", true);
    const int z_offset = findFloat32Offset("z", true);
    const int intensity_offset = findFloat32Offset("intensity", false);
    if (x_offset < 0 || y_offset < 0 || z_offset < 0 || message.point_step() < sizeof(float)) {
      std::cerr << "dropping PointCloudPacked message without XYZ float32 fields\n";
      return;
    }
    const uint64_t point_count = static_cast<uint64_t>(message.width()) * message.height();
    if (point_count == 0 || point_count > 2U * 1024U * 1024U ||
        message.row_step() < message.width() * message.point_step() ||
        message.data().size() < static_cast<uint64_t>(message.row_step()) * message.height()) {
      std::cerr << "dropping malformed PointCloudPacked dimensions\n";
      return;
    }
    const auto validOffset = [&message](int offset) {
      return offset >= 0 && static_cast<uint64_t>(offset) + sizeof(float) <= message.point_step();
    };
    if (!validOffset(x_offset) || !validOffset(y_offset) || !validOffset(z_offset) ||
        (intensity_offset >= 0 && !validOffset(intensity_offset))) {
      std::cerr << "dropping PointCloudPacked message with invalid field offsets\n";
      return;
    }
    std::vector<uint8_t> out = timestampPayload(message.header().stamp().sec(),
                                                message.header().stamp().nsec());
    std::string frame_id{"fastlio_lidar_link"};
    for (int index = 0; index < message.header().data_size(); ++index) {
      const auto &entry = message.header().data(index);
      if (entry.key() == "frame_id" && entry.value_size() > 0) {
        frame_id = entry.value(0);
        break;
      }
    }
    appendString(out, frame_id);
    const size_t count_position = out.size();
    appendU32(out, 0);  // Backfilled after invalid returns are removed.
    out.reserve(out.size() + static_cast<size_t>(point_count) * 4U * sizeof(float));
    uint32_t valid_count = 0;
    for (uint32_t row = 0; row < message.height(); ++row) {
      const char *row_data = message.data().data() + static_cast<size_t>(row) * message.row_step();
      for (uint32_t column = 0; column < message.width(); ++column) {
        const char *point_data = row_data + static_cast<size_t>(column) * message.point_step();
        float x, y, z, intensity = 1.0F;
        std::memcpy(&x, point_data + x_offset, sizeof(float));
        std::memcpy(&y, point_data + y_offset, sizeof(float));
        std::memcpy(&z, point_data + z_offset, sizeof(float));
        if (intensity_offset >= 0) std::memcpy(&intensity, point_data + intensity_offset, sizeof(float));
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
        appendFloat(out, x);
        appendFloat(out, y);
        appendFloat(out, z);
        appendFloat(out, std::isfinite(intensity) ? intensity : 1.0F);
        ++valid_count;
      }
    }
    const uint32_t network_count = htonl(valid_count);
    std::memcpy(out.data() + count_position, &network_count, sizeof(network_count));
    writer_.send(kLidar, out);
    ++lidar_count_;
  }

  void poseCallback(const gz::msgs::Pose_V &message) {
    for (int index = 0; index < message.pose_size(); ++index) {
      const auto &pose = message.pose(index);
      if (pose.name() != model_) {
        continue;
      }
      std::vector<uint8_t> out = timestampPayload(message.header().stamp().sec(),
                                                  message.header().stamp().nsec());
      appendString(out, "gazebo_world");
      appendDouble(out, pose.position().x());
      appendDouble(out, pose.position().y());
      appendDouble(out, pose.position().z());
      appendDouble(out, pose.orientation().w());
      appendDouble(out, pose.orientation().x());
      appendDouble(out, pose.orientation().y());
      appendDouble(out, pose.orientation().z());
      writer_.send(kGroundTruth, out);
      ++ground_truth_count_;
      return;
    }
  }

 private:
  TcpWriter writer_;
  uint64_t clock_count_{0};
  uint64_t imu_count_{0};
  uint64_t lidar_count_{0};
  uint64_t ground_truth_count_{0};
  std::string model_;
};

struct Arguments {
  std::string world{"default"};
  std::string model{"x500_fastlio_0"};
  std::string receiver_host{"127.0.0.1"};
  uint16_t receiver_port{19090};
};

Arguments parseArguments(int argc, char **argv) {
  Arguments arguments;
  for (int index = 1; index < argc; ++index) {
    const std::string option(argv[index]);
    auto next = [&]() -> std::string {
      if (++index >= argc) {
        throw std::runtime_error("missing value for " + option);
      }
      return argv[index];
    };
    if (option == "--world") arguments.world = next();
    else if (option == "--model") arguments.model = next();
    else if (option == "--receiver-host") arguments.receiver_host = next();
    else if (option == "--receiver-port") arguments.receiver_port = static_cast<uint16_t>(std::stoul(next()));
    else if (option == "--help") {
      std::cout << "Usage: gz_sensor_exporter [--world default] [--model x500_fastlio_0] "
                   "[--receiver-host 127.0.0.1] [--receiver-port 19090]\n";
      std::exit(0);
    } else {
      throw std::runtime_error("unknown option: " + option);
    }
  }
  return arguments;
}
}  // namespace

int main(int argc, char **argv) {
  std::signal(SIGPIPE, SIG_IGN);
  try {
    const Arguments arguments = parseArguments(argc, argv);
    auto exporter = std::make_shared<Exporter>(arguments.receiver_host, arguments.receiver_port, arguments.model);
    gz::transport::Node node;
    const std::string base = "/world/" + arguments.world + "/model/" + arguments.model;
    const std::string imu_topic = base + "/link/base_link/sensor/imu_sensor/imu";
    const std::string lidar_topic = base + "/link/fastlio_lidar_link/sensor/fastlio_lidar/scan/points";
    const std::string pose_topic = "/world/" + arguments.world + "/pose/info";
    if (!node.Subscribe("/clock", &Exporter::clockCallback, exporter.get()) ||
        !node.Subscribe(imu_topic, &Exporter::imuCallback, exporter.get()) ||
        !node.Subscribe(lidar_topic, &Exporter::lidarCallback, exporter.get()) ||
        !node.Subscribe(pose_topic, &Exporter::poseCallback, exporter.get())) {
      std::cerr << "failed to subscribe to one or more Gazebo topics\n";
      return 1;
    }
    std::cout << "subscribed to:\n  /clock\n  " << imu_topic << "\n  " << lidar_topic << "\n  " << pose_topic
              << "\nexporting only to IPv4 " << arguments.receiver_host << ':' << arguments.receiver_port << "\n";
    std::cout << "press Ctrl+C to stop\n";
    while (true) pause();
  } catch (const std::exception &error) {
    std::cerr << "gz_sensor_exporter: " << error.what() << '\n';
    return 2;
  }
}
