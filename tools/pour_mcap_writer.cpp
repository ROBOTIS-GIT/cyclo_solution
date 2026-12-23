#include "pour_mcap_writer.hpp"

#include <nlohmann/json.hpp>
#include <openssl/sha.h>
#include <rclcpp/serialization.hpp>
#include <rclcpp/time.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <std_msgs/msg/string.hpp>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace demo_1f {
namespace {
namespace fs = std::filesystem;
using Json = nlohmann::json;

// Keep the parameter names used by the replay validator. Joint data lives only in JointTrajectory.
Json metadata(const PourFixedTrajectory & fixed) {
  Json values = Json::object();
  for (const auto & p : fixed.to_parameters()) {
    const auto key = p.get_name().substr(sizeof("pour_fixed.") - 1);
    if (key == "joint_names" || key == "positions" || key == "velocities" ||
        key == "accelerations" || key == "time_from_start_ns") continue;
    switch (p.get_type()) {
      case rclcpp::ParameterType::PARAMETER_DOUBLE: values[key] = p.as_double(); break;
      case rclcpp::ParameterType::PARAMETER_INTEGER: values[key] = p.as_int(); break;
      case rclcpp::ParameterType::PARAMETER_STRING: values[key] = p.as_string(); break;
      case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY: values[key] = p.as_double_array(); break;
      case rclcpp::ParameterType::PARAMETER_STRING_ARRAY: values[key] = p.as_string_array(); break;
      default: throw std::invalid_argument("Unsupported MCAP parameter " + key);
    }
  }
  return values;
}

struct StagingDirectory {
  std::string path;
  explicit StagingDirectory(const std::string & target) : path(target + ".tmp.XXXXXX") {
    if (!mkdtemp(path.data())) throw std::runtime_error("Cannot stage MCAP for " + target);
  }
  ~StagingDirectory() {
    std::error_code ignored;
    fs::remove_all(path, ignored);
  }
};
} // namespace

void write_base_mcap(const std::string & path, const PourFixedTrajectory & fixed) {
  if (fs::path(path).extension() != ".mcap") throw std::invalid_argument("Expected .mcap save_path");
  auto params = metadata(fixed);
  auto trajectory = fixed.trajectory;
  trajectory.header.frame_id = fixed.frame;
  auto raw = std::make_shared<rclcpp::SerializedMessage>();
  rclcpp::Serialization<trajectory_msgs::msg::JointTrajectory> serializer;
  serializer.serialize_message(&trajectory, raw.get());
  const auto & bytes = raw->get_rcl_serialized_message();
  unsigned char digest[SHA256_DIGEST_LENGTH];
  if (!SHA256(bytes.buffer, bytes.buffer_length, digest)) throw std::runtime_error("SHA256 failed");
  std::ostringstream hash;
  for (auto byte : digest) hash << std::hex << std::setw(2) << std::setfill('0') << unsigned(byte);
  std_msgs::msg::String info;
  info.data = Json{{"parameters", params}, {"inputs_sha256", nullptr},
                   {"trajectory_sha256", hash.str()}}.dump();

  // rosbag2 creates a directory. Only replace the previous file after closing the new bag.
  StagingDirectory staging(path);
  rosbag2_storage::StorageOptions options;
  options.uri = staging.path + "/bag";
  options.storage_id = "mcap";
  rosbag2_cpp::Writer writer;
  writer.open(options);
  writer.write(info, "/motion/metadata", rclcpp::Time(1));
  writer.write(raw, "/motion/trajectory", "trajectory_msgs/msg/JointTrajectory", rclcpp::Time(2));
  writer.close();
  fs::rename(fs::path(options.uri) / "bag_0.mcap", path);
}
} // namespace demo_1f
