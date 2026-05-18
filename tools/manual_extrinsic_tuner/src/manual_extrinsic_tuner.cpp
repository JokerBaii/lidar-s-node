#include <opencv2/core.hpp>
#include <opencv2/flann.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMainlineVoxelSize = 0.08;
constexpr double kNnThresholdM = 0.10;
constexpr double kAstraHfovDeg = 58.4;
constexpr double kAstraVfovDeg = 45.5;

using Point = cv::Point3d;

struct Config {
  std::string lidar_pcd = "data/pcd/livox_raw_single_frame_20260512_124617.pcd";
  std::string depth_npy = "data/pcd/depth_20260510_125751.npy";
  std::string intrinsics_ply;
  std::string output_yaml = "data/fused/camera_to_livox_manual.yaml";
  bool use_intrinsics_ply = false;
  bool intrinsics_override = false;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  double depth_scale = 0.001;
  double camera_min_depth = 0.6;
  double camera_max_depth = 8.0;
  double lidar_min_range = 0.1;
  double lidar_max_range = 120.0;
  double roi_margin_m = 1.0;
  double icp_voxel_size = 0.12;
  double icp_max_correspondence = 0.6;
  int icp_iterations = 40;
  int icp_min_correspondences = 50;
  int max_display_points = 60000;
  bool evaluate_once = false;
};

struct Pose {
  double tx = 0.0;
  double ty = 0.0;
  double tz = 0.0;
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
};

struct Intrinsics {
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  std::string source;
};

struct DepthImage {
  int width = 0;
  int height = 0;
  std::vector<std::uint16_t> data;
};

struct Metrics {
  bool valid = false;
  double median_nn = 0.0;
  double p90_nn = 0.0;
  double within_10cm_percent = 0.0;
  int shared_voxels = 0;
  int source_points = 0;
  int target_roi_points = 0;
};

struct Slider {
  std::string name;
  double min_value = 0.0;
  double max_value = 1.0;
  double step = 0.01;
  double value = 0.0;
  bool angle = false;
  cv::Rect track;
  cv::Rect row;
};

struct Button {
  std::string label;
  cv::Rect rect;
};

struct Bounds2d {
  double min_a = 0.0;
  double max_a = 1.0;
  double min_b = 0.0;
  double max_b = 1.0;
};

struct VoxelKey {
  std::int64_t x = 0;
  std::int64_t y = 0;
  std::int64_t z = 0;

  bool operator==(const VoxelKey & other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey & key) const {
    const auto hx = std::hash<std::int64_t>{}(key.x);
    const auto hy = std::hash<std::int64_t>{}(key.y);
    const auto hz = std::hash<std::int64_t>{}(key.z);
    return hx ^ (hy + 0x9e3779b97f4a7c15ULL + (hx << 6U) + (hx >> 2U)) ^
           (hz + 0x9e3779b97f4a7c15ULL + (hy << 6U) + (hy >> 2U));
  }
};

struct Accumulator {
  cv::Vec3d sum = {0.0, 0.0, 0.0};
  int count = 0;
};

double degToRad(double deg) { return deg * kPi / 180.0; }

double radToDeg(double rad) { return rad * 180.0 / kPi; }

double clamp(double value, double min_value, double max_value) {
  return std::max(min_value, std::min(max_value, value));
}

std::string trim(const std::string & input) {
  const auto first = input.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = input.find_last_not_of(" \t\r\n");
  return input.substr(first, last - first + 1U);
}

std::vector<std::string> splitWords(const std::string & line) {
  std::istringstream stream(line);
  std::vector<std::string> words;
  std::string word;
  while (stream >> word) {
    words.push_back(word);
  }
  return words;
}

void printUsage(const char * argv0) {
  std::cout
    << "Usage: " << argv0 << " [options]\n\n"
    << "Options:\n"
    << "  --lidar-pcd PATH              Input Livox PCD\n"
    << "  --depth-npy PATH              Input raw uint16 depth NPY\n"
    << "  --intrinsics-ply PATH         Optional explicit depth PLY used only to fit intrinsics\n"
    << "  --no-intrinsics-ply           Ignore --intrinsics-ply and use fx/fy/cx/cy or FOV fallback\n"
    << "  --camera-ply PATH             Deprecated alias for --intrinsics-ply\n"
    << "  --output-yaml PATH            Saved manual extrinsic YAML\n"
    << "  --fx/--fy/--cx/--cy VALUE     Override depth camera intrinsics\n"
    << "  --depth-scale VALUE           Default 0.001 for uint16 millimeters\n"
    << "  --camera-min-depth M          Default 0.6\n"
    << "  --camera-max-depth M          Default 8.0\n"
    << "  --lidar-min-range M           Default 0.1\n"
    << "  --lidar-max-range M           Default 120.0\n"
    << "  --roi-margin-m M              Default 1.0\n"
    << "  --icp-voxel-size M            Default 0.12\n"
    << "  --icp-max-correspondence M    Default 0.6\n"
    << "  --icp-iterations N            Default 40\n"
    << "  --icp-min-correspondences N   Default 50\n"
    << "  --max-display-points N        Default 60000\n"
    << "  --tx/--ty/--tz M              Initial translation in meters\n"
    << "  --roll/--pitch/--yaw DEG      Initial rotation in degrees\n"
    << "  --evaluate-once               Compute initial metrics and exit without GUI\n"
    << "  --help                        Show this help\n";
}

double parseDouble(const std::string & value, const std::string & option) {
  try {
    return std::stod(value);
  } catch (const std::exception &) {
    throw std::runtime_error("invalid numeric value for " + option + ": " + value);
  }
}

int parseInt(const std::string & value, const std::string & option) {
  try {
    return std::stoi(value);
  } catch (const std::exception &) {
    throw std::runtime_error("invalid integer value for " + option + ": " + value);
  }
}

bool parseArgs(int argc, char ** argv, Config & cfg, Pose & initial_pose) {
  for (int i = 1; i < argc; ++i) {
    const std::string option = argv[i];
    auto requireValue = [&](const std::string & name) -> std::string {
      if (i + 1 >= argc) {
        throw std::runtime_error("missing value for " + name);
      }
      return argv[++i];
    };

    if (option == "--help" || option == "-h") {
      printUsage(argv[0]);
      return false;
    } else if (option == "--lidar-pcd") {
      cfg.lidar_pcd = requireValue(option);
    } else if (option == "--depth-npy") {
      cfg.depth_npy = requireValue(option);
    } else if (option == "--intrinsics-ply") {
      cfg.intrinsics_ply = requireValue(option);
      cfg.use_intrinsics_ply = true;
    } else if (option == "--no-intrinsics-ply") {
      cfg.use_intrinsics_ply = false;
    } else if (option == "--camera-ply") {
      cfg.intrinsics_ply = requireValue(option);
      cfg.use_intrinsics_ply = true;
    } else if (option == "--output-yaml") {
      cfg.output_yaml = requireValue(option);
    } else if (option == "--fx") {
      cfg.fx = parseDouble(requireValue(option), option);
      cfg.intrinsics_override = true;
    } else if (option == "--fy") {
      cfg.fy = parseDouble(requireValue(option), option);
      cfg.intrinsics_override = true;
    } else if (option == "--cx") {
      cfg.cx = parseDouble(requireValue(option), option);
      cfg.intrinsics_override = true;
    } else if (option == "--cy") {
      cfg.cy = parseDouble(requireValue(option), option);
      cfg.intrinsics_override = true;
    } else if (option == "--depth-scale") {
      cfg.depth_scale = parseDouble(requireValue(option), option);
    } else if (option == "--camera-min-depth") {
      cfg.camera_min_depth = parseDouble(requireValue(option), option);
    } else if (option == "--camera-max-depth") {
      cfg.camera_max_depth = parseDouble(requireValue(option), option);
    } else if (option == "--lidar-min-range") {
      cfg.lidar_min_range = parseDouble(requireValue(option), option);
    } else if (option == "--lidar-max-range") {
      cfg.lidar_max_range = parseDouble(requireValue(option), option);
    } else if (option == "--roi-margin-m") {
      cfg.roi_margin_m = parseDouble(requireValue(option), option);
    } else if (option == "--icp-voxel-size") {
      cfg.icp_voxel_size = parseDouble(requireValue(option), option);
    } else if (option == "--icp-max-correspondence") {
      cfg.icp_max_correspondence = parseDouble(requireValue(option), option);
    } else if (option == "--icp-iterations") {
      cfg.icp_iterations = parseInt(requireValue(option), option);
    } else if (option == "--icp-min-correspondences") {
      cfg.icp_min_correspondences = parseInt(requireValue(option), option);
    } else if (option == "--max-display-points") {
      cfg.max_display_points = parseInt(requireValue(option), option);
    } else if (option == "--tx") {
      initial_pose.tx = parseDouble(requireValue(option), option);
    } else if (option == "--ty") {
      initial_pose.ty = parseDouble(requireValue(option), option);
    } else if (option == "--tz") {
      initial_pose.tz = parseDouble(requireValue(option), option);
    } else if (option == "--roll") {
      initial_pose.roll = degToRad(parseDouble(requireValue(option), option));
    } else if (option == "--pitch") {
      initial_pose.pitch = degToRad(parseDouble(requireValue(option), option));
    } else if (option == "--yaw") {
      initial_pose.yaw = degToRad(parseDouble(requireValue(option), option));
    } else if (option == "--evaluate-once") {
      cfg.evaluate_once = true;
    } else {
      throw std::runtime_error("unknown option: " + option);
    }
  }
  return true;
}

std::vector<Point> loadAsciiPlyXyz(const std::string & path) {
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("failed to open PLY: " + path);
  }

  std::string line;
  int vertex_count = -1;
  std::vector<std::string> properties;
  bool in_vertex_properties = false;
  while (std::getline(in, line)) {
    line = trim(line);
    if (line == "end_header") {
      break;
    }
    const auto words = splitWords(line);
    if (words.size() >= 3 && words[0] == "element" && words[1] == "vertex") {
      vertex_count = parseInt(words[2], "element vertex");
      in_vertex_properties = true;
    } else if (words.size() >= 3 && words[0] == "element") {
      in_vertex_properties = false;
    } else if (in_vertex_properties && words.size() >= 3 && words[0] == "property") {
      properties.push_back(words.back());
    }
  }

  if (vertex_count < 0) {
    throw std::runtime_error("PLY has no vertex count: " + path);
  }
  const auto findProperty = [&](const std::string & name) -> int {
    const auto iter = std::find(properties.begin(), properties.end(), name);
    if (iter == properties.end()) {
      throw std::runtime_error("PLY missing property '" + name + "': " + path);
    }
    return static_cast<int>(std::distance(properties.begin(), iter));
  };
  const int x_index = findProperty("x");
  const int y_index = findProperty("y");
  const int z_index = findProperty("z");

  std::vector<Point> points;
  points.reserve(static_cast<std::size_t>(vertex_count));
  for (int i = 0; i < vertex_count && std::getline(in, line); ++i) {
    const auto words = splitWords(line);
    if (static_cast<int>(words.size()) <= std::max({x_index, y_index, z_index})) {
      continue;
    }
    const double x = parseDouble(words[x_index], "ply x");
    const double y = parseDouble(words[y_index], "ply y");
    const double z = parseDouble(words[z_index], "ply z");
    if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
      points.emplace_back(x, y, z);
    }
  }
  return points;
}

std::string readLittleEndianStringLength(std::ifstream & in, int major_version) {
  if (major_version <= 1) {
    std::uint16_t length = 0U;
    in.read(reinterpret_cast<char *>(&length), sizeof(length));
    return std::string(length, '\0');
  }
  std::uint32_t length = 0U;
  in.read(reinterpret_cast<char *>(&length), sizeof(length));
  return std::string(length, '\0');
}

DepthImage loadUint16Npy(const std::string & path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("failed to open depth NPY: " + path);
  }

  char magic[6] = {};
  in.read(magic, sizeof(magic));
  if (std::memcmp(magic, "\x93NUMPY", sizeof(magic)) != 0) {
    throw std::runtime_error("not a NPY file: " + path);
  }
  unsigned char version[2] = {};
  in.read(reinterpret_cast<char *>(version), sizeof(version));
  std::string header = readLittleEndianStringLength(in, static_cast<int>(version[0]));
  in.read(header.data(), static_cast<std::streamsize>(header.size()));
  if (!in) {
    throw std::runtime_error("failed to read NPY header: " + path);
  }

  if (header.find("'descr': '<u2'") == std::string::npos &&
      header.find("\"descr\": \"<u2\"") == std::string::npos &&
      header.find("'descr': '|u2'") == std::string::npos &&
      header.find("\"descr\": \"|u2\"") == std::string::npos) {
    throw std::runtime_error("depth NPY must be uint16 little-endian: " + path);
  }
  if (header.find("True") != std::string::npos) {
    throw std::runtime_error("Fortran-order NPY is not supported: " + path);
  }

  const auto shape_pos = header.find("shape");
  const auto open = header.find('(', shape_pos);
  const auto comma = header.find(',', open);
  const auto close = header.find(')', comma);
  if (shape_pos == std::string::npos || open == std::string::npos ||
      comma == std::string::npos || close == std::string::npos) {
    throw std::runtime_error("NPY shape must be 2D: " + path);
  }
  const int height = parseInt(trim(header.substr(open + 1U, comma - open - 1U)), "NPY height");
  const int width = parseInt(trim(header.substr(comma + 1U, close - comma - 1U)), "NPY width");
  if (width <= 0 || height <= 0) {
    throw std::runtime_error("invalid NPY shape in " + path);
  }

  DepthImage image;
  image.width = width;
  image.height = height;
  image.data.resize(static_cast<std::size_t>(width * height));
  in.read(reinterpret_cast<char *>(image.data.data()),
    static_cast<std::streamsize>(image.data.size() * sizeof(std::uint16_t)));
  if (static_cast<std::size_t>(in.gcount()) != image.data.size() * sizeof(std::uint16_t)) {
    throw std::runtime_error("depth NPY payload is shorter than expected: " + path);
  }
  return image;
}

Intrinsics intrinsicsFromFov(int width, int height) {
  Intrinsics intrinsics;
  intrinsics.fx = (static_cast<double>(width) / 2.0) / std::tan(degToRad(kAstraHfovDeg) / 2.0);
  intrinsics.fy = (static_cast<double>(height) / 2.0) / std::tan(degToRad(kAstraVfovDeg) / 2.0);
  intrinsics.cx = (static_cast<double>(width) - 1.0) / 2.0;
  intrinsics.cy = (static_cast<double>(height) - 1.0) / 2.0;
  intrinsics.source = "fov_fallback_astra_pro_plus";
  return intrinsics;
}

std::optional<Intrinsics> fitIntrinsicsFromDepthPly(
  const DepthImage & depth,
  double depth_scale,
  const std::string & ply_path)
{
  std::ifstream test(ply_path);
  if (!test) {
    return std::nullopt;
  }
  test.close();

  const auto ply_points = loadAsciiPlyXyz(ply_path);
  std::vector<std::pair<int, int>> valid_pixels;
  valid_pixels.reserve(depth.data.size());
  for (int v = 0; v < depth.height; ++v) {
    for (int u = 0; u < depth.width; ++u) {
      const auto raw = depth.data[static_cast<std::size_t>(v * depth.width + u)];
      if (raw > 0U) {
        valid_pixels.emplace_back(u, v);
      }
    }
  }
  if (ply_points.size() != valid_pixels.size() || ply_points.size() < 100U) {
    return std::nullopt;
  }

  double max_z_error = 0.0;
  for (std::size_t i = 0; i < ply_points.size(); ++i) {
    const auto [u, v] = valid_pixels[i];
    const double z = static_cast<double>(depth.data[static_cast<std::size_t>(v * depth.width + u)]) *
                     depth_scale;
    max_z_error = std::max(max_z_error, std::abs(z - ply_points[i].z));
  }
  if (!std::isfinite(max_z_error) || max_z_error > 1.0e-4) {
    return std::nullopt;
  }

  double sum_u = 0.0;
  double sum_v = 0.0;
  double sum_u2 = 0.0;
  double sum_v2 = 0.0;
  double sum_sx = 0.0;
  double sum_sy = 0.0;
  double sum_u_sx = 0.0;
  double sum_v_sy = 0.0;
  double count = 0.0;
  for (std::size_t i = 0; i < ply_points.size(); ++i) {
    if (!std::isfinite(ply_points[i].x) || !std::isfinite(ply_points[i].y) ||
        !std::isfinite(ply_points[i].z) || ply_points[i].z <= 0.0) {
      continue;
    }
    const auto [u_int, v_int] = valid_pixels[i];
    const double u = static_cast<double>(u_int);
    const double v = static_cast<double>(v_int);
    const double sx = ply_points[i].x / ply_points[i].z;
    const double sy = ply_points[i].y / ply_points[i].z;
    sum_u += u;
    sum_v += v;
    sum_u2 += u * u;
    sum_v2 += v * v;
    sum_sx += sx;
    sum_sy += sy;
    sum_u_sx += u * sx;
    sum_v_sy += v * sy;
    count += 1.0;
  }
  if (count < 100.0) {
    return std::nullopt;
  }

  const double denom_u = count * sum_u2 - sum_u * sum_u;
  const double denom_v = count * sum_v2 - sum_v * sum_v;
  if (std::abs(denom_u) < 1.0e-12 || std::abs(denom_v) < 1.0e-12) {
    return std::nullopt;
  }
  const double ax = (count * sum_u_sx - sum_u * sum_sx) / denom_u;
  const double bx = (sum_sx - ax * sum_u) / count;
  const double ay = (count * sum_v_sy - sum_v * sum_sy) / denom_v;
  const double by = (sum_sy - ay * sum_v) / count;
  if (std::abs(ax) < 1.0e-12 || std::abs(ay) < 1.0e-12) {
    return std::nullopt;
  }

  Intrinsics intrinsics;
  intrinsics.fx = 1.0 / ax;
  intrinsics.fy = 1.0 / ay;
  intrinsics.cx = -bx / ax;
  intrinsics.cy = -by / ay;
  intrinsics.source = "fit_from_" + ply_path;
  return intrinsics;
}

Intrinsics resolveIntrinsics(const Config & cfg, const DepthImage & depth) {
  if (cfg.intrinsics_override) {
    if (cfg.fx <= 0.0 || cfg.fy <= 0.0) {
      throw std::runtime_error("--fx and --fy must be positive when overriding intrinsics");
    }
    Intrinsics intrinsics;
    intrinsics.fx = cfg.fx;
    intrinsics.fy = cfg.fy;
    intrinsics.cx = cfg.cx;
    intrinsics.cy = cfg.cy;
    intrinsics.source = "cli_override";
    return intrinsics;
  }
  if (cfg.use_intrinsics_ply) {
    if (const auto fitted = fitIntrinsicsFromDepthPly(depth, cfg.depth_scale, cfg.intrinsics_ply)) {
      return *fitted;
    }
  }
  return intrinsicsFromFov(depth.width, depth.height);
}

std::vector<Point> depthImageToCameraCloud(
  const DepthImage & depth,
  const Intrinsics & intrinsics,
  double depth_scale,
  double min_depth,
  double max_depth)
{
  std::vector<Point> points;
  points.reserve(depth.data.size());
  for (int v = 0; v < depth.height; ++v) {
    for (int u = 0; u < depth.width; ++u) {
      const auto raw = depth.data[static_cast<std::size_t>(v * depth.width + u)];
      if (raw == 0U) {
        continue;
      }
      const double z = static_cast<double>(raw) * depth_scale;
      if (!std::isfinite(z) || z < min_depth || z > max_depth) {
        continue;
      }
      const double x = (static_cast<double>(u) - intrinsics.cx) * z / intrinsics.fx;
      const double y = (static_cast<double>(v) - intrinsics.cy) * z / intrinsics.fy;
      points.emplace_back(x, y, z);
    }
  }
  return points;
}

struct PcdField {
  std::string name;
  int size = 0;
  std::string type;
  int count = 1;
  int offset = 0;
};

std::vector<Point> loadPcdXyz(const std::string & path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("failed to open PCD: " + path);
  }

  std::map<std::string, std::vector<std::string>> header;
  std::string line;
  std::streampos payload_pos = 0;
  while (std::getline(in, line)) {
    const auto words = splitWords(line);
    if (words.empty() || words[0].empty() || words[0][0] == '#') {
      continue;
    }
    std::string key = words[0];
    std::transform(key.begin(), key.end(), key.begin(), [](unsigned char c) {
      return static_cast<char>(std::toupper(c));
    });
    header[key] = std::vector<std::string>(words.begin() + 1, words.end());
    if (key == "DATA") {
      payload_pos = in.tellg();
      break;
    }
  }

  if (!header.count("FIELDS") || !header.count("SIZE") || !header.count("TYPE") ||
      !header.count("DATA")) {
    throw std::runtime_error("PCD header missing required fields: " + path);
  }
  const auto & names = header["FIELDS"];
  const auto & sizes_text = header["SIZE"];
  const auto & types = header["TYPE"];
  const auto counts_text = header.count("COUNT") ? header["COUNT"] : std::vector<std::string>(names.size(), "1");
  if (names.size() != sizes_text.size() || names.size() != types.size() ||
      names.size() != counts_text.size()) {
    throw std::runtime_error("PCD FIELDS/SIZE/TYPE/COUNT mismatch: " + path);
  }

  std::vector<PcdField> fields;
  fields.reserve(names.size());
  int offset = 0;
  for (std::size_t i = 0; i < names.size(); ++i) {
    PcdField field;
    field.name = names[i];
    field.size = parseInt(sizes_text[i], "PCD SIZE");
    field.type = types[i];
    field.count = parseInt(counts_text[i], "PCD COUNT");
    field.offset = offset;
    offset += field.size * field.count;
    fields.push_back(field);
  }
  const int point_step = offset;

  const auto findField = [&](const std::string & name) -> PcdField {
    const auto iter = std::find_if(fields.begin(), fields.end(), [&](const PcdField & field) {
      return field.name == name;
    });
    if (iter == fields.end()) {
      throw std::runtime_error("PCD missing field '" + name + "': " + path);
    }
    if (iter->count != 1 || iter->type != "F" || (iter->size != 4 && iter->size != 8)) {
      throw std::runtime_error("PCD field '" + name + "' must be scalar F32/F64: " + path);
    }
    return *iter;
  };
  const auto x_field = findField("x");
  const auto y_field = findField("y");
  const auto z_field = findField("z");

  int points_count = 0;
  if (header.count("POINTS") && !header["POINTS"].empty()) {
    points_count = parseInt(header["POINTS"][0], "PCD POINTS");
  } else if (header.count("WIDTH") && !header["WIDTH"].empty()) {
    points_count = parseInt(header["WIDTH"][0], "PCD WIDTH");
  } else {
    throw std::runtime_error("PCD missing POINTS/WIDTH: " + path);
  }

  const std::string data_mode = header["DATA"].empty() ? "" : header["DATA"][0];
  std::vector<Point> points;
  points.reserve(static_cast<std::size_t>(points_count));

  const auto readField = [](const char * base, const PcdField & field) -> double {
    if (field.size == 4) {
      float value = 0.0F;
      std::memcpy(&value, base + field.offset, sizeof(float));
      return static_cast<double>(value);
    }
    double value = 0.0;
    std::memcpy(&value, base + field.offset, sizeof(double));
    return value;
  };

  if (data_mode == "binary") {
    if (payload_pos <= 0) {
      throw std::runtime_error("PCD binary payload offset invalid: " + path);
    }
    in.seekg(payload_pos);
    std::vector<char> payload(static_cast<std::size_t>(points_count * point_step));
    in.read(payload.data(), static_cast<std::streamsize>(payload.size()));
    const auto read_bytes = static_cast<std::size_t>(in.gcount());
    const auto available_points = std::min<std::size_t>(
      static_cast<std::size_t>(points_count), read_bytes / static_cast<std::size_t>(point_step));
    for (std::size_t i = 0; i < available_points; ++i) {
      const char * base = payload.data() + i * static_cast<std::size_t>(point_step);
      const double x = readField(base, x_field);
      const double y = readField(base, y_field);
      const double z = readField(base, z_field);
      if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
        points.emplace_back(x, y, z);
      }
    }
  } else if (data_mode == "ascii") {
    for (int i = 0; i < points_count && std::getline(in, line); ++i) {
      const auto words = splitWords(line);
      if (static_cast<int>(words.size()) < static_cast<int>(fields.size())) {
        continue;
      }
      const double x = parseDouble(words[static_cast<std::size_t>(x_field.offset / x_field.size)], "pcd x");
      const double y = parseDouble(words[static_cast<std::size_t>(y_field.offset / y_field.size)], "pcd y");
      const double z = parseDouble(words[static_cast<std::size_t>(z_field.offset / z_field.size)], "pcd z");
      if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
        points.emplace_back(x, y, z);
      }
    }
  } else {
    throw std::runtime_error("unsupported PCD DATA mode: " + data_mode);
  }

  return points;
}

std::vector<Point> filterCameraDepth(const std::vector<Point> & points, double min_depth, double max_depth) {
  std::vector<Point> filtered;
  filtered.reserve(points.size());
  for (const auto & point : points) {
    if (std::isfinite(point.z) && point.z >= min_depth && point.z <= max_depth) {
      filtered.push_back(point);
    }
  }
  return filtered;
}

std::vector<Point> filterLidarRange(const std::vector<Point> & points, double min_range, double max_range) {
  std::vector<Point> filtered;
  filtered.reserve(points.size());
  for (const auto & point : points) {
    const double range = std::sqrt(point.x * point.x + point.y * point.y + point.z * point.z);
    if (std::isfinite(range) && range >= min_range && range <= max_range) {
      filtered.push_back(point);
    }
  }
  return filtered;
}

std::vector<Point> samplePoints(const std::vector<Point> & points, int max_points) {
  if (max_points <= 0 || static_cast<int>(points.size()) <= max_points) {
    return points;
  }
  const auto step = static_cast<std::size_t>(
    std::ceil(static_cast<double>(points.size()) / static_cast<double>(max_points)));
  std::vector<Point> sampled;
  sampled.reserve(static_cast<std::size_t>(max_points));
  for (std::size_t i = 0; i < points.size(); i += step) {
    sampled.push_back(points[i]);
  }
  return sampled;
}

cv::Matx33d rotationMatrixFromRpy(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll);
  const double sr = std::sin(roll);
  const double cp = std::cos(pitch);
  const double sp = std::sin(pitch);
  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);
  const cv::Matx33d rx(1.0, 0.0, 0.0, 0.0, cr, -sr, 0.0, sr, cr);
  const cv::Matx33d ry(cp, 0.0, sp, 0.0, 1.0, 0.0, -sp, 0.0, cp);
  const cv::Matx33d rz(cy, -sy, 0.0, sy, cy, 0.0, 0.0, 0.0, 1.0);
  return rz * ry * rx;
}

cv::Matx33d cameraOpticalToLivoxYRight() {
  return cv::Matx33d(
    0.0, 0.0, 1.0,
    1.0, 0.0, 0.0,
    0.0, -1.0, 0.0);
}

cv::Vec3d pointToVec(const Point & point) {
  return cv::Vec3d(point.x, point.y, point.z);
}

Point vecToPoint(const cv::Vec3d & value) {
  return Point(value[0], value[1], value[2]);
}

cv::Vec3d translationVector(const Pose & pose) {
  return cv::Vec3d(pose.tx, pose.ty, pose.tz);
}

Point transformCameraPoint(const Point & point, const Pose & pose) {
  const cv::Matx33d r_manual = rotationMatrixFromRpy(pose.roll, pose.pitch, pose.yaw);
  const cv::Vec3d transformed = r_manual * (cameraOpticalToLivoxYRight() * pointToVec(point)) +
                                translationVector(pose);
  return vecToPoint(transformed);
}

std::vector<Point> transformCameraCloud(const std::vector<Point> & points, const Pose & pose) {
  std::vector<Point> transformed;
  transformed.reserve(points.size());
  const cv::Matx33d r_manual = rotationMatrixFromRpy(pose.roll, pose.pitch, pose.yaw);
  const cv::Matx33d r_profile = cameraOpticalToLivoxYRight();
  const cv::Vec3d t = translationVector(pose);
  for (const auto & point : points) {
    transformed.push_back(vecToPoint(r_manual * (r_profile * pointToVec(point)) + t));
  }
  return transformed;
}

Pose rpyFromRotationAndTranslation(const cv::Matx33d & rotation, const cv::Vec3d & translation) {
  Pose pose;
  pose.tx = translation[0];
  pose.ty = translation[1];
  pose.tz = translation[2];

  const double sy = -rotation(2, 0);
  pose.pitch = std::asin(clamp(sy, -1.0, 1.0));
  const double cp = std::cos(pose.pitch);
  if (std::abs(cp) > 1.0e-9) {
    pose.roll = std::atan2(rotation(2, 1), rotation(2, 2));
    pose.yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  } else {
    pose.roll = 0.0;
    pose.yaw = std::atan2(-rotation(0, 1), rotation(1, 1));
  }
  return pose;
}

std::vector<Point> cropLidarToCameraRoi(
  const std::vector<Point> & lidar,
  const std::vector<Point> & camera_lidar,
  double margin_m)
{
  if (camera_lidar.empty()) {
    return {};
  }
  Point min_p(std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::infinity());
  Point max_p(-std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity());
  for (const auto & point : camera_lidar) {
    min_p.x = std::min(min_p.x, point.x);
    min_p.y = std::min(min_p.y, point.y);
    min_p.z = std::min(min_p.z, point.z);
    max_p.x = std::max(max_p.x, point.x);
    max_p.y = std::max(max_p.y, point.y);
    max_p.z = std::max(max_p.z, point.z);
  }
  min_p.x -= margin_m;
  min_p.y -= margin_m;
  min_p.z -= margin_m;
  max_p.x += margin_m;
  max_p.y += margin_m;
  max_p.z += margin_m;

  std::vector<Point> roi;
  roi.reserve(lidar.size());
  for (const auto & point : lidar) {
    if (point.x >= min_p.x && point.x <= max_p.x &&
        point.y >= min_p.y && point.y <= max_p.y &&
        point.z >= min_p.z && point.z <= max_p.z) {
      roi.push_back(point);
    }
  }
  return roi;
}

VoxelKey voxelKey(const Point & point, double voxel_size) {
  return VoxelKey{
    static_cast<std::int64_t>(std::floor(point.x / voxel_size)),
    static_cast<std::int64_t>(std::floor(point.y / voxel_size)),
    static_cast<std::int64_t>(std::floor(point.z / voxel_size))};
}

std::vector<Point> voxelDownsample(const std::vector<Point> & points, double voxel_size) {
  std::unordered_map<VoxelKey, Accumulator, VoxelKeyHash> voxels;
  voxels.reserve(points.size());
  for (const auto & point : points) {
    auto & cell = voxels[voxelKey(point, voxel_size)];
    cell.sum += pointToVec(point);
    ++cell.count;
  }

  std::vector<Point> downsampled;
  downsampled.reserve(voxels.size());
  for (const auto & item : voxels) {
    const auto mean = item.second.sum * (1.0 / static_cast<double>(item.second.count));
    downsampled.push_back(vecToPoint(mean));
  }
  return downsampled;
}

cv::Mat pointsToFlannMat(const std::vector<Point> & points) {
  cv::Mat mat(static_cast<int>(points.size()), 3, CV_32F);
  for (int i = 0; i < mat.rows; ++i) {
    mat.at<float>(i, 0) = static_cast<float>(points[static_cast<std::size_t>(i)].x);
    mat.at<float>(i, 1) = static_cast<float>(points[static_cast<std::size_t>(i)].y);
    mat.at<float>(i, 2) = static_cast<float>(points[static_cast<std::size_t>(i)].z);
  }
  return mat;
}

struct NearestResult {
  std::vector<double> distances;
  std::vector<int> indices;
};

NearestResult nearestNeighbors(const std::vector<Point> & source, const std::vector<Point> & target) {
  if (source.empty() || target.empty()) {
    return {};
  }
  const cv::Mat target_mat = pointsToFlannMat(target);
  const cv::Mat source_mat = pointsToFlannMat(source);
  cv::flann::Index index(target_mat, cv::flann::KDTreeIndexParams(4));
  cv::Mat indices_mat(source_mat.rows, 1, CV_32S);
  cv::Mat dists_mat(source_mat.rows, 1, CV_32F);
  index.knnSearch(source_mat, indices_mat, dists_mat, 1, cv::flann::SearchParams(64));

  NearestResult result;
  result.distances.reserve(static_cast<std::size_t>(source_mat.rows));
  result.indices.reserve(static_cast<std::size_t>(source_mat.rows));
  for (int row = 0; row < source_mat.rows; ++row) {
    const double squared = static_cast<double>(dists_mat.at<float>(row, 0));
    result.distances.push_back(std::sqrt(std::max(0.0, squared)));
    result.indices.push_back(indices_mat.at<int>(row, 0));
  }
  return result;
}

double percentile(std::vector<double> values, double pct) {
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const double rank = (pct / 100.0) * static_cast<double>(values.size() - 1U);
  const auto lower = static_cast<std::size_t>(std::floor(rank));
  const auto upper = static_cast<std::size_t>(std::ceil(rank));
  if (lower == upper) {
    return values[lower];
  }
  const double alpha = rank - static_cast<double>(lower);
  return values[lower] * (1.0 - alpha) + values[upper] * alpha;
}

int sharedVoxelCount(
  const std::vector<Point> & lidar,
  const std::vector<Point> & camera_lidar,
  double voxel_size)
{
  std::unordered_set<VoxelKey, VoxelKeyHash> lidar_keys;
  lidar_keys.reserve(lidar.size());
  for (const auto & point : lidar) {
    lidar_keys.insert(voxelKey(point, voxel_size));
  }

  std::unordered_set<VoxelKey, VoxelKeyHash> counted_camera_keys;
  counted_camera_keys.reserve(camera_lidar.size());
  int shared = 0;
  for (const auto & point : camera_lidar) {
    const auto key = voxelKey(point, voxel_size);
    if (counted_camera_keys.insert(key).second && lidar_keys.count(key) > 0U) {
      ++shared;
    }
  }
  return shared;
}

Metrics evaluateMetrics(
  const std::vector<Point> & lidar_filtered,
  const std::vector<Point> & camera_lidar,
  double roi_margin_m)
{
  Metrics metrics;
  metrics.source_points = static_cast<int>(camera_lidar.size());
  const auto lidar_roi = cropLidarToCameraRoi(lidar_filtered, camera_lidar, roi_margin_m);
  metrics.target_roi_points = static_cast<int>(lidar_roi.size());
  if (camera_lidar.empty() || lidar_roi.empty()) {
    return metrics;
  }

  const auto nearest = nearestNeighbors(camera_lidar, lidar_roi);
  if (nearest.distances.empty()) {
    return metrics;
  }
  const int within = static_cast<int>(std::count_if(nearest.distances.begin(), nearest.distances.end(),
    [](double distance) { return distance <= kNnThresholdM; }));
  metrics.valid = true;
  metrics.median_nn = percentile(nearest.distances, 50.0);
  metrics.p90_nn = percentile(nearest.distances, 90.0);
  metrics.within_10cm_percent =
    100.0 * static_cast<double>(within) / static_cast<double>(nearest.distances.size());
  metrics.shared_voxels = sharedVoxelCount(lidar_filtered, camera_lidar, kMainlineVoxelSize);
  return metrics;
}

std::pair<cv::Matx33d, cv::Vec3d> estimateRigidTransform(
  const std::vector<Point> & source,
  const std::vector<Point> & target)
{
  if (source.size() != target.size() || source.empty()) {
    throw std::runtime_error("estimateRigidTransform requires matched non-empty point sets");
  }

  cv::Vec3d source_center(0.0, 0.0, 0.0);
  cv::Vec3d target_center(0.0, 0.0, 0.0);
  for (std::size_t i = 0; i < source.size(); ++i) {
    source_center += pointToVec(source[i]);
    target_center += pointToVec(target[i]);
  }
  source_center *= 1.0 / static_cast<double>(source.size());
  target_center *= 1.0 / static_cast<double>(target.size());

  cv::Matx33d covariance = cv::Matx33d::zeros();
  for (std::size_t i = 0; i < source.size(); ++i) {
    const cv::Vec3d s = pointToVec(source[i]) - source_center;
    const cv::Vec3d t = pointToVec(target[i]) - target_center;
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        covariance(row, col) += s[row] * t[col];
      }
    }
  }

  cv::Mat covariance_mat(3, 3, CV_64F);
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      covariance_mat.at<double>(row, col) = covariance(row, col);
    }
  }

  cv::Mat w;
  cv::Mat u;
  cv::Mat vt;
  cv::SVD::compute(covariance_mat, w, u, vt);
  cv::Mat rotation_mat = vt.t() * u.t();
  if (cv::determinant(rotation_mat) < 0.0) {
    vt.row(2) *= -1.0;
    rotation_mat = vt.t() * u.t();
  }

  cv::Matx33d rotation;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      rotation(row, col) = rotation_mat.at<double>(row, col);
    }
  }
  const cv::Vec3d translation = target_center - rotation * source_center;
  return {rotation, translation};
}

struct IcpResult {
  bool valid = false;
  cv::Matx33d rotation = cv::Matx33d::eye();
  cv::Vec3d translation = {0.0, 0.0, 0.0};
  int iterations = 0;
  int source_downsampled = 0;
  int target_downsampled = 0;
  int used_correspondences = 0;
  double rmse = 0.0;
};

IcpResult runIcp(
  const std::vector<Point> & source_points,
  const std::vector<Point> & target_points,
  const Config & cfg)
{
  auto source = voxelDownsample(source_points, cfg.icp_voxel_size);
  auto target = voxelDownsample(target_points, cfg.icp_voxel_size);
  if (static_cast<int>(source.size()) < cfg.icp_min_correspondences ||
      static_cast<int>(target.size()) < cfg.icp_min_correspondences) {
    throw std::runtime_error(
      "not enough downsampled points for ICP: source=" + std::to_string(source.size()) +
      " target=" + std::to_string(target.size()));
  }

  IcpResult result;
  result.source_downsampled = static_cast<int>(source.size());
  result.target_downsampled = static_cast<int>(target.size());
  auto aligned = source;
  double previous_rmse = std::numeric_limits<double>::infinity();

  for (int iteration = 0; iteration < cfg.icp_iterations; ++iteration) {
    const auto nearest = nearestNeighbors(aligned, target);
    std::vector<Point> kept_source;
    std::vector<Point> kept_target;
    kept_source.reserve(nearest.distances.size());
    kept_target.reserve(nearest.distances.size());
    double sum_squared = 0.0;
    for (std::size_t i = 0; i < nearest.distances.size(); ++i) {
      if (nearest.distances[i] < cfg.icp_max_correspondence) {
        kept_source.push_back(aligned[i]);
        kept_target.push_back(target[static_cast<std::size_t>(nearest.indices[i])]);
        sum_squared += nearest.distances[i] * nearest.distances[i];
      }
    }

    result.used_correspondences = static_cast<int>(kept_source.size());
    if (result.used_correspondences < cfg.icp_min_correspondences) {
      throw std::runtime_error(
        "ICP found too few correspondences: " + std::to_string(result.used_correspondences));
    }

    const auto [rotation, translation] = estimateRigidTransform(kept_source, kept_target);
    for (auto & point : aligned) {
      point = vecToPoint(rotation * pointToVec(point) + translation);
    }
    result.rotation = rotation * result.rotation;
    result.translation = rotation * result.translation + translation;
    result.rmse = std::sqrt(sum_squared / static_cast<double>(kept_source.size()));
    result.iterations = iteration + 1;
    if (std::abs(previous_rmse - result.rmse) < 1.0e-5) {
      break;
    }
    previous_rmse = result.rmse;
  }

  result.valid = true;
  return result;
}

Bounds2d expandBounds(Bounds2d bounds, double margin) {
  bounds.min_a -= margin;
  bounds.max_a += margin;
  bounds.min_b -= margin;
  bounds.max_b += margin;
  if (std::abs(bounds.max_a - bounds.min_a) < 1.0e-6) {
    bounds.min_a -= 1.0;
    bounds.max_a += 1.0;
  }
  if (std::abs(bounds.max_b - bounds.min_b) < 1.0e-6) {
    bounds.min_b -= 1.0;
    bounds.max_b += 1.0;
  }
  return bounds;
}

Bounds2d computeBounds(
  const std::vector<Point> & lidar,
  const std::vector<Point> & camera_lidar,
  char vertical_axis)
{
  Bounds2d bounds;
  bounds.min_a = bounds.min_b = std::numeric_limits<double>::infinity();
  bounds.max_a = bounds.max_b = -std::numeric_limits<double>::infinity();
  const auto include = [&](const Point & point) {
    const double a = point.x;
    const double b = vertical_axis == 'y' ? point.y : point.z;
    bounds.min_a = std::min(bounds.min_a, a);
    bounds.max_a = std::max(bounds.max_a, a);
    bounds.min_b = std::min(bounds.min_b, b);
    bounds.max_b = std::max(bounds.max_b, b);
  };
  for (const auto & point : lidar) {
    include(point);
  }
  for (const auto & point : camera_lidar) {
    include(point);
  }
  if (!std::isfinite(bounds.min_a)) {
    bounds = {-5.0, 5.0, -5.0, 5.0};
  }
  return expandBounds(bounds, 1.5);
}

cv::Point projectPoint(const Point & point, const cv::Rect & rect, const Bounds2d & bounds, char vertical_axis) {
  const int pad = 18;
  const double width = std::max(1.0, bounds.max_a - bounds.min_a);
  const double height = std::max(1.0, bounds.max_b - bounds.min_b);
  const double scale_x = static_cast<double>(rect.width - 2 * pad) / width;
  const double scale_y = static_cast<double>(rect.height - 2 * pad) / height;
  const double scale = std::min(scale_x, scale_y);
  const double center_a = 0.5 * (bounds.min_a + bounds.max_a);
  const double center_b = 0.5 * (bounds.min_b + bounds.max_b);
  const double a = point.x;
  const double b = vertical_axis == 'y' ? point.y : point.z;
  const int u = static_cast<int>(std::lround(rect.x + rect.width * 0.5 + (a - center_a) * scale));
  const int v = static_cast<int>(std::lround(rect.y + rect.height * 0.5 - (b - center_b) * scale));
  return {u, v};
}

void drawText(cv::Mat & canvas, const std::string & text, cv::Point origin, double scale,
  cv::Scalar color, int thickness = 1)
{
  cv::putText(canvas, text, origin, cv::FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv::LINE_AA);
}

void drawPanelFrame(cv::Mat & canvas, const cv::Rect & rect, const std::string & title) {
  cv::rectangle(canvas, rect, cv::Scalar(250, 250, 250), cv::FILLED);
  cv::rectangle(canvas, rect, cv::Scalar(60, 60, 60), 1);
  drawText(canvas, title, {rect.x + 12, rect.y + 24}, 0.62, cv::Scalar(30, 30, 30), 1);
}

void drawAxisIfVisible(cv::Mat & canvas, const cv::Rect & rect, const Bounds2d & bounds, char axis) {
  if (axis == 'a' && bounds.min_a <= 0.0 && bounds.max_a >= 0.0) {
    const Point p0(0.0, bounds.min_b, 0.0);
    const Point p1(0.0, bounds.max_b, 0.0);
    const auto top = projectPoint(axis == 'a' ? p1 : p0, rect, bounds, 'y');
    (void)top;
  }
}

void setPixelIfInside(cv::Mat & canvas, const cv::Rect & rect, const cv::Point & point, const cv::Vec3b & color) {
  if (point.x <= rect.x || point.x >= rect.x + rect.width ||
      point.y <= rect.y || point.y >= rect.y + rect.height ||
      point.x < 0 || point.x >= canvas.cols || point.y < 0 || point.y >= canvas.rows) {
    return;
  }
  canvas.at<cv::Vec3b>(point.y, point.x) = color;
}

class ManualExtrinsicTuner {
public:
  ManualExtrinsicTuner(Config cfg, Pose initial_pose)
  : cfg_(std::move(cfg)), pose_(initial_pose)
  {
    loadClouds();
    makeDisplayClouds();
    const auto initial_camera = transformCameraCloud(camera_filtered_, pose_);
    xy_bounds_ = computeBounds(lidar_filtered_, initial_camera, 'y');
    xz_bounds_ = computeBounds(lidar_filtered_, initial_camera, 'z');
    rebuildSliders();
    rebuildButtons();
    status_ = "Ready. Drag sliders, then Evaluate, Run ICP, or Save.";
  }

  void run() {
    cv::namedWindow(window_name_, cv::WINDOW_AUTOSIZE);
    cv::setMouseCallback(window_name_, &ManualExtrinsicTuner::mouseCallback, this);
    render();
    while (true) {
      const int key = cv::waitKey(30);
      if (key == 27 || key == 'q' || key == 'Q') {
        break;
      }
      if (key == 'r' || key == 'R') {
        resetPose();
      } else if (key == 'm' || key == 'M') {
        toggleMode();
      } else if (key == 'e' || key == 'E') {
        evaluateCurrent();
      } else if (key == 'i' || key == 'I') {
        runIcpFromCurrent();
      } else if (key == 's' || key == 'S') {
        saveExtrinsic();
      }
      if (dirty_) {
        render();
      }
    }
  }

  void evaluateOnceAndPrint() {
    const auto camera_lidar = transformCameraCloud(camera_filtered_, pose_);
    const auto metrics = evaluateMetrics(lidar_filtered_, camera_lidar, cfg_.roi_margin_m);
    if (!metrics.valid) {
      throw std::runtime_error("evaluation failed: no source points or no local LiDAR ROI points");
    }
    std::cout << std::fixed << std::setprecision(6)
              << "median_nn_distance_m=" << metrics.median_nn << "\n"
              << "p90_nn_distance_m=" << metrics.p90_nn << "\n"
              << "within_10cm_percent=" << metrics.within_10cm_percent << "\n"
              << "shared_voxels=" << metrics.shared_voxels << "\n"
              << "source_points=" << metrics.source_points << "\n"
              << "target_roi_points=" << metrics.target_roi_points << "\n";
  }

private:
  static void mouseCallback(int event, int x, int y, int flags, void * userdata) {
    (void)flags;
    auto * self = static_cast<ManualExtrinsicTuner *>(userdata);
    if (self != nullptr) {
      self->handleMouse(event, x, y);
    }
  }

  void loadClouds() {
    const auto lidar_raw = loadPcdXyz(cfg_.lidar_pcd);
    const auto depth = loadUint16Npy(cfg_.depth_npy);
    intrinsics_ = resolveIntrinsics(cfg_, depth);
    lidar_filtered_ = filterLidarRange(lidar_raw, cfg_.lidar_min_range, cfg_.lidar_max_range);
    camera_filtered_ = depthImageToCameraCloud(
      depth,
      intrinsics_,
      cfg_.depth_scale,
      cfg_.camera_min_depth,
      cfg_.camera_max_depth);
    if (lidar_filtered_.empty()) {
      throw std::runtime_error("LiDAR cloud is empty after filtering");
    }
    if (camera_filtered_.empty()) {
      throw std::runtime_error("depth-derived camera cloud is empty after filtering");
    }
    lidar_match_voxels_.clear();
    lidar_match_voxels_.reserve(lidar_filtered_.size());
    for (const auto & point : lidar_filtered_) {
      lidar_match_voxels_.insert(voxelKey(point, kNnThresholdM));
    }
    std::cout << "loaded LiDAR points: raw=" << lidar_raw.size()
              << " filtered=" << lidar_filtered_.size() << "\n";
    std::cout << "loaded depth image: " << depth.width << "x" << depth.height
              << " from " << cfg_.depth_npy << "\n";
    std::cout << "depth intrinsics: fx=" << intrinsics_.fx
              << " fy=" << intrinsics_.fy
              << " cx=" << intrinsics_.cx
              << " cy=" << intrinsics_.cy
              << " source=" << intrinsics_.source << "\n";
    std::cout << "generated camera points from raw depth: " << camera_filtered_.size() << "\n";
  }

  void makeDisplayClouds() {
    lidar_display_ = samplePoints(lidar_filtered_, cfg_.max_display_points);
    camera_display_ = samplePoints(camera_filtered_, cfg_.max_display_points);
  }

  void rebuildSliders() {
    sliders_.clear();
    const int x = 120;
    const int y0 = 590;
    const int row_h = 36;
    const int track_w = 900;
    const int track_h = 12;
    const int label_w = 90;
    const int value_w = 150;
    const auto add = [&](const std::string & name, double value, double min_value,
                         double max_value, double step, bool angle, int index) {
      Slider slider;
      slider.name = name;
      slider.value = value;
      slider.min_value = min_value;
      slider.max_value = max_value;
      slider.step = step;
      slider.angle = angle;
      slider.row = cv::Rect(20, y0 + index * row_h - 18, label_w + track_w + value_w + 60, row_h);
      slider.track = cv::Rect(x, y0 + index * row_h - track_h / 2, track_w, track_h);
      sliders_.push_back(slider);
    };

    if (!fine_mode_) {
      add("tx", pose_.tx, -1.0, 1.0, 0.01, false, 0);
      add("ty", pose_.ty, -1.0, 1.0, 0.01, false, 1);
      add("tz", pose_.tz, -1.0, 1.0, 0.01, false, 2);
      add("roll", pose_.roll, degToRad(-45.0), degToRad(45.0), degToRad(0.2), true, 3);
      add("pitch", pose_.pitch, degToRad(-45.0), degToRad(45.0), degToRad(0.2), true, 4);
      add("yaw", pose_.yaw, degToRad(-45.0), degToRad(45.0), degToRad(0.2), true, 5);
    } else {
      add("tx", pose_.tx, pose_.tx - 0.10, pose_.tx + 0.10, 0.002, false, 0);
      add("ty", pose_.ty, pose_.ty - 0.10, pose_.ty + 0.10, 0.002, false, 1);
      add("tz", pose_.tz, pose_.tz - 0.10, pose_.tz + 0.10, 0.002, false, 2);
      add("roll", pose_.roll, pose_.roll - degToRad(5.0), pose_.roll + degToRad(5.0), degToRad(0.05), true, 3);
      add("pitch", pose_.pitch, pose_.pitch - degToRad(5.0), pose_.pitch + degToRad(5.0), degToRad(0.05), true, 4);
      add("yaw", pose_.yaw, pose_.yaw - degToRad(5.0), pose_.yaw + degToRad(5.0), degToRad(0.05), true, 5);
    }
    syncSlidersFromPose();
  }

  void rebuildButtons() {
    buttons_.clear();
    const int y = 820;
    int x = 20;
    const auto add = [&](const std::string & label, int width) {
      buttons_.push_back(Button{label, cv::Rect(x, y, width, 42)});
      x += width + 12;
    };
    add("Reset", 100);
    add(fine_mode_ ? "Fine Mode" : "Coarse Mode", 130);
    add("Evaluate", 130);
    add("Run ICP", 120);
    add("Save", 100);
  }

  void syncSlidersFromPose() {
    for (auto & slider : sliders_) {
      if (slider.name == "tx") {
        slider.value = pose_.tx;
      } else if (slider.name == "ty") {
        slider.value = pose_.ty;
      } else if (slider.name == "tz") {
        slider.value = pose_.tz;
      } else if (slider.name == "roll") {
        slider.value = pose_.roll;
      } else if (slider.name == "pitch") {
        slider.value = pose_.pitch;
      } else if (slider.name == "yaw") {
        slider.value = pose_.yaw;
      }
    }
  }

  void applySliderValue(const Slider & slider) {
    if (slider.name == "tx") {
      pose_.tx = slider.value;
    } else if (slider.name == "ty") {
      pose_.ty = slider.value;
    } else if (slider.name == "tz") {
      pose_.tz = slider.value;
    } else if (slider.name == "roll") {
      pose_.roll = slider.value;
    } else if (slider.name == "pitch") {
      pose_.pitch = slider.value;
    } else if (slider.name == "yaw") {
      pose_.yaw = slider.value;
    }
  }

  void updateSliderFromMouse(int slider_index, int x) {
    auto & slider = sliders_[static_cast<std::size_t>(slider_index)];
    const double ratio = clamp(
      static_cast<double>(x - slider.track.x) / static_cast<double>(slider.track.width),
      0.0, 1.0);
    double value = slider.min_value + ratio * (slider.max_value - slider.min_value);
    value = slider.min_value + std::round((value - slider.min_value) / slider.step) * slider.step;
    slider.value = clamp(value, slider.min_value, slider.max_value);
    applySliderValue(slider);
    metrics_.valid = false;
    dirty_ = true;
  }

  void handleMouse(int event, int x, int y) {
    const cv::Point point(x, y);
    if (event == cv::EVENT_LBUTTONDOWN) {
      for (std::size_t i = 0; i < sliders_.size(); ++i) {
        const auto active_rect = sliders_[i].track + cv::Size(0, 18);
        if (active_rect.contains(point) || sliders_[i].row.contains(point)) {
          active_slider_ = static_cast<int>(i);
          updateSliderFromMouse(active_slider_, x);
          return;
        }
      }
      for (std::size_t i = 0; i < buttons_.size(); ++i) {
        if (buttons_[i].rect.contains(point)) {
          triggerButton(static_cast<int>(i));
          return;
        }
      }
    } else if (event == cv::EVENT_MOUSEMOVE && active_slider_ >= 0) {
      updateSliderFromMouse(active_slider_, x);
    } else if (event == cv::EVENT_LBUTTONUP) {
      active_slider_ = -1;
    }
  }

  void triggerButton(int index) {
    if (index == 0) {
      resetPose();
    } else if (index == 1) {
      toggleMode();
    } else if (index == 2) {
      evaluateCurrent();
    } else if (index == 3) {
      runIcpFromCurrent();
    } else if (index == 4) {
      saveExtrinsic();
    }
  }

  void resetPose() {
    pose_ = Pose{};
    metrics_.valid = false;
    rebuildSliders();
    rebuildButtons();
    status_ = "Reset pose to zero.";
    dirty_ = true;
  }

  void toggleMode() {
    fine_mode_ = !fine_mode_;
    rebuildSliders();
    rebuildButtons();
    status_ = fine_mode_ ? "Fine mode: +/-0.10 m and +/-5 deg around current pose."
                         : "Coarse mode: +/-1.0 m and +/-45 deg.";
    dirty_ = true;
  }

  void evaluateCurrent() {
    status_ = "Evaluating current pose...";
    render();
    const auto camera_lidar = transformCameraCloud(camera_filtered_, pose_);
    metrics_ = evaluateMetrics(lidar_filtered_, camera_lidar, cfg_.roi_margin_m);
    if (metrics_.valid) {
      std::ostringstream out;
      out << std::fixed << std::setprecision(4)
          << "Eval median=" << metrics_.median_nn
          << "m p90=" << metrics_.p90_nn
          << "m within10cm=" << std::setprecision(2) << metrics_.within_10cm_percent
          << "% shared=" << metrics_.shared_voxels
          << " roi=" << metrics_.target_roi_points;
      status_ = out.str();
    } else {
      status_ = "Evaluation failed: no source points or no local LiDAR ROI points.";
    }
    dirty_ = true;
  }

  void runIcpFromCurrent() {
    try {
      status_ = "Running local ROI ICP...";
      render();
      const auto camera_lidar = transformCameraCloud(camera_filtered_, pose_);
      const auto lidar_roi = cropLidarToCameraRoi(lidar_filtered_, camera_lidar, cfg_.roi_margin_m);
      auto result = runIcp(camera_lidar, lidar_roi, cfg_);

      const cv::Matx33d r_current = rotationMatrixFromRpy(pose_.roll, pose_.pitch, pose_.yaw);
      const cv::Vec3d t_current = translationVector(pose_);
      const cv::Matx33d r_updated = result.rotation * r_current;
      const cv::Vec3d t_updated = result.rotation * t_current + result.translation;
      pose_ = rpyFromRotationAndTranslation(r_updated, t_updated);
      metrics_.valid = false;
      rebuildSliders();

      std::ostringstream out;
      out << std::fixed << std::setprecision(4)
          << "ICP done iter=" << result.iterations
          << " rmse=" << result.rmse
          << " corr=" << result.used_correspondences
          << " src=" << result.source_downsampled
          << " tgt=" << result.target_downsampled;
      status_ = out.str();
    } catch (const std::exception & exc) {
      status_ = std::string("ICP failed: ") + exc.what();
    }
    dirty_ = true;
  }

  void saveExtrinsic() {
    const cv::Matx33d r_manual = rotationMatrixFromRpy(pose_.roll, pose_.pitch, pose_.yaw);
    const cv::Matx33d r_final = r_manual * cameraOpticalToLivoxYRight();
    const cv::Vec3d t = translationVector(pose_);

    const std::filesystem::path output_path(cfg_.output_yaml);
    const auto output_parent = output_path.parent_path();
    if (!output_parent.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(output_parent, ec);
      if (ec) {
        status_ = "Save failed: cannot create " + output_parent.string() + ": " + ec.message();
        dirty_ = true;
        return;
      }
    }

    std::ofstream out(cfg_.output_yaml);
    if (!out) {
      status_ = "Save failed: cannot open " + cfg_.output_yaml;
      dirty_ = true;
      return;
    }
    out << std::fixed << std::setprecision(10);
    out << "camera_to_livox_manual:\n";
    out << "  profile: camera_optical_to_livox_y_right\n";
    out << "  translation_m: [" << pose_.tx << ", " << pose_.ty << ", " << pose_.tz << "]\n";
    out << "  rotation_rpy_rad: [" << pose_.roll << ", " << pose_.pitch << ", " << pose_.yaw << "]\n";
    out << "  rotation_rpy_deg: [" << radToDeg(pose_.roll) << ", " << radToDeg(pose_.pitch)
        << ", " << radToDeg(pose_.yaw) << "]\n";
    out << "  matrix_lidar_T_camera:\n";
    for (int row = 0; row < 4; ++row) {
      out << "    - [";
      for (int col = 0; col < 4; ++col) {
        double value = 0.0;
        if (row < 3 && col < 3) {
          value = r_final(row, col);
        } else if (row < 3 && col == 3) {
          value = t[row];
        } else if (row == 3 && col == 3) {
          value = 1.0;
        }
        out << value;
        if (col < 3) {
          out << ", ";
        }
      }
      out << "]\n";
    }

    std::cout << "\nlidar_T_camera:\n" << std::fixed << std::setprecision(10);
    for (int row = 0; row < 4; ++row) {
      std::cout << "  ";
      for (int col = 0; col < 4; ++col) {
        double value = 0.0;
        if (row < 3 && col < 3) {
          value = r_final(row, col);
        } else if (row < 3 && col == 3) {
          value = t[row];
        } else if (row == 3 && col == 3) {
          value = 1.0;
        }
        std::cout << std::setw(14) << value;
      }
      std::cout << "\n";
    }
    status_ = "Saved extrinsic to " + cfg_.output_yaml;
    dirty_ = true;
  }

  void drawCloud(
    cv::Mat & canvas,
    const cv::Rect & rect,
    const Bounds2d & bounds,
    char vertical_axis,
    const std::vector<Point> & points,
    cv::Vec3b color)
  {
    for (const auto & point : points) {
      setPixelIfInside(canvas, rect, projectPoint(point, rect, bounds, vertical_axis), color);
    }
  }

  void drawCameraCloud(
    cv::Mat & canvas,
    const cv::Rect & rect,
    const Bounds2d & bounds,
    char vertical_axis)
  {
    const cv::Matx33d r_manual = rotationMatrixFromRpy(pose_.roll, pose_.pitch, pose_.yaw);
    const cv::Matx33d r_profile = cameraOpticalToLivoxYRight();
    const cv::Vec3d t = translationVector(pose_);
    const cv::Vec3b blue(255, 120, 40);
    const cv::Vec3b green(90, 210, 70);
    for (const auto & point : camera_display_) {
      const auto transformed = vecToPoint(r_manual * (r_profile * pointToVec(point)) + t);
      const auto color = isNearLidarMatchVoxel(transformed) ? green : blue;
      setPixelIfInside(canvas, rect, projectPoint(transformed, rect, bounds, vertical_axis), color);
    }
  }

  bool isNearLidarMatchVoxel(const Point & point) const {
    const auto base = voxelKey(point, kNnThresholdM);
    for (std::int64_t dx = -1; dx <= 1; ++dx) {
      for (std::int64_t dy = -1; dy <= 1; ++dy) {
        for (std::int64_t dz = -1; dz <= 1; ++dz) {
          const VoxelKey key{base.x + dx, base.y + dy, base.z + dz};
          if (lidar_match_voxels_.count(key) > 0U) {
            return true;
          }
        }
      }
    }
    return false;
  }

  void drawAxes(cv::Mat & canvas, const cv::Rect & rect, const Bounds2d & bounds, char vertical_axis) {
    const Point a0(0.0, bounds.min_b, bounds.min_b);
    const Point a1(0.0, bounds.max_b, bounds.max_b);
    const Point b0(bounds.min_a, 0.0, 0.0);
    const Point b1(bounds.max_a, 0.0, 0.0);
    if (bounds.min_a <= 0.0 && bounds.max_a >= 0.0) {
      cv::line(canvas,
        projectPoint(a0, rect, bounds, vertical_axis),
        projectPoint(a1, rect, bounds, vertical_axis),
        cv::Scalar(210, 210, 210), 1, cv::LINE_AA);
    }
    if (bounds.min_b <= 0.0 && bounds.max_b >= 0.0) {
      cv::line(canvas,
        projectPoint(b0, rect, bounds, vertical_axis),
        projectPoint(b1, rect, bounds, vertical_axis),
        cv::Scalar(210, 210, 210), 1, cv::LINE_AA);
    }
  }

  void drawSlider(cv::Mat & canvas, const Slider & slider) {
    const auto text_y = slider.track.y + 7;
    drawText(canvas, slider.name, {30, text_y}, 0.62, cv::Scalar(30, 30, 30), 1);
    cv::line(canvas,
      {slider.track.x, slider.track.y + slider.track.height / 2},
      {slider.track.x + slider.track.width, slider.track.y + slider.track.height / 2},
      cv::Scalar(120, 120, 120), 4, cv::LINE_AA);
    const double ratio = (slider.value - slider.min_value) / (slider.max_value - slider.min_value);
    const int handle_x = static_cast<int>(std::lround(slider.track.x + clamp(ratio, 0.0, 1.0) * slider.track.width));
    cv::circle(canvas, {handle_x, slider.track.y + slider.track.height / 2}, 9,
      cv::Scalar(35, 90, 220), cv::FILLED, cv::LINE_AA);

    std::ostringstream value_text;
    value_text << std::showpos << std::fixed;
    if (slider.angle) {
      value_text << std::setprecision(2) << radToDeg(slider.value) << " deg";
    } else {
      value_text << std::setprecision(3) << slider.value << " m";
    }
    drawText(canvas, value_text.str(), {slider.track.x + slider.track.width + 25, text_y},
      0.56, cv::Scalar(30, 30, 30), 1);
  }

  void drawButton(cv::Mat & canvas, const Button & button) {
    cv::rectangle(canvas, button.rect, cv::Scalar(235, 235, 235), cv::FILLED);
    cv::rectangle(canvas, button.rect, cv::Scalar(70, 70, 70), 1);
    int baseline = 0;
    const auto size = cv::getTextSize(button.label, cv::FONT_HERSHEY_SIMPLEX, 0.55, 1, &baseline);
    const cv::Point origin(
      button.rect.x + (button.rect.width - size.width) / 2,
      button.rect.y + (button.rect.height + size.height) / 2 - 3);
    drawText(canvas, button.label, origin, 0.55, cv::Scalar(25, 25, 25), 1);
  }

  void render() {
    syncSlidersFromPose();
    cv::Mat canvas(canvas_h_, canvas_w_, CV_8UC3, cv::Scalar(245, 245, 245));
    const cv::Rect xy_rect(20, 20, 660, 520);
    const cv::Rect xz_rect(720, 20, 660, 520);
    drawPanelFrame(canvas, xy_rect, "XY top view: orange LiDAR / blue Camera / green matched");
    drawPanelFrame(canvas, xz_rect, "XZ side view: orange LiDAR / blue Camera / green matched");
    drawAxes(canvas, xy_rect, xy_bounds_, 'y');
    drawAxes(canvas, xz_rect, xz_bounds_, 'z');

    const cv::Vec3b orange(45, 145, 245);
    drawCloud(canvas, xy_rect, xy_bounds_, 'y', lidar_display_, orange);
    drawCloud(canvas, xz_rect, xz_bounds_, 'z', lidar_display_, orange);
    drawCameraCloud(canvas, xy_rect, xy_bounds_, 'y');
    drawCameraCloud(canvas, xz_rect, xz_bounds_, 'z');

    for (const auto & slider : sliders_) {
      drawSlider(canvas, slider);
    }
    for (const auto & button : buttons_) {
      drawButton(canvas, button);
    }

    std::ostringstream pose_text;
    pose_text << std::fixed << std::setprecision(3)
              << "tx=" << pose_.tx << " ty=" << pose_.ty << " tz=" << pose_.tz
              << "  roll=" << std::setprecision(2) << radToDeg(pose_.roll)
              << " pitch=" << radToDeg(pose_.pitch)
              << " yaw=" << radToDeg(pose_.yaw) << " deg";
    drawText(canvas, pose_text.str(), {20, 560}, 0.58, cv::Scalar(30, 30, 30), 1);

    if (metrics_.valid) {
      std::ostringstream metrics_text;
      metrics_text << std::fixed << std::setprecision(4)
                   << "median NN=" << metrics_.median_nn << "m  p90 NN=" << metrics_.p90_nn
                   << "m  within10cm=" << std::setprecision(2) << metrics_.within_10cm_percent
                   << "%  shared voxels=" << metrics_.shared_voxels
                   << "  roi target=" << metrics_.target_roi_points;
      drawText(canvas, metrics_text.str(), {570, 846}, 0.52, cv::Scalar(30, 30, 30), 1);
    }
    drawText(canvas, status_, {570, 876}, 0.50, cv::Scalar(40, 40, 40), 1);
    cv::imshow(window_name_, canvas);
    dirty_ = false;
  }

  Config cfg_;
  Pose pose_;
  Intrinsics intrinsics_;
  std::vector<Point> lidar_filtered_;
  std::vector<Point> camera_filtered_;
  std::vector<Point> lidar_display_;
  std::vector<Point> camera_display_;
  std::unordered_set<VoxelKey, VoxelKeyHash> lidar_match_voxels_;
  Bounds2d xy_bounds_;
  Bounds2d xz_bounds_;
  std::vector<Slider> sliders_;
  std::vector<Button> buttons_;
  Metrics metrics_;
  bool fine_mode_ = false;
  bool dirty_ = true;
  int active_slider_ = -1;
  std::string status_;
  const std::string window_name_ = "LiDAR-Depth Manual Extrinsic Tuner";
  const int canvas_w_ = 1400;
  const int canvas_h_ = 900;
};

}  // namespace

int main(int argc, char ** argv) {
  try {
    Config cfg;
    Pose initial_pose;
    if (!parseArgs(argc, argv, cfg, initial_pose)) {
      return 0;
    }
    ManualExtrinsicTuner app(cfg, initial_pose);
    if (cfg.evaluate_once) {
      app.evaluateOnceAndPrint();
      return 0;
    }
    app.run();
  } catch (const std::exception & exc) {
    std::cerr << "error: " << exc.what() << "\n";
    return 1;
  }
  return 0;
}
