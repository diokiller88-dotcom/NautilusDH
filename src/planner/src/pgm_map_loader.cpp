#include "nautilus_planner/pgm_map_loader.hpp"

#include <cctype>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace nautilus_planner
{
namespace
{

void SetError(std::string * error_message, const std::string & value)
{
  if (error_message != nullptr) {
    *error_message = value;
  }
}

bool ReadToken(std::istream & stream, std::string * token)
{
  token->clear();
  while (stream.good()) {
    stream >> std::ws;
    if (stream.peek() == '#') {
      stream.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
      continue;
    }
    return static_cast<bool>(stream >> *token);
  }
  return false;
}

bool ParsePositiveSize(
  const std::string & value,
  std::size_t * output,
  std::string * error_message)
{
  try {
    std::size_t parsed_characters = 0;
    const auto parsed = std::stoull(value, &parsed_characters);
    if (parsed == 0 || parsed_characters != value.size()) {
      SetError(error_message, "invalid PGM dimension: " + value);
      return false;
    }
    *output = static_cast<std::size_t>(parsed);
    return true;
  } catch (const std::exception &) {
    SetError(error_message, "invalid PGM dimension: " + value);
    return false;
  }
}

std::int8_t PixelToOccupancy(
  const std::uint8_t pixel,
  const PgmMapConfig & config)
{
  if (pixel <= config.occupied_pixel_threshold) {
    return 100;
  }
  if (pixel >= config.free_pixel_threshold) {
    return 0;
  }
  return -1;
}

}  // namespace

bool LoadPgmAsOccupancyGrid(
  const std::string & path,
  const PgmMapConfig & config,
  const builtin_interfaces::msg::Time & stamp,
  nav_msgs::msg::OccupancyGrid * output,
  std::string * error_message)
{
  if (path.empty() || output == nullptr) {
    SetError(error_message, "PGM path is empty or output grid is null");
    return false;
  }
  if (config.resolution <= 0.0 ||
    config.occupied_pixel_threshold >= config.free_pixel_threshold)
  {
    SetError(error_message, "invalid map resolution or pixel thresholds");
    return false;
  }

  std::ifstream stream(path, std::ios::binary);
  if (!stream.is_open()) {
    SetError(error_message, "failed to open PGM file: " + path);
    return false;
  }

  std::string magic;
  std::string width_token;
  std::string height_token;
  std::string max_value_token;
  if (!ReadToken(stream, &magic) ||
    !ReadToken(stream, &width_token) ||
    !ReadToken(stream, &height_token) ||
    !ReadToken(stream, &max_value_token))
  {
    SetError(error_message, "incomplete PGM header: " + path);
    return false;
  }
  if (magic != "P5" && magic != "P2") {
    SetError(error_message, "unsupported PGM format '" + magic + "'; expected P5 or P2");
    return false;
  }

  std::size_t width = 0;
  std::size_t height = 0;
  std::size_t max_value = 0;
  if (!ParsePositiveSize(width_token, &width, error_message) ||
    !ParsePositiveSize(height_token, &height, error_message) ||
    !ParsePositiveSize(max_value_token, &max_value, error_message))
  {
    return false;
  }
  if (width > std::numeric_limits<std::uint32_t>::max() ||
    height > std::numeric_limits<std::uint32_t>::max() || max_value != 255 ||
    width > std::numeric_limits<std::size_t>::max() / height)
  {
    SetError(error_message, "unsupported PGM dimensions or max value");
    return false;
  }

  const std::size_t pixel_count = width * height;
  std::vector<std::uint8_t> pixels(pixel_count);
  if (magic == "P5") {
    char separator = '\0';
    stream.get(separator);
    if (!std::isspace(static_cast<unsigned char>(separator))) {
      SetError(error_message, "missing PGM binary-data separator");
      return false;
    }
    stream.read(
      reinterpret_cast<char *>(pixels.data()),
      static_cast<std::streamsize>(pixels.size()));
    if (stream.gcount() != static_cast<std::streamsize>(pixels.size())) {
      SetError(error_message, "PGM pixel data is truncated");
      return false;
    }
  } else {
    for (std::size_t index = 0; index < pixel_count; ++index) {
      std::string pixel_token;
      if (!ReadToken(stream, &pixel_token)) {
        SetError(error_message, "PGM pixel data is truncated");
        return false;
      }
      try {
        const auto value = std::stoul(pixel_token);
        if (value > 255) {
          SetError(error_message, "PGM pixel is outside [0, 255]");
          return false;
        }
        pixels[index] = static_cast<std::uint8_t>(value);
      } catch (const std::exception &) {
        SetError(error_message, "invalid PGM pixel: " + pixel_token);
        return false;
      }
    }
  }

  nav_msgs::msg::OccupancyGrid grid;
  grid.header.stamp = stamp;
  grid.header.frame_id = config.frame_id;
  grid.info.map_load_time = stamp;
  grid.info.resolution = static_cast<float>(config.resolution);
  grid.info.width = static_cast<std::uint32_t>(width);
  grid.info.height = static_cast<std::uint32_t>(height);
  grid.info.origin.position.x = config.origin_x;
  grid.info.origin.position.y = config.origin_y;
  grid.info.origin.orientation.z = std::sin(config.origin_yaw * 0.5);
  grid.info.origin.orientation.w = std::cos(config.origin_yaw * 0.5);
  grid.data.resize(pixel_count);

  // PGM starts at the upper-left; OccupancyGrid starts at the lower-left.
  for (std::size_t grid_y = 0; grid_y < height; ++grid_y) {
    const std::size_t image_y = height - grid_y - 1;
    for (std::size_t x = 0; x < width; ++x) {
      grid.data[grid_y * width + x] =
        PixelToOccupancy(pixels[image_y * width + x], config);
    }
  }

  *output = std::move(grid);
  return true;
}

}  // namespace nautilus_planner
