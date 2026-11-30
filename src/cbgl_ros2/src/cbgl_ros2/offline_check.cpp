/*
 * cbgl_ros2 - offline check harness
 *
 * Copyright 2026 <the port's authors>
 *
 * Runs CBGL's global localisation on recorded data, with no ROS runtime and no
 * ROS message types. Input:
 *
 *   map   a PGM image plus the map_server YAML beside it (resolution, origin,
 *         mode, negate, occupied_thresh, free_thresh);
 *   scan  a JSON file carrying the recorded frames.
 *
 * The JSON shape is the one real_data/realscan.json has:
 *
 *   { "/scan": { "stats": { "beams": 1000, "angle_max_deg": 180.0, ... },
 *                "sectors": [...],
 *                "frames": [ [ 3.14, 3.15, null, ... ], ... ],
 *                "angle_min": -3.1415927410125732,
 *                "angle_increment": 0.0062831854447722435,
 *                "range_min": 0.15, "range_max": 50.0,
 *                "frame_id": "laser" } }
 *
 * Non-finite returns appear as JSON's Infinity / -Infinity / NaN, which are not
 * standard JSON; the reader here accepts them, and accepts null as "no return".
 *
 * Output: the best pose, the ranked candidates with their CAER scores before
 * and after refinement, the number of candidate clusters, and the wall-clock
 * time.
 *
 * See tools/README-port.md for the exact command lines.
 */

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "cbgl_ros2/cbgl_core.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace
{

/*******************************************************************************
 * A JSON value, and just enough parser to read the scan file.
 *
 * It is written here rather than pulled in because the file uses the
 * non-standard Infinity literal, and because the harness is meant to build with
 * nothing but a compiler, CGAL and FFTW3.
 */
struct JsonValue
{
  enum class Type { Null, Bool, Number, String, Array, Object };

  Type type = Type::Null;
  bool boolean = false;
  double number = 0.0;
  std::string str;
  std::vector<JsonValue> array;

  /* An object's members are held as two parallel vectors rather than a vector
   * of std::pair<std::string, JsonValue>: std::vector allows an incomplete
   * element type (C++17), std::pair does not, and JsonValue is incomplete
   * inside its own definition. */
  std::vector<std::string> keys;
  std::vector<JsonValue> values;

  const JsonValue * find(const std::string & key) const
  {
    for (std::size_t i = 0; i < keys.size(); i++)
    {
      if (keys[i] == key)
        return &values[i];
    }
    return nullptr;
  }

  bool is_number() const { return type == Type::Number; }
  bool is_array() const { return type == Type::Array; }
  bool is_object() const { return type == Type::Object; }
  bool is_string() const { return type == Type::String; }
};

class JsonParser
{
public:
  explicit JsonParser(const std::string & text) : text_(text) {}

  JsonValue parse()
  {
    skip_ws();
    JsonValue v = parse_value();
    skip_ws();
    if (pos_ != text_.size())
      fail("trailing characters after the top-level value");
    return v;
  }

private:
  [[noreturn]] void fail(const std::string & what) const
  {
    std::size_t line = 1;
    for (std::size_t i = 0; i < pos_ && i < text_.size(); i++)
    {
      if (text_[i] == '\n')
        line++;
    }
    throw std::runtime_error("JSON parse error at line " + std::to_string(line) + ": " + what);
  }

  void skip_ws()
  {
    while (pos_ < text_.size() &&
      (text_[pos_] == ' ' || text_[pos_] == '\t' || text_[pos_] == '\n' || text_[pos_] == '\r'))
    {
      pos_++;
    }
  }

  char peek() const
  {
    if (pos_ >= text_.size())
      throw std::runtime_error("JSON parse error: unexpected end of input");
    return text_[pos_];
  }

  void expect(char c)
  {
    skip_ws();
    if (pos_ >= text_.size() || text_[pos_] != c)
      fail(std::string("expected '") + c + "'");
    pos_++;
  }

  bool consume_literal(const char * lit)
  {
    const std::size_t n = std::strlen(lit);
    if (text_.compare(pos_, n, lit) == 0)
    {
      pos_ += n;
      return true;
    }
    return false;
  }

  JsonValue parse_value()
  {
    skip_ws();
    const char c = peek();

    if (c == '{')
      return parse_object();
    if (c == '[')
      return parse_array();
    if (c == '"')
    {
      JsonValue v;
      v.type = JsonValue::Type::String;
      v.str = parse_string();
      return v;
    }
    if (consume_literal("true"))
    {
      JsonValue v;
      v.type = JsonValue::Type::Bool;
      v.boolean = true;
      return v;
    }
    if (consume_literal("false"))
    {
      JsonValue v;
      v.type = JsonValue::Type::Bool;
      v.boolean = false;
      return v;
    }
    if (consume_literal("null"))
    {
      JsonValue v;
      v.type = JsonValue::Type::Null;
      return v;
    }
    /* The non-standard literals the recorder writes. */
    if (consume_literal("Infinity") || consume_literal("+Infinity"))
    {
      JsonValue v;
      v.type = JsonValue::Type::Number;
      v.number = std::numeric_limits<double>::infinity();
      return v;
    }
    if (consume_literal("-Infinity"))
    {
      JsonValue v;
      v.type = JsonValue::Type::Number;
      v.number = -std::numeric_limits<double>::infinity();
      return v;
    }
    if (consume_literal("NaN"))
    {
      JsonValue v;
      v.type = JsonValue::Type::Number;
      v.number = std::numeric_limits<double>::quiet_NaN();
      return v;
    }

    return parse_number();
  }

  JsonValue parse_number()
  {
    skip_ws();
    const std::size_t start = pos_;
    if (pos_ < text_.size() && (text_[pos_] == '-' || text_[pos_] == '+'))
      pos_++;
    while (pos_ < text_.size() &&
      (std::isdigit(static_cast<unsigned char>(text_[pos_])) || text_[pos_] == '.' ||
      text_[pos_] == 'e' || text_[pos_] == 'E' || text_[pos_] == '+' || text_[pos_] == '-'))
    {
      pos_++;
    }
    if (pos_ == start)
      fail("expected a value");
    JsonValue v;
    v.type = JsonValue::Type::Number;
    try
    {
      v.number = std::stod(text_.substr(start, pos_ - start));
    }
    catch (const std::exception &)
    {
      fail("malformed number");
    }
    return v;
  }

  std::string parse_string()
  {
    expect('"');
    std::string out;
    while (true)
    {
      if (pos_ >= text_.size())
        fail("unterminated string");
      const char c = text_[pos_++];
      if (c == '"')
        break;
      if (c != '\\')
      {
        out.push_back(c);
        continue;
      }
      if (pos_ >= text_.size())
        fail("unterminated escape");
      const char e = text_[pos_++];
      switch (e)
      {
        case '"': out.push_back('"'); break;
        case '\\': out.push_back('\\'); break;
        case '/': out.push_back('/'); break;
        case 'b': out.push_back('\b'); break;
        case 'f': out.push_back('\f'); break;
        case 'n': out.push_back('\n'); break;
        case 'r': out.push_back('\r'); break;
        case 't': out.push_back('\t'); break;
        case 'u':
        {
          if (pos_ + 4 > text_.size())
            fail("truncated \\u escape");
          const std::string hex = text_.substr(pos_, 4);
          pos_ += 4;
          const unsigned int code = static_cast<unsigned int>(std::stoul(hex, nullptr, 16));
          /* Only the ASCII range is kept; the scan file needs no more. */
          if (code < 0x80)
            out.push_back(static_cast<char>(code));
          else
            out.push_back('?');
          break;
        }
        default:
          fail("unknown escape");
      }
    }
    return out;
  }

  JsonValue parse_array()
  {
    JsonValue v;
    v.type = JsonValue::Type::Array;
    expect('[');
    skip_ws();
    if (peek() == ']')
    {
      pos_++;
      return v;
    }
    while (true)
    {
      v.array.push_back(parse_value());
      skip_ws();
      const char c = peek();
      if (c == ',')
      {
        pos_++;
        continue;
      }
      if (c == ']')
      {
        pos_++;
        break;
      }
      fail("expected ',' or ']'");
    }
    return v;
  }

  JsonValue parse_object()
  {
    JsonValue v;
    v.type = JsonValue::Type::Object;
    expect('{');
    skip_ws();
    if (peek() == '}')
    {
      pos_++;
      return v;
    }
    while (true)
    {
      skip_ws();
      std::string key = parse_string();
      expect(':');
      JsonValue value = parse_value();
      v.keys.push_back(std::move(key));
      v.values.push_back(std::move(value));
      skip_ws();
      const char c = peek();
      if (c == ',')
      {
        pos_++;
        continue;
      }
      if (c == '}')
      {
        pos_++;
        break;
      }
      fail("expected ',' or '}'");
    }
    return v;
  }

  const std::string & text_;
  std::size_t pos_ = 0;
};

/*******************************************************************************
 * A P5 (binary) or P2 (ASCII) PGM, as map_server reads it.
 */
struct Pgm
{
  unsigned int width = 0;
  unsigned int height = 0;
  unsigned int maxval = 0;
  std::vector<unsigned char> pixels;
};

Pgm read_pgm(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in)
    throw std::runtime_error("cannot open " + path);

  std::string magic;
  in >> magic;
  if (magic != "P5" && magic != "P2")
    throw std::runtime_error(path + ": only P5 and P2 PGM are supported, got " + magic);

  /* Skip comments and read the header tokens. */
  auto next_token = [&in]() -> std::string
    {
      std::string token;
      while (in >> token)
      {
        if (!token.empty() && token[0] == '#')
        {
          std::string rest;
          std::getline(in, rest);
          continue;
        }
        return token;
      }
      throw std::runtime_error("unexpected end of PGM header");
    };

  Pgm pgm;
  pgm.width = static_cast<unsigned int>(std::stoul(next_token()));
  pgm.height = static_cast<unsigned int>(std::stoul(next_token()));
  pgm.maxval = static_cast<unsigned int>(std::stoul(next_token()));
  if (pgm.width == 0 || pgm.height == 0)
    throw std::runtime_error(path + ": zero-sized image");
  if (pgm.maxval > 255)
    throw std::runtime_error(path + ": 16-bit PGM is not supported");

  const std::size_t count = static_cast<std::size_t>(pgm.width) * pgm.height;
  pgm.pixels.resize(count);

  if (magic == "P5")
  {
    /* Exactly one whitespace byte separates the header from the raster. */
    in.get();
    in.read(reinterpret_cast<char *>(pgm.pixels.data()), static_cast<std::streamsize>(count));
    if (static_cast<std::size_t>(in.gcount()) != count)
      throw std::runtime_error(path + ": truncated raster");
  }
  else
  {
    for (std::size_t i = 0; i < count; i++)
      pgm.pixels[i] = static_cast<unsigned char>(std::stoul(next_token()));
  }

  return pgm;
}

/*******************************************************************************
 * The flat YAML map_server writes. Values are scalars or [a, b, c] lists.
 */
std::map<std::string, std::string> read_map_yaml(const std::string & path)
{
  std::ifstream in(path);
  if (!in)
    throw std::runtime_error("cannot open " + path);

  std::map<std::string, std::string> out;
  std::string line;
  while (std::getline(in, line))
  {
    const std::size_t hash = line.find('#');
    if (hash != std::string::npos)
      line = line.substr(0, hash);
    const std::size_t colon = line.find(':');
    if (colon == std::string::npos)
      continue;
    std::string key = line.substr(0, colon);
    std::string value = line.substr(colon + 1);
    auto trim = [](std::string & s)
      {
        while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front())))
          s.erase(s.begin());
        while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back())))
          s.pop_back();
      };
    trim(key);
    trim(value);
    if (!key.empty())
      out[key] = value;
  }
  return out;
}

std::string yaml_scalar(const std::map<std::string, std::string> & y,
  const std::string & key, const std::string & fallback)
{
  const auto it = y.find(key);
  return it == y.end() ? fallback : it->second;
}

std::vector<double> yaml_list(const std::string & text)
{
  std::vector<double> out;
  const std::size_t open = text.find('[');
  const std::size_t close = text.rfind(']');
  if (open == std::string::npos || close == std::string::npos || close <= open)
    return out;
  std::stringstream ss(text.substr(open + 1, close - open - 1));
  std::string item;
  while (std::getline(ss, item, ','))
    out.push_back(std::stod(item));
  return out;
}

/*******************************************************************************
 * @brief map_server's TRINARY classification.
 *
 *   occ = (255 - pixel) / 255; negate flips it;
 *   occ > occupied_thresh -> 100; occ < free_thresh -> 0; else -1.
 *
 * This matters more than it looks. A standard SLAM map writes 205 for unknown,
 * and (255 - 205) / 255 = 0.196. With the free_thresh of 0.25 that
 * real_data/my_map_20260922.yaml carries, every one of those unknown pixels
 * classifies as FREE, so CBGL disperses hypotheses over the unmapped area
 * around the building as well as inside it. With free_thresh 0.196 -- what
 * gmapping writes for exactly this reason -- they classify as unknown instead.
 *
 * The rows are flipped on the way in: an OccupancyGrid's row 0 is the row at
 * origin_y, i.e. the BOTTOM row of the image, which is why map_server indexes
 * its output as x + (height - y - 1) * width. Getting this wrong puts the map
 * upside down, which an offline check against a known pose catches immediately.
 */
cbgl_ros2::Grid grid_from_pgm(const Pgm & pgm, double resolution,
  double origin_x, double origin_y,
  double occupied_thresh, double free_thresh, int negate,
  std::map<int, std::size_t> * histogram)
{
  cbgl_ros2::Grid grid;
  grid.width = pgm.width;
  grid.height = pgm.height;
  grid.resolution = resolution;
  grid.origin_x = origin_x;
  grid.origin_y = origin_y;
  grid.cells.assign(static_cast<std::size_t>(pgm.width) * pgm.height, -1);

  for (unsigned int y = 0; y < pgm.height; y++)
  {
    for (unsigned int x = 0; x < pgm.width; x++)
    {
      const unsigned char pixel = pgm.pixels[static_cast<std::size_t>(y) * pgm.width + x];

      double occ = (255.0 - static_cast<double>(pixel)) / 255.0;
      if (negate)
        occ = 1.0 - occ;
      int8_t state;
      if (occ > occupied_thresh)
        state = 100;
      else if (occ < free_thresh)
        state = 0;
      else
        state = -1;

      const std::size_t row = pgm.height - 1 - y;
      grid.cells[row * pgm.width + x] = state;
      if (histogram != nullptr)
        (*histogram)[state]++;
    }
  }

  return grid;
}

/*******************************************************************************
 * The recorded scans.
 */
struct ScanFile
{
  std::vector<std::vector<double>> frames;
  double angle_min = 0.0;
  double angle_increment = 0.0;
  double angle_max_deg = 0.0;
  double range_min = 0.0;
  double range_max = 0.0;
  std::string frame_id;
  bool have_angle_max_deg = false;
};

ScanFile read_scan_file(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in)
    throw std::runtime_error("cannot open " + path);
  std::stringstream buffer;
  buffer << in.rdbuf();

  const JsonValue root = JsonParser(buffer.str()).parse();
  if (!root.is_object())
    throw std::runtime_error(path + ": the top level is not an object");

  const JsonValue * scan = root.find("/scan");
  if (scan == nullptr)
    scan = &root;
  if (!scan->is_object())
    throw std::runtime_error(path + ": no \"/scan\" object");

  ScanFile out;

  if (const JsonValue * v = scan->find("angle_min"))
    out.angle_min = v->number;
  if (const JsonValue * v = scan->find("angle_increment"))
    out.angle_increment = v->number;
  if (const JsonValue * v = scan->find("range_min"))
    out.range_min = v->number;
  if (const JsonValue * v = scan->find("range_max"))
    out.range_max = v->number;
  if (const JsonValue * v = scan->find("frame_id"))
    out.frame_id = v->str;
  if (const JsonValue * stats = scan->find("stats"))
  {
    if (const JsonValue * v = stats->find("angle_max_deg"))
    {
      out.angle_max_deg = v->number;
      out.have_angle_max_deg = true;
    }
    if (const JsonValue * v = stats->find("range_min"))
      out.range_min = v->number;
    if (const JsonValue * v = stats->find("range_max"))
      out.range_max = v->number;
  }

  const JsonValue * frames = scan->find("frames");
  if (frames == nullptr || !frames->is_array())
    throw std::runtime_error(path + ": no \"frames\" array");

  out.frames.reserve(frames->array.size());
  for (const JsonValue & f : frames->array)
  {
    if (!f.is_array())
      throw std::runtime_error(path + ": a frame is not an array");
    std::vector<double> frame;
    frame.reserve(f.array.size());
    for (const JsonValue & r : f.array)
    {
      if (r.is_number())
        frame.push_back(r.number);
      else
        frame.push_back(std::numeric_limits<double>::quiet_NaN());
    }
    out.frames.push_back(std::move(frame));
  }

  return out;
}

/*******************************************************************************
 * Building a scan from a frame, with the beam sub-range the caller asked for.
 *
 * The declared angular end matters: a LaserScan's angle_max is a field of its
 * own, and a driver that declares a full turn over N beams may still report
 * angle_max = +pi rather than angle_min + (N-1) * increment. CBGL uses the
 * declared value (cbgl.cpp:1999-2000), so the harness reproduces it from the
 * file's stats when the full frame is used, and derives it from the beams when
 * a sub-range is used.
 */
cbgl_ros2::Scan scan_from_frame(const ScanFile & sf,
  const std::vector<double> & frame,
  std::size_t beam_start, std::size_t beam_end, bool full_frame,
  const std::string & frame_id)
{
  cbgl_ros2::Scan scan;
  scan.ranges.assign(frame.begin() + static_cast<long>(beam_start),
    frame.begin() + static_cast<long>(beam_end) + 1);
  scan.angle_min = sf.angle_min + static_cast<double>(beam_start) * sf.angle_increment;
  scan.angle_increment = sf.angle_increment;
  scan.range_min = sf.range_min;
  scan.range_max = sf.range_max;
  scan.frame_id = frame_id;

  if (full_frame && sf.have_angle_max_deg)
    scan.angle_max = sf.angle_max_deg * M_PI / 180.0;
  else
    scan.angle_max = scan.last_beam_angle();

  return scan;
}

/*******************************************************************************
 * SYNTHETIC: fills the blind sector by mirroring the measured arc through the
 * sensor, so that the whole turn carries returns.
 *
 * This is not data. It exists so that the FSM refinement -- which the author
 * documents as applying to panoramic sensors only -- can be exercised
 * end-to-end from a recording whose sensor only saw part of a turn. Any pose it
 * produces must be read as "the pipeline ran", never as "the robot was here".
 */
std::vector<double> synthetic_fill_360(const cbgl_ros2::Scan & partial,
  std::size_t beams, double angle_min, double angle_increment)
{
  std::vector<double> out(beams, std::numeric_limits<double>::quiet_NaN());

  for (std::size_t i = 0; i < partial.ranges.size(); i++)
  {
    const double angle = partial.angle_min + static_cast<double>(i) * partial.angle_increment;
    const double r = partial.ranges[i];
    if (!std::isfinite(r))
      continue;

    const double wrapped = std::atan2(std::sin(angle), std::cos(angle));
    const long index = std::lround((wrapped - angle_min) / angle_increment);
    if (index >= 0 && index < static_cast<long>(beams))
      out[static_cast<std::size_t>(index)] = r;

    /* and its opposite, half a turn away */
    const double opposite = std::atan2(std::sin(wrapped + M_PI), std::cos(wrapped + M_PI));
    const long index2 = std::lround((opposite - angle_min) / angle_increment);
    if (index2 >= 0 && index2 < static_cast<long>(beams))
      out[static_cast<std::size_t>(index2)] = r;
  }

  return out;
}

/*******************************************************************************
 * SYNTHETIC: element-wise mean over several frames, ignoring non-finite
 * returns. The 30 recorded frames are all from one parked pose, so this reduces
 * noise; it does not widen the field of view.
 */
std::vector<double> merge_frames(const std::vector<std::vector<double>> & frames,
  const std::vector<std::size_t> & which)
{
  if (which.empty())
    return {};
  std::vector<double> out(frames[which[0]].size(), std::numeric_limits<double>::quiet_NaN());
  std::vector<int> counts(out.size(), 0);
  std::vector<double> sums(out.size(), 0.0);
  for (std::size_t index : which)
  {
    const std::vector<double> & f = frames[index];
    for (std::size_t i = 0; i < std::min(f.size(), out.size()); i++)
    {
      if (!std::isfinite(f[i]))
        continue;
      sums[i] += f[i];
      counts[i]++;
    }
  }
  for (std::size_t i = 0; i < out.size(); i++)
  {
    if (counts[i] > 0)
      out[i] = sums[i] / counts[i];
  }
  return out;
}

void usage()
{
  std::cout <<
    "usage: offline_check [options]\n"
    "\n"
    "  --map <file.pgm>          map image (default real_data/my_map_20260922.pgm)\n"
    "  --yaml <file.yaml>        map metadata (default the .yaml beside the .pgm)\n"
    "  --scan <file.json>        recorded scans (default real_data/realscan.json)\n"
    "  --frame <n>               which frame to localise from (default 0)\n"
    "  --all-frames              run every frame in turn\n"
    "  --beam-start <i>          first beam of the sub-range (default 0)\n"
    "  --beam-end <i>            last beam of the sub-range, inclusive\n"
    "  --merge-frames <list>     SYNTHETIC: mean of frames, e.g. all or 0,1,2\n"
    "  --fill-360                SYNTHETIC: mirror the measured arc into the\n"
    "                            blind sector so the whole turn has returns\n"
    "  --dl <n>                  positions per square metre (default 15)\n"
    "  --da <n>                  orientations per position (default 32)\n"
    "  --top-k <n>               hypotheses refined (default 10)\n"
    "  --method <m>              ray_marching | bresenham | cddt (default ray_marching)\n"
    "  --orientation <o>         upwards | downwards (default upwards)\n"
    "  --no-fsm                  sift only, no scan-match refinement\n"
    "  --rng-seed <n>            pin the hypothesis draw (default 0 = as CBGL)\n"
    "  --allow-uncentred         run even though the scan's declared coverage is\n"
    "                            not centred on the sensor heading (the ROS node\n"
    "                            refuses such a scan)\n"
    "  --truth <x> <y> <yaw_deg> report the error against a known pose\n"
    "  --free-thresh <f>         override the YAML's free_thresh\n"
    "  --occupied-thresh <f>     override the YAML's occupied_thresh\n"
    "  --dry-run                 disperse hypotheses and stop\n"
    "  --repeat <n>              run the search n times and report each timing\n"
    "  -h, --help                this text\n";
}

double deg(double rad) { return rad * 180.0 / M_PI; }

double yaw_error(double a, double b)
{
  return std::fabs(std::atan2(std::sin(a - b), std::cos(a - b)));
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string map_path = "real_data/my_map_20260922.pgm";
  std::string yaml_path;
  std::string scan_path = "real_data/realscan.json";

  long frame_index = 0;
  bool all_frames = false;
  long beam_start = -1;
  long beam_end = -1;
  bool fill_360 = false;
  bool dry_run = false;
  int repeat = 1;
  bool allow_uncentred = false;
  bool have_truth = false;
  double truth_x = 0.0, truth_y = 0.0, truth_yaw = 0.0;
  bool have_free_thresh = false;
  double free_thresh_override = 0.0;
  bool have_occupied_thresh = false;
  double occupied_thresh_override = 0.0;
  std::string merge_spec;

  cbgl_ros2::Params params;

  try
  {
    for (int i = 1; i < argc; i++)
    {
      const std::string a = argv[i];
      auto need = [&](const char * what) -> std::string
        {
          if (i + 1 >= argc)
            throw std::runtime_error(std::string("missing value for ") + what);
          return argv[++i];
        };

      if (a == "-h" || a == "--help")
      {
        usage();
        return 0;
      }
      else if (a == "--map") map_path = need("--map");
      else if (a == "--yaml") yaml_path = need("--yaml");
      else if (a == "--scan") scan_path = need("--scan");
      else if (a == "--frame") frame_index = std::stol(need("--frame"));
      else if (a == "--all-frames") all_frames = true;
      else if (a == "--beam-start") beam_start = std::stol(need("--beam-start"));
      else if (a == "--beam-end") beam_end = std::stol(need("--beam-end"));
      else if (a == "--merge-frames") merge_spec = need("--merge-frames");
      else if (a == "--fill-360") fill_360 = true;
      else if (a == "--dl") params.dl = std::stoi(need("--dl"));
      else if (a == "--da") params.da = std::stoi(need("--da"));
      else if (a == "--top-k") params.top_k_caers = std::stoi(need("--top-k"));
      else if (a == "--method") params.map_scan_method = need("--method");
      else if (a == "--orientation") params.laser_z_orientation = need("--orientation");
      else if (a == "--no-fsm") params.do_fsm = false;
      else if (a == "--rng-seed") params.rng_seed = std::stoul(need("--rng-seed"));
      else if (a == "--allow-uncentred") allow_uncentred = true;
      else if (a == "--truth")
      {
        truth_x = std::stod(need("--truth"));
        truth_y = std::stod(need("--truth"));
        truth_yaw = std::stod(need("--truth")) * M_PI / 180.0;
        have_truth = true;
      }
      else if (a == "--free-thresh")
      {
        free_thresh_override = std::stod(need("--free-thresh"));
        have_free_thresh = true;
      }
      else if (a == "--occupied-thresh")
      {
        occupied_thresh_override = std::stod(need("--occupied-thresh"));
        have_occupied_thresh = true;
      }
      else if (a == "--dry-run") dry_run = true;
      else if (a == "--repeat") repeat = std::stoi(need("--repeat"));
      else
      {
        std::cerr << "unknown option: " << a << "\n";
        usage();
        return 2;
      }
    }

    if (allow_uncentred)
      params.require_centred_coverage = false;

    /* ---- the map -------------------------------------------------------- */

    if (yaml_path.empty())
    {
      const std::size_t dot = map_path.rfind('.');
      yaml_path = (dot == std::string::npos ? map_path : map_path.substr(0, dot)) + ".yaml";
    }

    const std::map<std::string, std::string> y = read_map_yaml(yaml_path);
    const Pgm pgm = read_pgm(map_path);

    const double resolution = std::stod(yaml_scalar(y, "resolution", "0.05"));
    const std::vector<double> origin = yaml_list(yaml_scalar(y, "origin", "[0, 0, 0]"));
    const double origin_x = origin.size() > 0 ? origin[0] : 0.0;
    const double origin_y = origin.size() > 1 ? origin[1] : 0.0;
    const int negate = static_cast<int>(std::stod(yaml_scalar(y, "negate", "0")));
    const std::string mode = yaml_scalar(y, "mode", "trinary");
    const double occupied_thresh = have_occupied_thresh ? occupied_thresh_override :
      std::stod(yaml_scalar(y, "occupied_thresh", "0.65"));
    const double free_thresh = have_free_thresh ? free_thresh_override :
      std::stod(yaml_scalar(y, "free_thresh", "0.25"));

    if (mode != "trinary")
    {
      std::cerr << "warning: mode is \"" << mode <<
        "\", but only trinary is modelled; treating it as trinary\n";
    }

    std::map<int, std::size_t> histogram;
    const cbgl_ros2::Grid grid = grid_from_pgm(pgm, resolution, origin_x, origin_y,
      occupied_thresh, free_thresh, negate, &histogram);

    const double cell_area = resolution * resolution;
    std::cout << "map          : " << map_path << " (" << pgm.width << "x" << pgm.height
              << "), " << yaml_path << "\n";
    std::cout << "               resolution " << resolution << " m/cell, origin ("
              << origin_x << ", " << origin_y << "), mode " << mode << ", negate " << negate
              << "\n";
    std::cout << "               thresholds occupied " << occupied_thresh
              << ", free " << free_thresh << "\n";
    std::cout << "               cells: free " << histogram[0]
              << ", unknown " << histogram[-1]
              << ", occupied " << histogram[100] << "\n";
    std::cout << "               free area " << (histogram[0] * cell_area) << " m^2\n";
    if (free_thresh > 0.1965 && histogram[-1] == 0)
    {
      std::cout << "               note: with free_thresh " << free_thresh
                << " no pixel classifies as unknown, so the unmapped area around the\n"
                << "               building counts as free space. free_thresh 0.196 "
                   "(what gmapping writes)\n"
                << "               would exclude it. See tools/README-port.md.\n";
    }

    /* ---- the scan ------------------------------------------------------- */

    const ScanFile sf = read_scan_file(scan_path);

    std::vector<double> base_frame;
    std::vector<std::size_t> used_frames;
    if (!merge_spec.empty())
    {
      if (merge_spec == "all")
      {
        for (std::size_t i = 0; i < sf.frames.size(); i++)
          used_frames.push_back(i);
      }
      else
      {
        std::stringstream ss(merge_spec);
        std::string item;
        while (std::getline(ss, item, ','))
        {
          const std::size_t index = static_cast<std::size_t>(std::stoul(item));
          if (index >= sf.frames.size())
            throw std::runtime_error("--merge-frames index out of range");
          used_frames.push_back(index);
        }
      }
      base_frame = merge_frames(sf.frames, used_frames);
      std::cout << "scan         : SYNTHETIC merge of " << used_frames.size()
                << " frame(s) from " << scan_path << "\n";
    }

    std::vector<long> frames_to_run;
    if (all_frames)
    {
      for (std::size_t i = 0; i < sf.frames.size(); i++)
        frames_to_run.push_back(static_cast<long>(i));
    }
    else
    {
      frames_to_run.push_back(frame_index);
    }

    std::cout << "               file: " << sf.frames.size() << " frames x "
              << (sf.frames.empty() ? 0 : sf.frames[0].size()) << " beams, angle_min "
              << sf.angle_min << " rad, increment " << sf.angle_increment << " rad, range ["
              << sf.range_min << ", " << sf.range_max << "]";
    if (sf.have_angle_max_deg)
      std::cout << ", declared angle_max " << sf.angle_max_deg << " deg";
    std::cout << "\n";

    const std::size_t beams = sf.frames.empty() ? 0 : sf.frames[0].size();
    if (beams == 0)
      throw std::runtime_error("the scan file carries no beams");

    const std::size_t bs = (beam_start < 0) ? 0 : static_cast<std::size_t>(beam_start);
    const std::size_t be = (beam_end < 0) ? beams - 1 : static_cast<std::size_t>(beam_end);
    if (bs > be || be >= beams)
      throw std::runtime_error("beam sub-range out of bounds");

    const bool full_frame = (bs == 0 && be == beams - 1) && !fill_360;

    cbgl_ros2::FftwPlans plans;
    int exit_code = 0;

    for (long fi : frames_to_run)
    {
      std::vector<double> frame;
      if (!base_frame.empty())
        frame = base_frame;
      else
      {
        if (fi < 0 || static_cast<std::size_t>(fi) >= sf.frames.size())
          throw std::runtime_error("--frame out of range");
        frame = sf.frames[static_cast<std::size_t>(fi)];
      }

      cbgl_ros2::Scan scan = scan_from_frame(sf, frame, bs, be, full_frame, sf.frame_id);

      if (fill_360)
      {
        const std::vector<double> filled =
          synthetic_fill_360(scan, beams, sf.angle_min, sf.angle_increment);
        cbgl_ros2::Scan full;
        full.ranges = filled;
        full.angle_min = sf.angle_min;
        full.angle_increment = sf.angle_increment;
        full.angle_max = sf.have_angle_max_deg ? sf.angle_max_deg * M_PI / 180.0 :
          sf.angle_min + static_cast<double>(beams - 1) * sf.angle_increment;
        full.range_min = sf.range_min;
        full.range_max = sf.range_max;
        full.frame_id = sf.frame_id;
        scan = full;
      }

      std::size_t finite = 0;
      for (double r : scan.ranges)
      {
        if (std::isfinite(r))
          finite++;
      }

      const cbgl_ros2::ScanCheck check = cbgl_ros2::check_scan(scan, params);

      std::cout << "\n--- frame " << fi << " ---\n";
      std::cout << "scan         : beams [" << bs << ", " << be << "] of " << beams
                << ", " << finite << " finite returns\n";
      std::cout << "               declared coverage [" << scan.angle_min << ", "
                << scan.declared_angle_max() << "] rad = "
                << deg(scan.coverage()) << " deg, centre " << deg(check.centre_rad)
                << " deg\n";
      std::cout << "               centred " << (check.centred ? "yes" : "NO")
                << ", panoramic " << (check.panoramic ? "yes" : "NO") << "\n";
      if (!check.ok)
        std::cout << "check        : REFUSED -- " << check.reason << "\n";

      if (dry_run)
      {
        std::vector<double> poses;
        double area = 0.0;
        cbgl_ros2::disperse_hypotheses(grid, params, &poses, &area);
        std::cout << "disperse     : " << (poses.size() / 3) << " positions x " << params.da
                  << " orientations = " << (poses.size() / 3) * params.da
                  << " hypotheses over " << area << " m^2 of free space\n";
        continue;
      }

      if (!check.ok && !allow_uncentred)
      {
        std::cout << "               not running: pass --allow-uncentred to run anyway\n";
        exit_code = 1;
        continue;
      }
      if (!check.ok && allow_uncentred && params.do_fsm && !check.panoramic)
      {
        std::cout << "               the FSM refinement needs a panoramic scan, so "
                     "pass --no-fsm for a sub-range\n";
        exit_code = 1;
        continue;
      }

      for (int r = 0; r < std::max(1, repeat); r++)
      {
        const cbgl_ros2::Result result = cbgl_ros2::global_localize(grid, scan, params, &plans);

        if (!result.success)
        {
          std::cout << "result       : FAILED -- " << result.message << "\n";
          exit_code = 1;
          break;
        }

        std::cout << "disperse     : " << result.num_positions << " positions x " << params.da
                  << " orientations = " << result.num_hypotheses << " hypotheses over "
                  << result.free_area_m2 << " m^2 of free space\n";
        std::cout << "sift         : " << result.sift_ms << " ms\n";
        std::cout << "refine       : " << result.refine_ms << " ms ("
                  << result.candidates.size() << " survivors)\n";
        std::cout << "select       : " << result.select_ms << " ms\n";
        std::cout << "total        : " << result.elapsed_ms << " ms\n";
        std::cout << "best pose    : x " << result.x << "  y " << result.y
                  << "  yaw " << deg(result.yaw) << " deg  (refined "
                  << (result.refined ? "yes" : "no") << ")  caer " << result.caer << "\n";
        std::cout << "clusters     : " << result.clusters.size() << "\n";
        std::cout << "note         : " << result.message << "\n";

        if (have_truth)
        {
          const double dx = result.x - truth_x;
          const double dy = result.y - truth_y;
          std::cout << "truth        : x " << truth_x << "  y " << truth_y
                    << "  yaw " << deg(truth_yaw) << " deg\n";
          std::cout << "error        : position " << std::sqrt(dx * dx + dy * dy)
                    << " m, yaw " << deg(yaw_error(result.yaw, truth_yaw)) << " deg\n";
        }

        std::cout << "\n  rank  cl  x_sift     y_sift     yaw_sift   caer_sift"
                     "  x_refined  y_refined  yaw_ref    caer_final  fsm  dx         dy         dt\n";
        for (const cbgl_ros2::Candidate & c : result.candidates)
        {
          char line[320];
          std::snprintf(line, sizeof(line),
            "  %4d  %2d  %-10.4f %-10.4f %-10.3f %-10.3f %-10.4f %-10.4f %-10.3f "
            "%-11.3f %-4s %-10.4f %-10.4f %-10.4f",
            c.rank, c.cluster, c.x, c.y, deg(c.yaw), c.caer_sift,
            c.x_refined, c.y_refined, deg(c.yaw_refined), c.caer_final,
            c.fsm_valid ? "yes" : "no", c.dx, c.dy, c.dt);
          std::cout << line << "\n";
        }

        for (const cbgl_ros2::Cluster & cl : result.clusters)
        {
          std::cout << "  cluster " << cl.id << ": " << cl.size << " candidate(s), best rank "
                    << cl.best_rank << " at (" << cl.x << ", " << cl.y << ", "
                    << deg(cl.yaw) << " deg), caer " << cl.caer << "\n";
        }
      }
    }

    return exit_code;
  }
  catch (const std::exception & e)
  {
    std::cerr << "offline_check: " << e.what() << "\n";
    return 2;
  }
}
