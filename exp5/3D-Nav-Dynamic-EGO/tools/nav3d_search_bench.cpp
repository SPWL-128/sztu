// 实验5 阶段2：不同全局规划算法（A* vs JPS）效果对比的 ROS-free 基准工具。
//
// 直接调用 nav3d::planner::AStar3D / Jps3D（IPathSearcher::search），绕开 bridge/demo 的
// ground searcher 替换，从而在 2D/3D 下公平对比两算法：迭代数、墙钟耗时、路径长度、成功率。
//
// 用法示例：
//   nav3d_search_bench --map <building2_9.pcd> --mode 3d --algorithm both \
//     --pairs 50 --seed 7 --resolution 0.5 --csv out.csv
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav3d/map/i_map.h"
#include "nav3d/map/map_builder.h"
#include "nav3d/map/octomap_manager.h"
#include "nav3d/map/pcd_loader.h"
#include "nav3d/map/voxel_grid_map.h"
#include "nav3d/planner/path_searching/astar_3d.h"
#include "nav3d/planner/path_searching/jps_3d.h"

namespace {

enum class MapBackend { Voxel, Octomap };
enum class AlgoChoice { AStar, Jps, Both };

struct Options {
  std::string pcd_path;
  std::string csv_path;
  std::string pairs_file;
  MapBackend backend = MapBackend::Voxel;
  nav3d::planner::PlanningMode mode = nav3d::planner::PlanningMode::Mode3D;
  AlgoChoice algorithm = AlgoChoice::Both;
  double resolution = 0.5;
  int min_points_per_voxel = 1;
  int min_cluster_voxels = 1;
  int pairs = 50;
  unsigned seed = 7;
  double min_distance = 5.0;
  int max_iterations = 200000;
  bool allow_diagonal = true;
  bool warmup = true;
  std::optional<double> z_plane;
};

const char* toString(MapBackend b) { return b == MapBackend::Octomap ? "octomap" : "voxel"; }
const char* toString(nav3d::planner::PlanningMode m)
{
  return m == nav3d::planner::PlanningMode::Mode2D ? "2d" : "3d";
}
const char* toString(nav3d::planner::SearchAlgorithm a)
{
  return a == nav3d::planner::SearchAlgorithm::Jps ? "jps" : "astar";
}
const char* toString(nav3d::planner::SearchStatus s)
{
  switch (s) {
    case nav3d::planner::SearchStatus::Success: return "success";
    case nav3d::planner::SearchStatus::NoPath: return "no_path";
    case nav3d::planner::SearchStatus::InvalidInput: return "invalid_input";
    case nav3d::planner::SearchStatus::IterationLimit: return "iteration_limit";
  }
  return "unknown";
}

std::string nextArg(int& i, int argc, char** argv, const std::string& opt)
{
  if (i + 1 >= argc) throw std::invalid_argument(opt + " expects a value");
  return argv[++i];
}

double parseDouble(const std::string& v, const std::string& opt)
{
  try {
    std::size_t consumed = 0;
    const double parsed = std::stod(v, &consumed);
    if (consumed != v.size()) throw std::invalid_argument("trailing");
    return parsed;
  } catch (const std::exception&) {
    throw std::invalid_argument(opt + " expects a numeric value");
  }
}

int parseInt(const std::string& v, const std::string& opt)
{
  try {
    std::size_t consumed = 0;
    const int parsed = std::stoi(v, &consumed);
    if (consumed != v.size()) throw std::invalid_argument("trailing");
    return parsed;
  } catch (const std::exception&) {
    throw std::invalid_argument(opt + " expects an integer value");
  }
}

void printUsage()
{
  std::cout
    << "Usage: nav3d_search_bench [options] <map.pcd>\n\n"
    << "  --map PATH                 PCD path (positional also accepted)\n"
    << "  --map-backend voxel|octomap  planning map, default voxel\n"
    << "  --mode 2d|3d               search mode, default 3d\n"
    << "  --algorithm astar|jps|both default both\n"
    << "  --resolution M             voxel resolution, default 0.5\n"
    << "  --pairs N                  random start/goal pairs, default 50\n"
    << "  --seed N                   RNG seed, default 7\n"
    << "  --min-distance M           min start-goal separation, default 5.0\n"
    << "  --max-iterations N         searcher iteration cap, default 200000\n"
    << "  --z-plane Z                fixed z for 2d mode (default: bounds.min.z + resolution)\n"
    << "  --pairs-file PATH          read fixed pairs: one 'sx sy sz gx gy gz' per line\n"
    << "  --no-diagonal              forbid diagonal moves\n"
    << "  --no-warmup                skip warmup calls\n"
    << "  --csv PATH                 write per-run CSV\n";
}

Options parseOptions(int argc, char** argv)
{
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") { printUsage(); std::exit(0); }
    else if (arg == "--map") o.pcd_path = nextArg(i, argc, argv, arg);
    else if (arg == "--map-backend") {
      const auto v = nextArg(i, argc, argv, arg);
      if (v == "voxel") o.backend = MapBackend::Voxel;
      else if (v == "octomap") o.backend = MapBackend::Octomap;
      else throw std::invalid_argument("--map-backend expects voxel|octomap");
    } else if (arg == "--mode") {
      const auto v = nextArg(i, argc, argv, arg);
      if (v == "2d") o.mode = nav3d::planner::PlanningMode::Mode2D;
      else if (v == "3d") o.mode = nav3d::planner::PlanningMode::Mode3D;
      else throw std::invalid_argument("--mode expects 2d|3d");
    } else if (arg == "--algorithm") {
      const auto v = nextArg(i, argc, argv, arg);
      if (v == "astar") o.algorithm = AlgoChoice::AStar;
      else if (v == "jps") o.algorithm = AlgoChoice::Jps;
      else if (v == "both") o.algorithm = AlgoChoice::Both;
      else throw std::invalid_argument("--algorithm expects astar|jps|both");
    } else if (arg == "--resolution") o.resolution = parseDouble(nextArg(i, argc, argv, arg), arg);
    else if (arg == "--min-points-per-voxel") o.min_points_per_voxel = parseInt(nextArg(i, argc, argv, arg), arg);
    else if (arg == "--min-cluster-voxels") o.min_cluster_voxels = parseInt(nextArg(i, argc, argv, arg), arg);
    else if (arg == "--pairs") o.pairs = parseInt(nextArg(i, argc, argv, arg), arg);
    else if (arg == "--seed") o.seed = static_cast<unsigned>(parseInt(nextArg(i, argc, argv, arg), arg));
    else if (arg == "--min-distance") o.min_distance = parseDouble(nextArg(i, argc, argv, arg), arg);
    else if (arg == "--max-iterations") o.max_iterations = parseInt(nextArg(i, argc, argv, arg), arg);
    else if (arg == "--z-plane") o.z_plane = parseDouble(nextArg(i, argc, argv, arg), arg);
    else if (arg == "--pairs-file") o.pairs_file = nextArg(i, argc, argv, arg);
    else if (arg == "--csv") o.csv_path = nextArg(i, argc, argv, arg);
    else if (arg == "--no-diagonal") o.allow_diagonal = false;
    else if (arg == "--no-warmup") o.warmup = false;
    else if (!arg.empty() && arg[0] == '-') throw std::invalid_argument("unknown option: " + arg);
    else o.pcd_path = arg;
  }
  if (o.resolution <= 0.0) throw std::invalid_argument("--resolution must be positive");
  if (o.pairs <= 0) throw std::invalid_argument("--pairs must be positive");
  if (o.max_iterations <= 0) throw std::invalid_argument("--max-iterations must be positive");
  return o;
}

struct Pair {
  nav3d::common::Point3D start;
  nav3d::common::Point3D goal;
};

bool freeAt(const nav3d::map::IMap& map, const nav3d::common::Point3D& p)
{
  return map.isInBounds(p) && map.isFree(p);
}

std::vector<Pair> loadPairsFile(const std::string& path)
{
  std::ifstream in(path);
  if (!in) throw std::runtime_error("failed to open pairs file: " + path);
  std::vector<Pair> pairs;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream ss(line);
    Pair p;
    if (ss >> p.start.x >> p.start.y >> p.start.z >> p.goal.x >> p.goal.y >> p.goal.z) {
      pairs.push_back(p);
    } else {
      throw std::runtime_error("bad pairs line (need 6 numbers): " + line);
    }
  }
  return pairs;
}

std::vector<Pair> samplePairs(
  const nav3d::map::IMap& map,
  const Options& o,
  double plane_z)
{
  const auto bounds = map.getBounds();
  std::mt19937 rng(o.seed);
  std::uniform_real_distribution<double> dx(bounds.min.x, bounds.max.x);
  std::uniform_real_distribution<double> dy(bounds.min.y, bounds.max.y);
  std::uniform_real_distribution<double> dz(bounds.min.z, bounds.max.z);

  std::vector<Pair> pairs;
  const long long max_attempts = static_cast<long long>(o.pairs) * 4000 + 10000;
  for (long long attempt = 0; attempt < max_attempts &&
       static_cast<int>(pairs.size()) < o.pairs; ++attempt) {
    nav3d::common::Point3D s{dx(rng), dy(rng), o.mode == nav3d::planner::PlanningMode::Mode2D ? plane_z : dz(rng)};
    nav3d::common::Point3D g{dx(rng), dy(rng), o.mode == nav3d::planner::PlanningMode::Mode2D ? plane_z : dz(rng)};
    if (!freeAt(map, s) || !freeAt(map, g)) continue;
    if (nav3d::common::distance(s, g) < o.min_distance) continue;
    pairs.push_back({s, g});
  }
  return pairs;
}

struct RunRecord {
  int pair = 0;
  nav3d::planner::SearchAlgorithm algorithm = nav3d::planner::SearchAlgorithm::AStar;
  nav3d::planner::SearchStatus status = nav3d::planner::SearchStatus::NoPath;
  int iterations = 0;
  double path_cost_m = 0.0;
  double path_len_m = 0.0;
  double wall_ms = 0.0;
};

RunRecord runOne(
  const nav3d::planner::IPathSearcher& searcher,
  nav3d::planner::SearchAlgorithm algorithm,
  const nav3d::map::IMap& map,
  const Pair& pair,
  int pair_index,
  const nav3d::planner::SearchOptions& opts)
{
  const auto t0 = std::chrono::steady_clock::now();
  const auto result = searcher.search(map, pair.start, pair.goal, opts);
  const auto t1 = std::chrono::steady_clock::now();
  double len = 0.0;
  for (std::size_t i = 1; i < result.path.size(); ++i) {
    len += nav3d::common::distance(result.path[i - 1], result.path[i]);
  }
  RunRecord r;
  r.pair = pair_index;
  r.algorithm = algorithm;
  r.status = result.status;
  r.iterations = result.iterations;
  r.path_cost_m = result.path_cost;
  r.path_len_m = len;
  r.wall_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
  return r;
}

double median(std::vector<double> v)
{
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  const std::size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

}  // namespace

int main(int argc, char** argv)
{
  Options options;
  try {
    options = parseOptions(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << e.what() << "\n";
    return 1;
  }
  if (options.pcd_path.empty()) {
    std::cerr << "--map <pcd> is required\n";
    return 1;
  }

  nav3d::map::MapBuildConfig config;
  config.pcd_path = options.pcd_path;
  config.preprocessor.resolution = options.resolution;
  config.preprocessor.min_points_per_voxel = options.min_points_per_voxel;
  config.preprocessor.min_cluster_voxels = options.min_cluster_voxels;

  auto cloud = nav3d::map::PcdLoader::load(options.pcd_path);
  if (!cloud.ok()) {
    std::cerr << cloud.error() << "\n";
    return 1;
  }

  const auto map_build_t0 = std::chrono::steady_clock::now();
  auto voxel_build = nav3d::map::MapBuilder::buildVoxelMapFromPointCloud(cloud.value(), config);
  double voxel_build_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - map_build_t0).count();

  nav3d::map::VoxelGridMap& voxel_map = voxel_build.map;
  nav3d::map::OctomapManager octomap(options.resolution);
  double octomap_build_ms = 0.0;
  if (options.backend == MapBackend::Octomap) {
    const auto t0 = std::chrono::steady_clock::now();
    auto built = nav3d::map::OctomapManager::buildFromPointCloud(cloud.value(), config);
    if (!built.ok()) {
      std::cerr << built.error() << "\n";
      return 1;
    }
    octomap = std::move(built.value().map);
    octomap_build_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
  }

  const nav3d::map::IMap& map = options.backend == MapBackend::Octomap
    ? static_cast<const nav3d::map::IMap&>(octomap)
    : static_cast<const nav3d::map::IMap&>(voxel_map);

  const auto bounds = map.getBounds();
  const double plane_z = options.z_plane.value_or(bounds.min.z + options.resolution);

  std::cout << std::fixed << std::setprecision(4);
  std::cout << "bench_map map_backend=" << toString(options.backend)
            << " resolution=" << options.resolution
            << " raw_points=" << cloud.value().points.size()
            << " occupied_voxels=" << voxel_map.occupiedCells().size()
            << " octomap_leafs=" << octomap.occupiedLeafCount()
            << " voxel_build_ms=" << voxel_build_ms
            << " octomap_build_ms=" << octomap_build_ms
            << " bounds_min=" << bounds.min.x << "," << bounds.min.y << "," << bounds.min.z
            << " bounds_max=" << bounds.max.x << "," << bounds.max.y << "," << bounds.max.z
            << "\n";

  std::vector<Pair> pairs = options.pairs_file.empty()
    ? samplePairs(map, options, plane_z)
    : loadPairsFile(options.pairs_file);
  std::cout << "bench_pairs requested=" << options.pairs
            << " sampled=" << pairs.size()
            << " mode=" << toString(options.mode)
            << " plane_z=" << plane_z
            << " allow_diagonal=" << (options.allow_diagonal ? "true" : "false") << "\n";
  if (pairs.empty()) {
    std::cerr << "no start/goal pairs sampled\n";
    return 1;
  }

  nav3d::planner::SearchOptions opts;
  opts.mode = options.mode;
  opts.allow_diagonal = options.allow_diagonal;
  opts.max_iterations = options.max_iterations;

  nav3d::planner::AStar3D astar;
  nav3d::planner::Jps3D jps;
  const bool do_astar = options.algorithm != AlgoChoice::Jps;
  const bool do_jps = options.algorithm != AlgoChoice::AStar;

  if (options.warmup) {
    opts.algorithm = nav3d::planner::SearchAlgorithm::AStar;
    if (do_astar) astar.search(map, pairs.front().start, pairs.front().goal, opts);
    opts.algorithm = nav3d::planner::SearchAlgorithm::Jps;
    if (do_jps) jps.search(map, pairs.front().start, pairs.front().goal, opts);
  }

  std::ofstream csv_out;
  if (!options.csv_path.empty()) {
    csv_out.open(options.csv_path);
    if (!csv_out) {
      std::cerr << "failed to open csv: " << options.csv_path << "\n";
      return 1;
    }
    csv_out << "scene,map_backend,resolution,mode,algorithm,pair,status,iterations,path_cost_m,path_len_m,wall_ms\n";
    csv_out << std::fixed << std::setprecision(4);
  }

  auto emit = [&](const RunRecord& r) {
    std::cout << "run pair=" << r.pair
              << " algorithm=" << toString(r.algorithm)
              << " status=" << toString(r.status)
              << " iterations=" << r.iterations
              << " path_len_m=" << r.path_len_m
              << " wall_ms=" << r.wall_ms << std::endl;
    if (csv_out) {
      csv_out << options.pcd_path << "," << toString(options.backend) << ","
              << options.resolution << "," << toString(options.mode) << ","
              << toString(r.algorithm) << "," << r.pair << ","
              << toString(r.status) << "," << r.iterations << ","
              << r.path_cost_m << "," << r.path_len_m << "," << r.wall_ms << "\n";
      csv_out.flush();
    }
  };

  std::vector<RunRecord> records;
  records.reserve(pairs.size() * 2);
  for (std::size_t i = 0; i < pairs.size(); ++i) {
    const int idx = static_cast<int>(i);
    if (do_astar) {
      records.push_back(runOne(astar, nav3d::planner::SearchAlgorithm::AStar, map, pairs[i], idx, opts));
      emit(records.back());
    }
    if (do_jps) {
      records.push_back(runOne(jps, nav3d::planner::SearchAlgorithm::Jps, map, pairs[i], idx, opts));
      emit(records.back());
    }
  }

  // Per-algorithm summary.
  for (nav3d::planner::SearchAlgorithm algo :
       {nav3d::planner::SearchAlgorithm::AStar, nav3d::planner::SearchAlgorithm::Jps}) {
    if (algo == nav3d::planner::SearchAlgorithm::AStar && !do_astar) continue;
    if (algo == nav3d::planner::SearchAlgorithm::Jps && !do_jps) continue;
    int runs = 0, success = 0;
    std::vector<double> iters, times, lens;
    for (const auto& r : records) {
      if (r.algorithm != algo) continue;
      ++runs;
      if (r.status == nav3d::planner::SearchStatus::Success) {
        ++success;
        iters.push_back(r.iterations);
        times.push_back(r.wall_ms);
        lens.push_back(r.path_len_m);
      }
    }
    double mean_i = 0.0, mean_t = 0.0, mean_l = 0.0;
    for (double v : iters) mean_i += v;
    for (double v : times) mean_t += v;
    for (double v : lens) mean_l += v;
    const double n = std::max<std::size_t>(1, iters.size());
    std::cout << "summary algorithm=" << toString(algo)
              << " runs=" << runs
              << " success=" << success
              << " success_rate=" << (runs ? double(success) / runs : 0.0)
              << " mean_iter=" << mean_i / n
              << " median_iter=" << median(iters)
              << " mean_ms=" << mean_t / n
              << " median_ms=" << median(times)
              << " mean_path_m=" << mean_l / n << "\n";
  }

  if (csv_out) {
    std::cout << "saved_csv=" << options.csv_path << " rows=" << records.size() << "\n";
  }

  return 0;
}
