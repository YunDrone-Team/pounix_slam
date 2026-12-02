#pragma once
#include <Eigen/Geometry>
#include <chrono>
#include <cstdio>
#include <fcntl.h>
#include <fstream>
#include <json/json.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

// Optional operator diagnostics on tmpfs. The advisory lock expires with this
// process.
class MatchObservation {
  const std::string dir = "/run/drone3plot-match/";
  int fd = -1;
  Json::Value state;
  std::chrono::steady_clock::time_point started;
  static double now() {
    return std::chrono::duration<double>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
  }
  static std::string identity(const std::string &path) {
    struct stat s{};
    if (::stat(path.c_str(), &s))
      return "";
    return std::to_string(s.st_ino) + ":" + std::to_string(s.st_mtim.tv_sec) +
           ":" + std::to_string(s.st_mtim.tv_nsec);
  }
  void emit(const char *phase) {
    if (fd < 0)
      return;
    state["stage"] = phase;
    std::ofstream out(dir + "state.tmp");
    out << state;
    out.close();
    if (out.good())
      std::rename((dir + "state.tmp").c_str(), (dir + "state.json").c_str());
  }

public:
  ~MatchObservation() {
    if (fd >= 0)
      close(fd);
  }
  void openMap(const std::string &map, double period) {
    fd = ::open((dir + "writer.lock").c_str(), O_CREAT | O_RDWR | O_CLOEXEC,
                0644);
    if (fd < 0)
      return;
    if (flock(fd, LOCK_EX | LOCK_NB)) {
      close(fd);
      fd = -1;
      return;
    }
    state["map_file"] = identity(map);
    state["odometry"] =
        identity("/var/lib/drone3plot-localization/slam/run/fastlio.ready");
    state["session"] = std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count());
    state["period"] = period;
    state["attempt"] = 0;
    state["history"] = Json::arrayValue;
    emit("waiting");
  }
  void begin(bool initializing, double threshold) {
    if (fd < 0)
      return;
    started = std::chrono::steady_clock::now();
    state["start"] = now();
    state["attempt"] = state["attempt"].asInt() + 1;
    state["initializing"] = initializing;
    state["threshold"] = threshold;
    state.removeMember("due");
    emit("matching");
  }
  void schedule(double delay) {
    if (fd >= 0) {
      state["due"] = now() + delay;
      emit("scheduled");
    }
  }
  void finish(double score, int consecutive, bool accepted,
              const Eigen::Matrix4d &matrix) {
    if (fd < 0)
      return;
    Json::Value result;
    result["at"] = now();
    result["start"] = state["start"];
    result["id"] = state["attempt"];
    result["ms"] = std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - started)
                       .count();
    const bool valid = matrix.allFinite() && std::isfinite(score);
    result["fitness"] =
        std::isfinite(score) ? Json::Value(score) : Json::Value();
    result["accepted"] = accepted && valid;
    result["streak"] = consecutive;
    result["threshold"] = state["threshold"];
    result["initializing"] = state["initializing"];
    if (accepted && valid) {
      auto &a = state["accepted"];
      a = result;
      Eigen::Quaterniond q(matrix.block<3, 3>(0, 0));
      q.normalize();
      for (int i = 0; i < 3; ++i)
        a["position"].append(matrix(i, 3));
      for (int i = 0; i < 4; ++i)
        a["quaternion"].append(q.coeffs()(i));
    }
    auto &h = state["history"];
    if (h.size() >= 10) {
      Json::Value old;
      h.removeIndex(0, &old);
    }
    h.append(result);
    emit("waiting");
  }
};
