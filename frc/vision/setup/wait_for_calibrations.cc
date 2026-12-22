#include "frc/vision/setup/wait_for_calibrations.h"

#include "absl/log/absl_log.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_join.h"

#include "aos/events/shm_event_loop.h"
#include "frc/vision/setup/robot_constants.h"

namespace frc::vision {

std::optional<std::string> MissingCalibrations(const CameraConstants &constants,
                                               std::string_view node_name,
                                               const std::vector<int> &cameras,
                                               CalibrationNeeds needs) {
  std::vector<std::string> missing;
  for (int camera : cameras) {
    const calibration::CameraCalibration *calibration =
        FindCalibration(constants, node_name, camera);
    if (calibration == nullptr) {
      missing.push_back(absl::StrCat("camera ", camera, "'s calibration"));
    } else if (needs == CalibrationNeeds::kPosition &&
               !HasPosition(*calibration)) {
      missing.push_back(absl::StrCat("camera ", camera, "'s fixed_extrinsics"));
    }
  }
  if (missing.empty()) {
    return std::nullopt;
  }
  return absl::StrJoin(missing, ", ");
}

bool WaitForCalibrations(const aos::Configuration *config,
                         const std::vector<int> &cameras,
                         CalibrationNeeds needs) {
  aos::ShmEventLoop event_loop(config);
  const std::string node = event_loop.node()->name()->str();
  aos::Fetcher<CameraConstants> fetcher =
      event_loop.MakeFetcher<CameraConstants>("/constants");
  bool ready = false;
  const auto check = [&](const CameraConstants &constants) {
    const std::optional<std::string> missing =
        MissingCalibrations(constants, node, cameras, needs);
    if (missing.has_value()) {
      ABSL_LOG(WARNING) << "Waiting: /constants doesn't have " << *missing
                        << ".  Add them to this robot's entry in "
                           "frc/vision/templates/constants.jinja2.json.";
      return;
    }
    ready = true;
    event_loop.Exit();
  };
  event_loop.MakeWatcher("/constants", [&](const CameraConstants &constants) {
    check(constants);
  });
  event_loop.OnRun([&]() {
    // The constants are only sent once, and probably before this started.
    if (fetcher.Fetch()) {
      check(*fetcher);
    }
  });
  ABSL_LOG(INFO) << "Waiting for calibrations on /constants";
  event_loop.Run();
  return ready;
}

}  // namespace frc::vision
