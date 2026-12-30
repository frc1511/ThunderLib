#include <ThunderLibCore/Auto/ThunderAutoEditorState.hpp>

#include <ThunderLibCore/Error.hpp>

namespace thunder::core {

const char* TrajectorySelectionToString(
    ThunderAutoTrajectoryEditorState::TrajectorySelection trajectorySelection) noexcept {
  switch (trajectorySelection) {
    using enum ThunderAutoTrajectoryEditorState::TrajectorySelection;
    case NONE:
      return "None";
    case WAYPOINT:
      return "Point";
    case ACTION:
      return "Action";
    case ROTATION:
      return "Rotation";
    default:
      ThunderLibCoreUnreachable("Invalid trajectory selection");
  }
}

void from_json(const nlohmann::json& json, ThunderAutoTrajectoryEditorState& state) {
  json.at("current_trajectory_name").get_to(state.currentTrajectoryName);
}

void to_json(nlohmann::json& json, const ThunderAutoTrajectoryEditorState& state) noexcept {
  json = nlohmann::json{
      {"current_trajectory_name", state.currentTrajectoryName},
  };
}

void from_json(const nlohmann::json& json, ThunderAutoModeEditorState& state) {
  json.at("current_auto_mode_name").get_to(state.currentAutoModeName);
}

void to_json(nlohmann::json& json, const ThunderAutoModeEditorState& state) noexcept {
  json = nlohmann::json{
      {"current_auto_mode_name", state.currentAutoModeName},
  };
}

void from_json(const nlohmann::json& json, ThunderAutoEditorState& state) {
  size_t viewIndex = 0;
  json.at("view").get_to(viewIndex);
  state.view = static_cast<ThunderAutoEditorState::View>(viewIndex);
  json.at("trajectory_editor_state").get_to(state.trajectoryEditorState);
  json.at("auto_mode_editor_state").get_to(state.autoModeEditorState);
}

void to_json(nlohmann::json& json, const ThunderAutoEditorState& state) noexcept {
  json = nlohmann::json{
      {"view", static_cast<size_t>(state.view)},
      {"trajectory_editor_state", state.trajectoryEditorState},
      {"auto_mode_editor_state", state.autoModeEditorState},
  };
}

}  // namespace thunder::core
