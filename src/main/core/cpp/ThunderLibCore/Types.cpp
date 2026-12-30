#include <ThunderLibCore/Types.hpp>

namespace thunder::core {

void to_json(nlohmann::json& json, const Vec2& vec) noexcept {
  json = nlohmann::json{
      {"x", vec.x},
      {"y", vec.y},
  };
}

void from_json(const nlohmann::json& json, Vec2& vec) {
  json.at("x").get_to(vec.x);
  json.at("y").get_to(vec.y);
}

void to_json(nlohmann::json& json, const Vec3& vec) noexcept {
  json = nlohmann::json{
      {"x", vec.x},
      {"y", vec.y},
      {"z", vec.z},
  };
}

void from_json(const nlohmann::json& json, Vec3& vec) {
  json.at("x").get_to(vec.x);
  json.at("y").get_to(vec.y);
  json.at("z").get_to(vec.z);
}

void to_json(nlohmann::json& json, const Vec4& vec) noexcept {
  json = nlohmann::json{
      {"x", vec.x},
      {"y", vec.y},
      {"z", vec.z},
      {"w", vec.w},
  };
}

void from_json(const nlohmann::json& json, Vec4& vec) {
  json.at("x").get_to(vec.x);
  json.at("y").get_to(vec.y);
  json.at("z").get_to(vec.z);
  json.at("w").get_to(vec.w);
}

void to_json(nlohmann::json& json, const Vec2i& vec) noexcept {
  json = nlohmann::json{
      {"x", vec.x},
      {"y", vec.y},
  };
}

void from_json(const nlohmann::json& json, Vec2i& vec) {
  json.at("x").get_to(vec.x);
  json.at("y").get_to(vec.y);
}

void to_json(nlohmann::json& json, const Vec3i& vec) noexcept {
  json = nlohmann::json{
      {"x", vec.x},
      {"y", vec.y},
      {"z", vec.z},
  };
}

void from_json(const nlohmann::json& json, Vec3i& vec) {
  json.at("x").get_to(vec.x);
  json.at("y").get_to(vec.y);
  json.at("z").get_to(vec.z);
}

void to_json(nlohmann::json& json, const Vec4i& vec) noexcept {
  json = nlohmann::json{
      {"x", vec.x},
      {"y", vec.y},
      {"z", vec.z},
      {"w", vec.w},
  };
}

void from_json(const nlohmann::json& json, Vec4i& vec) {
  json.at("x").get_to(vec.x);
  json.at("y").get_to(vec.y);
  json.at("z").get_to(vec.z);
  json.at("w").get_to(vec.w);
}

void to_json(nlohmann::json& json, const Vec2u& vec) noexcept {
  json = nlohmann::json{
      {"x", vec.x},
      {"y", vec.y},
  };
}

void from_json(const nlohmann::json& json, Vec2u& vec) {
  json.at("x").get_to(vec.x);
  json.at("y").get_to(vec.y);
}

void to_json(nlohmann::json& json, const Vec3u& vec) noexcept {
  json = nlohmann::json{
      {"x", vec.x},
      {"y", vec.y},
      {"z", vec.z},
  };
}

void from_json(const nlohmann::json& json, Vec3u& vec) {
  json.at("x").get_to(vec.x);
  json.at("y").get_to(vec.y);
  json.at("z").get_to(vec.z);
}

void to_json(nlohmann::json& json, const Vec4u& vec) noexcept {
  json = nlohmann::json{
      {"x", vec.x},
      {"y", vec.y},
      {"z", vec.z},
      {"w", vec.w},
  };
}

void from_json(const nlohmann::json& json, Vec4u& vec) {
  json.at("x").get_to(vec.x);
  json.at("y").get_to(vec.y);
  json.at("z").get_to(vec.z);
  json.at("w").get_to(vec.w);
}

void to_json(nlohmann::json& json, const CanonicalAngle& angle) noexcept {
  json = angle.radians().value();
}

void from_json(const nlohmann::json& json, CanonicalAngle& angle) {
  double radians;
  json.get_to(radians);
  angle = CanonicalAngle(wpi::units::radian_t(radians));
}

void to_json(nlohmann::json& json, const Displacement2d& displacement) noexcept {
  json = nlohmann::json{
      {"x", displacement.x.value()},
      {"y", displacement.y.value()},
  };
}

void from_json(const nlohmann::json& json, Displacement2d& displacement) {
  double x, y;
  json.at("x").get_to(x);
  json.at("y").get_to(y);
  displacement = Displacement2d(wpi::units::meter_t(x), wpi::units::meter_t(y));
}

void to_json(nlohmann::json& json, const Point2d& point) noexcept {
  json = nlohmann::json{
      {"x", point.x.value()},
      {"y", point.y.value()},
  };
}

void from_json(const nlohmann::json& json, Point2d& point) {
  double x, y;
  json.at("x").get_to(x);
  json.at("y").get_to(y);
  point = Point2d(wpi::units::meter_t(x), wpi::units::meter_t(y));
}

void to_json(nlohmann::json& json, const Measurement2d& measurement) noexcept {
  json = nlohmann::json{
      {"width", measurement.x.value()},
      {"length", measurement.y.value()},
  };
}

void from_json(const nlohmann::json& json, Measurement2d& measurement) {
  double width, length;
  json.at("width").get_to(width);
  json.at("length").get_to(length);
  measurement = Measurement2d(wpi::units::meter_t(width), wpi::units::meter_t(length));
}

void to_json(nlohmann::json& json, const Rect& rect) noexcept {
  json = nlohmann::json{
      {"min", rect.min},
      {"max", rect.max},
  };
}

void from_json(const nlohmann::json& json, Rect& rect) {
  json.at("min").get_to(rect.min);
  json.at("max").get_to(rect.max);
}

}  // namespace thunder::core
