#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <ThunderLib/Types/CanonicalAngle.hpp>
#include <numbers>

using namespace thunder;
using Catch::Matchers::WithinULP;

TEST_CASE("TestCanonicalAngle.DefaultConstructor", "[TestCanonicalAngle]") {
  CanonicalAngle angle;
  CHECK_THAT(angle.radians().value(), WithinULP(0.0, 4));
}

TEST_CASE("TestCanonicalAngle.ConstructorFromRotation2d", "[TestCanonicalAngle]") {
  wpi::math::Rotation2d rotation(1.0_rad);
  CanonicalAngle angle(rotation);
  CHECK_THAT(angle.radians().value(), WithinULP(1.0, 4));
}

TEST_CASE("TestCanonicalAngle.ConstructorFromAngle", "[TestCanonicalAngle]") {
  CanonicalAngle angle(1.0_rad);
  CHECK_THAT(angle.radians().value(), WithinULP(1.0, 4));
}

TEST_CASE("TestCanonicalAngle.ConstructorFromComponents", "[TestCanonicalAngle]") {
  double angleRad = wpi::units::radian_t(30_deg).value();
  CanonicalAngle angle(gcem::cos(angleRad), gcem::sin(angleRad));
  CHECK_THAT(angle.radians().value(), WithinULP(angleRad, 4));
}

TEST_CASE("TestCanonicalAngle.CosSinTanMethods", "[TestCanonicalAngle]") {
  CanonicalAngle angle(1.0_rad);
  CHECK_THAT(angle.cos(), WithinULP(gcem::cos(1.0), 4));
  CHECK_THAT(angle.sin(), WithinULP(gcem::sin(1.0), 4));
  CHECK_THAT(angle.tan(), WithinULP(gcem::tan(1.0), 4));
}

TEST_CASE("TestCanonicalAngle.RadiansDegreesConversion", "[TestCanonicalAngle]") {
  double angleRad = 1.0;
  double angleDeg = wpi::units::degree_t(1.0_rad).value();
  CanonicalAngle angle(1.0_rad);
  CHECK_THAT(angle.radians().value(), WithinULP(angleRad, 4));
  CHECK_THAT(angle.degrees().value(), WithinULP(angleDeg, 4));
}

TEST_CASE("TestCanonicalAngle.ImplicitConversionToRotation2d", "[TestCanonicalAngle]") {
  CanonicalAngle angle(1.0_rad);
  wpi::math::Rotation2d rotation = angle;
  CHECK_THAT(rotation.Radians().value(), WithinULP(1.0, 4));
}

TEST_CASE("TestCanonicalAngle.ImplicitConversionToAngleUnit", "[TestCanonicalAngle]") {
  CanonicalAngle angle(1.0_rad);
  wpi::units::radian_t radian = angle;
  CHECK_THAT(radian.value(), WithinULP(1.0, 4));
}

TEST_CASE("TestCanonicalAngle.Equalit", "[TestCanonicalAngle]") {
  CanonicalAngle angle1(1.0_rad);
  CanonicalAngle angle2(1.0_rad);
  CanonicalAngle angle3(2.0_rad);

  CHECK(angle1 == angle2);
  CHECK_FALSE(angle1 == angle3);
  CHECK_FALSE(angle1 != angle2);
  CHECK(angle1 != angle3);
}

TEST_CASE("TestCanonicalAngle.Negation", "[TestCanonicalAngle]") {
  CanonicalAngle angle(1.0_rad);
  CanonicalAngle negated = -angle;
  CHECK_THAT(negated.radians().value(), WithinULP(-1.0, 4));
}

TEST_CASE("TestCanonicalAngle.Addition", "[TestCanonicalAngle]") {
  CanonicalAngle angle1(1.0_rad);
  CanonicalAngle angle2(0.5_rad);
  CanonicalAngle sum = angle1 + angle2;
  CHECK_THAT(sum.radians().value(), WithinULP((1.0 + 0.5), 4));
}

TEST_CASE("TestCanonicalAngle.AdditionWrap", "[TestCanonicalAngle]") {
  CanonicalAngle angle1(90_deg);
  CanonicalAngle angle2(180_deg);
  CanonicalAngle sum = angle1 + angle2;
  CHECK_THAT(sum.degrees().value(), WithinULP(-90.0, 4));
}

TEST_CASE("TestCanonicalAngle.Subtraction", "[TestCanonicalAngle]") {
  CanonicalAngle angle1(1.0_rad);
  CanonicalAngle angle2(0.5_rad);
  CanonicalAngle difference = angle1 - angle2;
  CHECK_THAT(difference.radians().value(), WithinULP((1.0 - 0.5), 4));
}

TEST_CASE("TestCanonicalAngle.RotateBy", "[TestCanonicalAngle]") {
  CanonicalAngle angle1(1.0_rad);
  CanonicalAngle angle2(0.5_rad);
  CanonicalAngle rotated = angle1.rotateBy(angle2);
  CHECK_THAT(rotated.radians().value(), WithinULP((1.0 + 0.5), 4));
}

TEST_CASE("TestCanonicalAngle.SupplementaryAngle", "[TestCanonicalAngle]") {
  CanonicalAngle angle(1.0_rad);
  CanonicalAngle supplementary = angle.supplementary();
  CHECK_THAT(supplementary.radians().value(), WithinULP(1.0 - std::numbers::pi, 4));
}

TEST_CASE("TestCanonicalAngle.IsSupplementaryTo", "[TestCanonicalAngle]") {
  CanonicalAngle angle(1.0_rad);
  CanonicalAngle supplementary = angle.supplementary();
  CHECK(angle.isSupplementaryTo(supplementary));
  CHECK_FALSE(angle.isSupplementaryTo(CanonicalAngle(2.0_rad)));
}
