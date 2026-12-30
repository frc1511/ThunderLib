#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <ThunderLibCore/Types.hpp>
#include <wpi/units/length.hpp>

using namespace thunder::core;
using Catch::Matchers::WithinULP;

//
// Vec2
//

TEST_CASE("Vec2Tests.DefaultConstructor", "[Vec2Tests]") {
  Vec2 vec;
  CHECK_THAT(vec.x, WithinULP(0.0, 4));
  CHECK_THAT(vec.y, WithinULP(0.0, 4));
}

TEST_CASE("Vec2Tests.ParameterizedConstructor", "[Vec2Tests]") {
  Vec2 vec(3.0, 4.0);
  CHECK_THAT(vec.x, WithinULP(3.0, 4));
  CHECK_THAT(vec.y, WithinULP(4.0, 4));
}

TEST_CASE("Vec2Tests.CopyConstructor", "[Vec2Tests]") {
  Vec2 original(5.0, 6.0);
  Vec2 copy(original);
  CHECK_THAT(copy.x, WithinULP(5.0, 4));
  CHECK_THAT(copy.y, WithinULP(6.0, 4));

  // Make sure references aren't copied.
  original.x = 6.0;
  original.y = 7.0;
  CHECK_THAT(copy.x, WithinULP(5.0, 4));
  CHECK_THAT(copy.y, WithinULP(6.0, 4));
}

TEST_CASE("Vec2Tests.Size", "[Vec2Tests]") {
  Vec2 vec;
  CHECK(vec.size == 2);
}

TEST_CASE("Vec2Tests.ArrayAccess", "[Vec2Tests]") {
  Vec2 vec(1.0, 2.0);
  CHECK_THAT(vec[0], WithinULP(1.0, 4));
  CHECK_THAT(vec[1], WithinULP(2.0, 4));
}

TEST_CASE("Vec2Tests.Assignment", "[Vec2Tests]") {
  Vec2 vec1(1.0, 2.0);
  Vec2 vec2;
  vec2 = vec1;
  CHECK_THAT(vec2.x, WithinULP(1.0, 4));
  CHECK_THAT(vec2.y, WithinULP(2.0, 4));
}

TEST_CASE("Vec2Tests.Equal", "[Vec2Tests]") {
  Vec2 vec1(1.0, 2.0);
  Vec2 vec2(1.0, 2.0);
  Vec2 vec3(3.0, 4.0);

  CHECK(vec1 == vec2);
  CHECK_FALSE(vec1 == vec3);
}

TEST_CASE("Vec2Tests.NotEqual", "[Vec2Tests]") {
  Vec2 vec1(1.0, 2.0);
  Vec2 vec2(1.0, 2.0);
  Vec2 vec3(3.0, 4.0);

  CHECK_FALSE(vec1 != vec2);
  CHECK(vec1 != vec3);
}

TEST_CASE("Vec2Tests.LessThan", "[Vec2Tests]") {
  Vec2 vec1(1.0, 2.0);
  Vec2 vec2(3.0, 4.0);

  CHECK(vec1 < vec2);
  CHECK_FALSE(vec2 < vec1);
}

TEST_CASE("Vec2Tests.LessThanOrEqual", "[Vec2Tests]") {
  Vec2 vec1(1.0, 2.0);
  Vec2 vec2(1.0, 2.0);
  Vec2 vec3(3.0, 4.0);

  CHECK(vec1 <= vec2);
  CHECK(vec1 <= vec3);
  CHECK_FALSE(vec3 <= vec1);
}

TEST_CASE("Vec2Tests.GreaterThan", "[Vec2Tests]") {
  Vec2 vec1(1.0, 2.0);
  Vec2 vec2(3.0, 4.0);

  CHECK_FALSE(vec1 > vec2);
  CHECK(vec2 > vec1);
}

TEST_CASE("Vec2Tests.GreaterThanOrEqual", "[Vec2Tests]") {
  Vec2 vec1(1.0, 2.0);
  Vec2 vec2(1.0, 2.0);
  Vec2 vec3(3.0, 4.0);

  CHECK(vec1 >= vec2);
  CHECK_FALSE(vec1 >= vec3);
  CHECK(vec3 >= vec1);
}

TEST_CASE("Vec2Tests.Add", "[Vec2Tests]") {
  Vec2 vec1(1.0, 2.0);
  Vec2 vec2(3.0, 4.0);
  Vec2 result = vec1 + vec2;

  CHECK_THAT(result.x, WithinULP(4.0, 4));
  CHECK_THAT(result.y, WithinULP(6.0, 4));
}

TEST_CASE("Vec2Tests.ScalarAdd", "[Vec2Tests]") {
  Vec2 vec(1.0, 2.0);
  double scalar = 3.0;
  Vec2 result = vec + scalar;

  CHECK_THAT(result.x, WithinULP(4.0, 4));
  CHECK_THAT(result.y, WithinULP(5.0, 4));
}

TEST_CASE("Vec2Tests.Subtract", "[Vec2Tests]") {
  Vec2 vec1(5.0, 6.0);
  Vec2 vec2(3.0, 4.0);
  Vec2 result = vec1 - vec2;

  CHECK_THAT(result.x, WithinULP(2.0, 4));
  CHECK_THAT(result.y, WithinULP(2.0, 4));
}

TEST_CASE("Vec2Tests.ScalarSubtract", "[Vec2Tests]") {
  Vec2 vec(5.0, 6.0);
  double scalar = 2.0;
  Vec2 result = vec - scalar;

  CHECK_THAT(result.x, WithinULP(3.0, 4));
  CHECK_THAT(result.y, WithinULP(4.0, 4));
}

TEST_CASE("Vec2Tests.ScalarMultiply", "[Vec2Tests]") {
  Vec2 vec(2.0, 3.0);
  double scalar = 2.0;
  Vec2 result = vec * scalar;

  CHECK_THAT(result.x, WithinULP(4.0, 4));
  CHECK_THAT(result.y, WithinULP(6.0, 4));
}

TEST_CASE("Vec2Tests.ScalarDivide", "[Vec2Tests]") {
  Vec2 vec(4.0, 6.0);
  double scalar = 2.0;
  Vec2 result = vec / scalar;

  CHECK_THAT(result.x, WithinULP(2.0, 4));
  CHECK_THAT(result.y, WithinULP(3.0, 4));
}

TEST_CASE("Vec2Tests.AddAssign", "[Vec2Tests]") {
  Vec2 vec1(1.0, 2.0);
  Vec2 vec2(3.0, 4.0);
  vec1 += vec2;

  CHECK_THAT(vec1.x, WithinULP(4.0, 4));
  CHECK_THAT(vec1.y, WithinULP(6.0, 4));
}

TEST_CASE("Vec2Tests.SubtractAssign", "[Vec2Tests]") {
  Vec2 vec1(5.0, 6.0);
  Vec2 vec2(3.0, 4.0);
  vec1 -= vec2;

  CHECK_THAT(vec1.x, WithinULP(2.0, 4));
  CHECK_THAT(vec1.y, WithinULP(2.0, 4));
}

TEST_CASE("Vec2Tests.ScalarAddAssign", "[Vec2Tests]") {
  Vec2 vec(1.0, 2.0);
  double scalar = 3.0;
  vec += scalar;

  CHECK_THAT(vec.x, WithinULP(4.0, 4));
  CHECK_THAT(vec.y, WithinULP(5.0, 4));
}

TEST_CASE("Vec2Tests.ScalarSubtractAssign", "[Vec2Tests]") {
  Vec2 vec(5.0, 6.0);
  double scalar = 2.0;
  vec -= scalar;

  CHECK_THAT(vec.x, WithinULP(3.0, 4));
  CHECK_THAT(vec.y, WithinULP(4.0, 4));
}

TEST_CASE("Vec2Tests.ScalarMultiplyAssign", "[Vec2Tests]") {
  Vec2 vec(2.0, 3.0);
  double scalar = 2.0;
  vec *= scalar;

  CHECK_THAT(vec.x, WithinULP(4.0, 4));
  CHECK_THAT(vec.y, WithinULP(6.0, 4));
}

TEST_CASE("Vec2Tests.ScalarDivideAssign", "[Vec2Tests]") {
  Vec2 vec(4.0, 6.0);
  double scalar = 2.0;
  vec /= scalar;

  CHECK_THAT(vec.x, WithinULP(2.0, 4));
  CHECK_THAT(vec.y, WithinULP(3.0, 4));
}

TEST_CASE("Vec2Tests.WithUnits", "[Vec2Tests]") {
  Vec<2, wpi::units::meter_t> vec(1.0_m, 2.0_m);

  vec += 3.0_m;
  CHECK_THAT(vec.x.value(), WithinULP(4.0, 4));
  CHECK_THAT(vec.y.value(), WithinULP(5.0, 4));
}

//
// Vec3
//

TEST_CASE("Vec3Tests.SanityCheck", "[Vec3Tests]") {
  Vec3 vec(1.0, 2.0, 3.0);
  CHECK_THAT(vec.x, WithinULP(1.0, 4));
  CHECK_THAT(vec.y, WithinULP(2.0, 4));
  CHECK_THAT(vec.z, WithinULP(3.0, 4));
}

//
// Vec4
//

TEST_CASE("Vec4Tests.SanityCheck", "[Vec4Tests]") {
  Vec4 vec(1.0, 2.0, 3.0, 4.0);
  CHECK_THAT(vec.x, WithinULP(1.0, 4));
  CHECK_THAT(vec.y, WithinULP(2.0, 4));
  CHECK_THAT(vec.z, WithinULP(3.0, 4));
  CHECK_THAT(vec.w, WithinULP(4.0, 4));
}

//
// Displacement2d
//

TEST_CASE("Displacement2dTests.SanityCheck", "[Displacement2dTests]") {
  Displacement2d disp(3.0_m, 4.0_m);
  CHECK_THAT(disp.x.value(), WithinULP(3.0, 4));
  CHECK_THAT(disp.y.value(), WithinULP(4.0, 4));
}

TEST_CASE("Displacement2dTests.Distance", "[Displacement2dTests]") {
  Displacement2d disp(3.0_m, 4.0_m);
  CHECK_THAT(disp.distance().value(), WithinULP(5.0, 4));
}

TEST_CASE("Displacement2dTests.Angle", "[Displacement2dTests]") {
  Displacement2d disp(3.0_m, 4.0_m);
  CHECK_THAT(disp.angle().radians().value(), WithinULP(std::atan2(4.0, 3.0), 4));
}

//
// Point2d
//

TEST_CASE("Point2dTests.SanityCheck", "[Point2dTests]") {
  Point2d point(5.0_m, 6.0_m);
  CHECK_THAT(point.x.value(), WithinULP(5.0, 4));
  CHECK_THAT(point.y.value(), WithinULP(6.0, 4));
}

TEST_CASE("Point2dTests.DistanceTo", "[Point2dTests]") {
  Point2d point1(1.0_m, 2.0_m);
  Point2d point2(4.0_m, 6.0_m);
  CHECK_THAT(point1.distanceTo(point2).value(), WithinULP(5.0, 4));
}

TEST_CASE("Point2dTests.AngleTo", "[Point2dTests]") {
  Point2d point1(1.0_m, 2.0_m);
  Point2d point2(wpi::units::meter_t(1.0 + gcem::sqrt(3.0)), 3.0_m);
  CHECK_THAT(point1.angleTo(point2).degrees().value(), WithinULP(30.0, 4));
}

TEST_CASE("Point2dTests.ExtendAtAngle", "[Point2dTests]") {
  Point2d point(1.0_m, 2.0_m);
  Displacement2d disp(3.0_m, 4.0_m);
  Point2d extended = point.extendAtAngle(disp.angle(), disp.distance());
  CHECK_THAT(extended.x.value(), WithinULP(1.0 + 3.0, 4));
  CHECK_THAT(extended.y.value(), WithinULP(2.0 + 4.0, 4));
}
