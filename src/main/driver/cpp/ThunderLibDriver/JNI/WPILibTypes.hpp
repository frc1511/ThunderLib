#pragma once

#include "jni.h"

// org.wpilib.math.geometry.Rotation2d

#define WPIMATH_ROTATION2D_SIGNATURE "org/wpilib/math/geometry/Rotation2d"

bool LoadRotation2dClass(JNIEnv* env);
void UnloadRotation2dClass(JNIEnv* env);

jobject Rotation2dConstruct(JNIEnv* env, jdouble valueRadians);

// org.wpilib.math.geometry.Pose2d

#define WPIMATH_POSE2D_SIGNATURE "org/wpilib/math/geometry/Pose2d"

bool LoadPose2dClass(JNIEnv* env);
void UnloadPose2dClass(JNIEnv* env);

jobject Pose2dConstruct(JNIEnv* env, jdouble xMeters, jdouble yMeters, jobject Rotation2d);

// org.wpilib.math.kinematics.ChassisVelocities

#define WPIMATH_CHASSISVELOCITIES_SIGNATURE "org/wpilib/math/kinematics/ChassisVelocities"

bool LoadChassisVelocitiesClass(JNIEnv* env);
void UnloadChassisVelocitiesClass(JNIEnv* env);

jobject ChassisVelocitiesConstruct(JNIEnv* env,
                                   jdouble vxMetersPerSecond,
                                   jdouble vyMetersPerSecond,
                                   jdouble omegaRadiansPerSecond);

// org.wpilib.util.Pair

#define WPIUTIL_PAIR_SIGNATURE "org/wpilib/util/Pair"

bool LoadPairClass(JNIEnv* env);
void UnloadPairClass(JNIEnv* env);

jobject PairConstruct(JNIEnv* env, jobject first, jobject second);
