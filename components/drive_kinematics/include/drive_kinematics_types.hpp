#pragma once

// The planar types the drive kinematics use live in the math component, so
// other components (linkages, odometry, planners) share them:
// - espp::Twist2d (BasicTwist2d<float>): a body velocity or displacement
// - espp::Pose2d (BasicPose2d<double>): a pose, and a rigid 2D transform
// - espp::wrap_angle() and the other angle helpers
#include "angle.hpp"
#include "pose2d.hpp"
#include "twist2d.hpp"
