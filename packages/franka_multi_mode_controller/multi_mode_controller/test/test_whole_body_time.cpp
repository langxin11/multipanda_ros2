#include <gtest/gtest.h>

#include "multi_mode_controller/utils/redundancy_resolution.h"

namespace redundancy_resolution {

TEST(WholeBodyController, SeedsVelocityAtStartupAndAfterClockDiscontinuities) {
  Eigen::VectorXd q(17);
  q << 0, 0, 0, 0, -0.785, 0, -2.35, 0, 1.571, 0.785,
      0, -0.785, 0, -2.35, 0, 1.571, 0.785;
  Eigen::Matrix<double, 6, 2> target;
  target.col(0) = pose_arm(q, 7, true);
  target.col(1) = pose_arm(q, 7, false);
  target(0, 0) += 0.01;
  const auto step = [&](double time) {
    return wholeBodyController(target, q, q, Eigen::VectorXd::Zero(17), time);
  };

  EXPECT_TRUE(step(1.0).v_wb.isZero());
  const auto moving = step(1.001);
  ASSERT_TRUE(moving.v_wb.allFinite());
  EXPECT_GT(moving.v_wb.norm(), 0.0);
  const auto repeated = step(1.001);
  EXPECT_TRUE(repeated.tau_wb.allFinite());
  EXPECT_TRUE(repeated.v_wb.isZero());
  EXPECT_TRUE(step(0.5).v_wb.isZero());
  EXPECT_TRUE(step(0.501).v_wb.isApprox(moving.v_wb, 1e-9));
}

}  // namespace redundancy_resolution
