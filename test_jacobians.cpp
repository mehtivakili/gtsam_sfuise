#include <iostream>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/base/Vector.h>
#include "factors/IMUSplineFactor.h"

using namespace gtsam;
using namespace ctuwb;

int main() {
  Rot3 R0, R1, R2, R3;
  Point3 p0(0,0,0), p1(1,0,0), p2(2,0,0), p3(3,0,0);
  Vector6 b0, b1, b2, b3;
  b0.setZero(); b1.setZero(); b2.setZero(); b3.setZero();
  
  R1 = Rot3::Ypr(0.1, 0, 0);
  R2 = Rot3::Ypr(0.2, 0, 0);
  R3 = Rot3::Ypr(0.3, 0, 0);

  Vector3 acc(0,0,0), gyro(0,0,0), grav(0,0,-9.8);
  double u = 0.5, dt = 0.1;

  IMUSplineFactor factor(0,1,2,3,4,5,6,7,8,9,10,11, u, dt, acc, gyro, grav, noiseModel::Isotropic::Sigma(12, 1.0));
  
  Values values;
  values.insert(0, R0); values.insert(1, p0); values.insert(2, b0);
  values.insert(3, R1); values.insert(4, p1); values.insert(5, b1);
  values.insert(6, R2); values.insert(7, p2); values.insert(8, b2);
  values.insert(9, R3); values.insert(10, p3); values.insert(11, b3);

  std::vector<Matrix> H_num, H_ana;
  
  factor.setUseAnalyticJacobian(false);
  Vector err_num = factor.unwhitenedError(values, &H_num);
  
  factor.setUseAnalyticJacobian(true);
  Vector err_ana = factor.unwhitenedError(values, &H_ana);

  std::cout << "Error num: " << err_num.transpose() << std::endl;
  std::cout << "Error ana: " << err_ana.transpose() << std::endl;
  std::cout << "H_num[9] (R3):\n" << H_num[9] << std::endl;
  std::cout << "H_ana[9] (R3):\n" << H_ana[9] << std::endl;
  std::cout << "Diff R3:\n" << H_num[9] - H_ana[9] << std::endl;
  
  return 0;
}
