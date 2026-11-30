#pragma once
#include <Eigen/Core>
#include <sstream>

// A mesh-free six-joint arm makes the solver tests independent of ROS and assets.
std::string test_robot()
{
  std::ostringstream xml;
  xml << "<robot name='test'><link name='base'/>";
  const char *axes[] = {"0 0 1", "0 1 0", "0 1 0", "1 0 0", "0 1 0", "1 0 0"};
  const char *offsets[] = {"0 0 0.2", "0 0 0.1", "0.4 0 0", "0.3 0 0", "0.1 0 0", "0.1 0 0"};
  for (int i = 0; i < 6; ++i) {
    xml << "<link name='link" << i << "'/><joint name='joint" << i << "' type='revolute'>"
        << "<parent link='" << (i == 0 ? "base" : "link" + std::to_string(i - 1)) << "'/>"
        << "<child link='link" << i << "'/><origin xyz='" << offsets[i] << "'/>"
        << "<axis xyz='" << axes[i]
        << "'/><limit lower='-2.9' upper='2.9' effort='100' velocity='1'/></joint>";
  }
  return xml.str() + "</robot>";
}
Eigen::VectorXd seed()
{
  Eigen::VectorXd q(6);
  q << 0.2, -0.8, 1.2, 0.4, 0.9, -0.3;
  return q;
}
