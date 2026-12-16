// Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
//
// Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
// https://www.openarmx.com
//
// This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike
// 4.0 International License (CC BY-NC-SA 4.0).
//
// To view a copy of this license, visit:
// http://creativecommons.org/licenses/by-nc-sa/4.0/
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.

#include "openarmx_teleop_bimanual/dynamics.hpp"

#include <cstdio>
#include <map>
#include <utility>

Dynamics::Dynamics(std::string urdf_path, std::string start_link, std::string end_link)
    : urdf_path(std::move(urdf_path)),
      start_link(std::move(start_link)),
      end_link(std::move(end_link)) {}

Dynamics::~Dynamics() = default;

bool Dynamics::Init() {
  if (urdf_path.empty()) {
    std::fprintf(stderr, "[Dynamics] Empty URDF path\n");
    return false;
  }

  std::ifstream file(urdf_path);
  if (!file.is_open()) {
    std::fprintf(stderr, "[Dynamics] Failed to open URDF file: %s\n", urdf_path.c_str());
    return false;
  }

  std::stringstream buffer;
  buffer << file.rdbuf();
  file.close();
  return InitFromXml(buffer.str());
}

bool Dynamics::InitFromXml(const std::string &urdf_xml) {
  if (urdf_xml.empty()) {
    std::fprintf(stderr, "[Dynamics] Empty URDF XML\n");
    return false;
  }

  urdf_model_interface = urdf::parseURDF(urdf_xml);
  if (!urdf_model_interface) {
    std::fprintf(stderr, "[Dynamics] Failed to parse URDF XML\n");
    return false;
  }

  if (!kdl_parser::treeFromUrdfModel(*urdf_model_interface, kdl_tree)) {
    std::fprintf(stderr, "[Dynamics] Failed to extract KDL tree\n");
    return false;
  }

  if (!kdl_tree.getChain(start_link, end_link, kdl_chain)) {
    std::fprintf(stderr, "[Dynamics] Failed to get KDL chain '%s' -> '%s'\n",
                 start_link.c_str(), end_link.c_str());
    return false;
  }

  coriolis_forces.resize(kdl_chain.getNrOfJoints());
  gravity_forces.resize(kdl_chain.getNrOfJoints());
  inertia_matrix.resize(kdl_chain.getNrOfJoints());

  coriolis_forces.data.setZero();
  gravity_forces.data.setZero();
  inertia_matrix.data.setZero();

  solver = std::make_unique<KDL::ChainDynParam>(kdl_chain, gravity_vec_);
  return true;
}

void Dynamics::SetGravityVector(double gx, double gy, double gz) {
  gravity_vec_ = KDL::Vector(gx, gy, gz);
  if (kdl_chain.getNrOfJoints() > 0) {
    solver = std::make_unique<KDL::ChainDynParam>(kdl_chain, gravity_vec_);
  }
}

void Dynamics::GetGravity(const double *motor_position, double *gravity) {
  const auto nj = kdl_chain.getNrOfJoints();
  KDL::JntArray q_(nj);
  for (unsigned int i = 0; i < nj; ++i) {
    q_(i) = motor_position[i];
  }
  solver->JntToGravity(q_, gravity_forces);
  for (unsigned int i = 0; i < nj; ++i) {
    gravity[i] = gravity_forces(i);
  }
}

void Dynamics::GetColiori(const double *motor_position, const double *motor_velocity,
                          double *colioli) {
  const auto nj = kdl_chain.getNrOfJoints();
  KDL::JntArray q_(nj);
  KDL::JntArray q_dot(nj);
  for (unsigned int i = 0; i < nj; ++i) {
    q_(i) = motor_position[i];
    q_dot(i) = motor_velocity[i];
  }
  solver->JntToCoriolis(q_, q_dot, coriolis_forces);
  for (unsigned int i = 0; i < nj; ++i) {
    colioli[i] = coriolis_forces(i);
  }
}

void Dynamics::GetMassMatrixDiagonal(const double *motor_position, double *inertia_diag) {
  const auto nj = kdl_chain.getNrOfJoints();
  KDL::JntArray q_(nj);
  KDL::JntSpaceInertiaMatrix local_inertia(nj);
  for (unsigned int i = 0; i < nj; ++i) {
    q_(i) = motor_position[i];
  }
  solver->JntToMass(q_, local_inertia);
  for (unsigned int i = 0; i < nj; ++i) {
    inertia_diag[i] = local_inertia(i, i);
  }
}

void Dynamics::GetJacobian(const double *motor_position, Eigen::MatrixXd &jacobian) {
  const auto nj = kdl_chain.getNrOfJoints();
  KDL::JntArray q_(nj);
  for (unsigned int i = 0; i < nj; ++i) {
    q_(i) = motor_position[i];
  }

  KDL::Jacobian kdl_jac(nj);
  KDL::ChainJntToJacSolver jac_solver(kdl_chain);
  jac_solver.JntToJac(q_, kdl_jac);

  jacobian = Eigen::MatrixXd(6, nj);
  for (unsigned int i = 0; i < 6; ++i) {
    for (unsigned int j = 0; j < nj; ++j) {
      jacobian(i, j) = kdl_jac(i, j);
    }
  }
}

void Dynamics::GetNullSpace(const double *motor_position, Eigen::MatrixXd &nullspace) {
  const size_t dof = kdl_chain.getNrOfJoints();
  bool use_stable_svd = false;

  Eigen::MatrixXd J;
  GetJacobian(motor_position, J);

  Eigen::MatrixXd J_pinv;
  if (use_stable_svd) {
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
    double tol = 1e-6 * std::max(J.cols(), J.rows()) * svd.singularValues().array().abs().maxCoeff();
    Eigen::VectorXd singularValuesInv = svd.singularValues();
    for (int i = 0; i < singularValuesInv.size(); ++i) {
      singularValuesInv(i) = (singularValuesInv(i) > tol) ? 1.0 / singularValuesInv(i) : 0.0;
    }
    J_pinv = svd.matrixV() * singularValuesInv.asDiagonal() * svd.matrixU().transpose();
  } else {
    J_pinv = J.transpose() * (J * J.transpose()).inverse();
  }

  Eigen::MatrixXd I = Eigen::MatrixXd::Identity(dof, dof);
  nullspace = I - J_pinv * J;
}

void Dynamics::GetNullSpaceTauSpace(const double *motor_position, Eigen::MatrixXd &nullspace_T) {
  const size_t dof = kdl_chain.getNrOfJoints();
  bool use_stable_svd = false;

  Eigen::MatrixXd J;
  GetJacobian(motor_position, J);

  Eigen::MatrixXd J_pinv;
  if (use_stable_svd) {
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
    double tol = 1e-6 * std::max(J.cols(), J.rows()) * svd.singularValues().array().abs().maxCoeff();
    Eigen::VectorXd singularValuesInv = svd.singularValues();
    for (int i = 0; i < singularValuesInv.size(); ++i) {
      singularValuesInv(i) = (singularValuesInv(i) > tol) ? 1.0 / singularValuesInv(i) : 0.0;
    }
    J_pinv = svd.matrixV() * singularValuesInv.asDiagonal() * svd.matrixU().transpose();
  } else {
    J_pinv = J.transpose() * (J * J.transpose()).inverse();
  }

  Eigen::MatrixXd I = Eigen::MatrixXd::Identity(dof, dof);
  Eigen::MatrixXd N = I - J_pinv * J;
  nullspace_T = N.transpose();
}

void Dynamics::GetEECordinate(const double *motor_position, Eigen::Matrix3d &R, Eigen::Vector3d &p) {
  const auto nj = kdl_chain.getNrOfJoints();
  KDL::JntArray q_(nj);
  for (unsigned int i = 0; i < nj; ++i) {
    q_(i) = motor_position[i];
  }

  KDL::ChainFkSolverPos_recursive fk_solver(kdl_chain);
  KDL::Frame kdl_frame;
  if (fk_solver.JntToCart(q_, kdl_frame) < 0) {
    return;
  }

  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      R(i, j) = kdl_frame.M(i, j);
    }
  }
  p << kdl_frame.p[0], kdl_frame.p[1], kdl_frame.p[2];
}

void Dynamics::GetPreEECordinate(const double *motor_position, Eigen::Matrix3d &R,
                                 Eigen::Vector3d &p) {
  const auto nj = kdl_chain.getNrOfJoints();
  KDL::JntArray q_(nj);
  for (unsigned int i = 0; i < nj; ++i) {
    q_(i) = motor_position[i];
  }

  KDL::ChainFkSolverPos_recursive fk_solver(kdl_chain);
  KDL::Frame kdl_frame;
  if (fk_solver.JntToCart(q_, kdl_frame, kdl_chain.getNrOfSegments() - 1) < 0) {
    return;
  }

  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      R(i, j) = kdl_frame.M(i, j);
    }
  }
  p << kdl_frame.p[0], kdl_frame.p[1], kdl_frame.p[2];
}

void Dynamics::PrintModelSummary() const {
  if (!urdf_model_interface) {
    std::cout << "[Dynamics] Model not initialized.\n";
    return;
  }
  std::cout << "[Dynamics] URDF: " << (urdf_path.empty() ? "<xml>" : urdf_path) << "\n";
  std::cout << "[Dynamics] Chain: '" << start_link << "' -> '" << end_link << "'\n";
  std::cout << "[Dynamics] DOF (KDL joints): " << kdl_chain.getNrOfJoints() << "\n";

  const auto &link_map = urdf_model_interface->links_;
  size_t seg_idx = 0;
  size_t inertial_ok = 0;
  for (const auto &seg : kdl_chain.segments) {
    const auto &j = seg.getJoint();
    const std::string &child_link = seg.getName();

    double mass = -1.0;
    Eigen::Vector3d com(0, 0, 0);
    bool has_inertial = false;

    auto it = link_map.find(child_link);
    if (it != link_map.end() && it->second && it->second->inertial) {
      has_inertial = true;
      mass = it->second->inertial->mass;
      const auto &o = it->second->inertial->origin;
      com = Eigen::Vector3d(o.position.x, o.position.y, o.position.z);
      inertial_ok++;
    }

    std::cout << "  [seg " << seg_idx++ << "] link='" << child_link << "' joint='" << j.getName()
              << "' type=" << j.getType() << " inertial=" << (has_inertial ? "yes" : "NO")
              << (has_inertial ? (", m=" + std::to_string(mass) + ", com=[" +
                                  std::to_string(com.x()) + ", " + std::to_string(com.y()) + ", " +
                                  std::to_string(com.z()) + "]")
                               : "")
              << "\n";
  }

  std::cout << "[Dynamics] Inertials present on " << inertial_ok << "/" << kdl_chain.segments.size()
            << " segments." << std::endl;
}
