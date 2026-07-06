import os
import sys

# Add local pip packages to path if needed
sys.path.append(os.path.join(os.path.expanduser("~"), ".local", "lib", "python3.12", "site-packages"))

import symforce
symforce.set_epsilon_to_symbol()
import symforce.symbolic as sf
from symforce.codegen import codegen, CppConfig

def TDOAResidual(
    R0: sf.Rot3, p0: sf.V3,
    R1: sf.Rot3, p1: sf.V3,
    R2: sf.Rot3, p2: sf.V3,
    R3: sf.Rot3, p3: sf.V3,
    tag_in_imu: sf.V3,
    anchorA: sf.V3,
    anchorB: sf.V3,
    measured_tdoa: sf.Scalar,
    u: sf.Scalar,
    epsilon: sf.Scalar
) -> sf.V1:
    u2 = u * u
    u3 = u2 * u

    l0 = (5.0 + 3.0 * u - 3.0 * u2 + u3) / 6.0
    l1 = (1.0 + 3.0 * u + 3.0 * u2 - 2.0 * u3) / 6.0
    l2 = (u3) / 6.0

    p_W_I = p0 + l0 * (p1 - p0) + l1 * (p2 - p1) + l2 * (p3 - p2)

    d1 = R0.inverse() * R1
    d2 = R1.inverse() * R2
    d3 = R2.inverse() * R3

    d1_tan = sf.Matrix(d1.to_tangent(epsilon=epsilon))
    d2_tan = sf.Matrix(d2.to_tangent(epsilon=epsilon))
    d3_tan = sf.Matrix(d3.to_tangent(epsilon=epsilon))

    R_W_I = R0 * sf.Rot3.from_tangent(l0 * d1_tan, epsilon=epsilon) * sf.Rot3.from_tangent(l1 * d2_tan, epsilon=epsilon) * sf.Rot3.from_tangent(l2 * d3_tan, epsilon=epsilon)

    p_tag_W = p_W_I + R_W_I * tag_in_imu

    rangeA = (p_tag_W - anchorA).norm(epsilon=epsilon)
    rangeB = (p_tag_W - anchorB).norm(epsilon=epsilon)

    return sf.V1((rangeB - rangeA) - measured_tdoa)

def IMUResidual(
    R0: sf.Rot3, p0: sf.V3, b0: sf.M61,
    R1: sf.Rot3, p1: sf.V3, b1: sf.M61,
    R2: sf.Rot3, p2: sf.V3, b2: sf.M61,
    R3: sf.Rot3, p3: sf.V3, b3: sf.M61,
    acc_meas: sf.V3,
    gyro_meas: sf.V3,
    gravity_W: sf.V3,
    u: sf.Scalar,
    dt: sf.Scalar,
    epsilon: sf.Scalar
) -> sf.Matrix:
    # Kinematic interpolation
    u2 = u * u
    u3 = u2 * u

    # Acceleration weights
    lddot0 = (-1.0 + u) / (dt * dt)
    lddot1 = (1.0 - 2.0 * u) / (dt * dt)
    lddot2 = u / (dt * dt)

    pddot_W = lddot0 * (p1 - p0) + lddot1 * (p2 - p1) + lddot2 * (p3 - p2)

    # Orientation and angular velocity
    d1 = R0.inverse() * R1
    d2 = R1.inverse() * R2
    d3 = R2.inverse() * R3

    l0 = (5.0 + 3.0 * u - 3.0 * u2 + u3) / 6.0
    l1 = (1.0 + 3.0 * u + 3.0 * u2 - 2.0 * u3) / 6.0
    l2 = (u3) / 6.0

    d1_tan = sf.Matrix(d1.to_tangent(epsilon=epsilon))
    d2_tan = sf.Matrix(d2.to_tangent(epsilon=epsilon))
    d3_tan = sf.Matrix(d3.to_tangent(epsilon=epsilon))

    R_W_I = R0 * sf.Rot3.from_tangent(l0 * d1_tan, epsilon=epsilon) * sf.Rot3.from_tangent(l1 * d2_tan, epsilon=epsilon) * sf.Rot3.from_tangent(l2 * d3_tan, epsilon=epsilon)

    # Angular velocity (approximate derivative using tangent scaling)
    ldot0 = (1.0 - 2.0 * u + u2) / (2.0 * dt)
    ldot1 = (1.0 + 2.0 * u - 2.0 * u2) / (2.0 * dt)
    ldot2 = u2 / (2.0 * dt)
    
    w1 = 2.0 * ldot0 * d1_tan
    
    e2 = sf.Rot3.from_tangent(l1 * d2_tan, epsilon=epsilon)
    w2 = e2.inverse() * w1 + 2.0 * ldot1 * d2_tan
    
    e3 = sf.Rot3.from_tangent(l2 * d3_tan, epsilon=epsilon)
    w3 = e3.inverse() * w2 + 2.0 * ldot2 * d3_tan
    
    omega_body = w3

    # Biases
    ba = b0[:3] + l0 * (b1[:3] - b0[:3]) + l1 * (b2[:3] - b1[:3]) + l2 * (b3[:3] - b2[:3])
    bg = b0[3:] + l0 * (b1[3:] - b0[3:]) + l1 * (b2[3:] - b1[3:]) + l2 * (b3[3:] - b2[3:])
    
    bdot = ldot0 * (b1 - b0) + ldot1 * (b2 - b1) + ldot2 * (b3 - b2)

    acc_pred_body = R_W_I.inverse() * (pddot_W + gravity_W) + ba
    gyro_pred_body = omega_body + bg

    return sf.Matrix(
        (acc_pred_body - acc_meas).col_join(gyro_pred_body - gyro_meas).col_join(bdot)
    )

def generate_code():
    config = CppConfig()
    output_dir = "generated_symforce"
    os.makedirs(output_dir, exist_ok=True)
    
    # TDOA
    cg_tdoa = codegen.Codegen.function(func=TDOAResidual, config=config)
    cg_tdoa_jacs = cg_tdoa.with_jacobians(["R0", "p0", "R1", "p1", "R2", "p2", "R3", "p3"])
    cg_tdoa_jacs.generate_function(output_dir=output_dir, skip_directory_nesting=True)
    
    # IMU
    cg_imu = codegen.Codegen.function(func=IMUResidual, config=config)
    cg_imu_jacs = cg_imu.with_jacobians(["R0", "p0", "b0", "R1", "p1", "b1", "R2", "p2", "b2", "R3", "p3", "b3"])
    cg_imu_jacs.generate_function(output_dir=output_dir, skip_directory_nesting=True)
    
    print("Generated code in:", output_dir)

if __name__ == "__main__":
    generate_code()
