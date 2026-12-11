#ifndef RIGIDBODYKINEMATICS_HPP
#define RIGIDBODYKINEMATICS_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <limits>

template <typename ScalarT>
struct Types {
    static constexpr ScalarT eps = std::numeric_limits<ScalarT>::epsilon();
};

/**
 * Map an MRP to its shadow set, sigma_s = -sigma / |sigma|^2. Both describe the same attitude.
 * @param mrp [-] MRP set; must be non-zero, because the shadow set is singular at the zero rotation (zero gives
 *            non-finite output). In float, |mrp| below about 1e-19 loses accuracy or overflows.
 * @return [-] shadow MRP set
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> mrpShadow(const Eigen::Vector3<ScalarT>& mrp) {
    return -mrp / mrp.squaredNorm();
}

/**
 * Map an MRP set to its shadow set when its norm is larger than s.
 * @param mrp [-] MRP set of a frame relative to a reference frame
 * @param s [-] switching threshold on the MRP norm; must be >= 1 (default 1)
 * @return [-] mrp, or its shadow set if |mrp| > s; with s = 1 the result represents the shortest rotation
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> mrpSwitch(const Eigen::Vector3<ScalarT>& mrp, const ScalarT s = ScalarT(1)) {
    if (mrp.squaredNorm() > s * s) {
        return mrpShadow(mrp);
    }
    return mrp;
}

/**
 * Compute the matrix [B(sigma)] that maps the angular velocity to the MRP time derivative:
 *   d(sigma)/dt = 1/4 [B(sigma)] omega
 *   [B(sigma)] = (1 - |sigma|^2) I + 2 [sigma~] + 2 sigma sigma^T
 * where omega is the angular velocity of the frame relative to the reference frame, in components
 * of the frame the MRP set describes. B satisfies B B^T = (1 + |sigma|^2)^2 I.
 *
 * @param mrp [-] MRP set of a frame relative to a reference frame
 * @return [-] matrix [B(sigma)]
 */
template <typename ScalarT>
Eigen::Matrix3<ScalarT> bmatMrp(const Eigen::Vector3<ScalarT>& mrp) {
    Eigen::Matrix3<ScalarT> B;

    B(0, 0) = 1 - mrp.dot(mrp) + 2 * mrp(0) * mrp(0);
    B(0, 1) = 2 * (mrp(0) * mrp(1) - mrp(2));
    B(0, 2) = 2 * (mrp(0) * mrp(2) + mrp(1));
    B(1, 0) = 2 * (mrp(1) * mrp(0) + mrp(2));
    B(1, 1) = 1 - mrp.dot(mrp) + 2 * mrp(1) * mrp(1);
    B(1, 2) = 2 * (mrp(1) * mrp(2) - mrp(0));
    B(2, 0) = 2 * (mrp(2) * mrp(0) - mrp(1));
    B(2, 1) = 2 * (mrp(2) * mrp(1) + mrp(0));
    B(2, 2) = 1 - mrp.dot(mrp) + 2 * mrp(2) * mrp(2);

    return B;
}

/**
 * Compute the inverse of [B(sigma)], which maps the MRP time derivative to the angular velocity:
 *   omega = 4 [B(sigma)]^-1 d(sigma)/dt
 * Since [B] [B]^T = (1 + |sigma|^2)^2 I, the inverse is [B]^T / (1 + |sigma|^2)^2, with [B] from bmatMrp.
 *
 * @param mrp [-] MRP set of a frame relative to a reference frame
 * @return [-] matrix [B(sigma)]^-1
 */
template <typename ScalarT>
Eigen::Matrix3<ScalarT> binvMrp(const Eigen::Vector3<ScalarT>& mrp) {
    const ScalarT onePlusMrpSquared = ScalarT(1) + mrp.squaredNorm();
    return bmatMrp(mrp).transpose() / (onePlusMrpSquared * onePlusMrpSquared);
}

/**
 * Compute the time derivative of [B(sigma)], used for the second time derivative of the MRP:
 *   d^2(sigma)/dt^2 = 1/4 ([B(sigma)] d(omega)/dt + [dB/dt] omega)
 *   [dB/dt] = -2 (sigma . d(sigma)/dt) I + 2 [d(sigma)/dt ~] + 2 (d(sigma)/dt sigma^T + sigma d(sigma)/dt^T)
 *
 * @param mrp [-] MRP set of a frame relative to a reference frame
 * @param dmrp [1/s] MRP time derivative
 * @return [1/s] matrix d[B(sigma)]/dt
 */
template <typename ScalarT>
Eigen::Matrix3<ScalarT> bmatDotMrp(const Eigen::Vector3<ScalarT>& mrp, const Eigen::Vector3<ScalarT>& dmrp) {
    Eigen::Matrix3<ScalarT> B;

    B(0, 0) = -2 * mrp.dot(dmrp) + 4 * (mrp(0) * dmrp(0));
    B(0, 1) = 2 * (-dmrp(2) + mrp(0) * dmrp(1) + dmrp(0) * mrp(1));
    B(0, 2) = 2 * (dmrp(1) + mrp(0) * dmrp(2) + dmrp(0) * mrp(2));
    B(1, 0) = 2 * (dmrp(2) + mrp(0) * dmrp(1) + dmrp(0) * mrp(1));
    B(1, 1) = -2 * mrp.dot(dmrp) + 4 * (mrp(1) * dmrp(1));
    B(1, 2) = 2 * (-dmrp(0) + mrp(1) * dmrp(2) + dmrp(1) * mrp(2));
    B(2, 0) = 2 * (-dmrp(1) + mrp(0) * dmrp(2) + dmrp(0) * mrp(2));
    B(2, 1) = 2 * (dmrp(0) + mrp(1) * dmrp(2) + dmrp(1) * mrp(2));
    B(2, 2) = -2 * mrp.dot(dmrp) + 4 * (mrp(2) * dmrp(2));

    return B;
}

/**
 * Translates an Euler parameter vector into a principal rotation vector.
 *
 * The function calculates the angle as 2*atan2(|ep(1:3)|, ep(0)). It does not use 2*acos(ep(0)).
 * For a unit quaternion, the magnitude of the vector part is sin(angle/2). Thus atan2 receives the
 * sine and the cosine of the half angle. This gives two results.
 *
 * First, for a rotation of less than approximately 2e-8 radians, ep(0) becomes equal to 1. Then
 * 2*acos(ep(0)) would give a zero vector. atan2 calculates the angle from the vector
 * part and keeps the rotation. Second, atan2 accepts an ep(0) that is more than 1. A decode step or
 * a normalize step can make this value, and acos gives NaN for it.
 *
 * The result is a zero vector only when the vector part is exactly zero. With a nonzero ep(0), such a
 * quaternion is a rotation of 0 deg (ep(0) > 0) or 360 deg (ep(0) < 0). An all-zero quaternion also
 * returns zero, but it is not a valid rotation.
 * Every other input has a direction, and the division by the norm gives a unit vector
 * for it. stableNorm scales the terms before it squares them, so the norm of a vector part that is
 * near the smallest number of the scalar type is not zero.
 *
 * The function deliberately keeps the sign of ep(0) and does not switch to the short rotation:
 * q and -q give the same rotation with angles phi and 2*pi - phi about opposite axes. Callers that
 * need the short rotation must flip the sign themselves. For a nonzero vector part the angle is in
 * (0, 2*pi), up to rounding. The result does not depend on the norm of ep, so ep does not need to
 * be unit length.
 *
 * The Euler parameters are passed to the Eigen quaternion constructor scalar first, (q0, q1, q2, q3), and the scalar
 * and vector parts are then read by name with w() and vec(). Eigen::AngleAxis is not used for the angle, because it
 * uses |w| and so always returns the short rotation.
 *
 * @param ep [-] Euler parameters (q0, q1, q2, q3), scalar first
 * @return [-] principal rotation vector, angle times unit axis; zero if the vector part is zero
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> epToPrv(const Eigen::Vector4<ScalarT>& ep) {
    const Eigen::Quaternion<ScalarT> q(ep(0), ep(1), ep(2), ep(3));
    const ScalarT vecNorm = q.vec().stableNorm();
    if (vecNorm == ScalarT(0)) {
        return Eigen::Vector3<ScalarT>::Zero();
    }
    return q.vec() / vecNorm * (ScalarT(2) * std::atan2(vecNorm, q.w()));
}

/**
 * Translate a direction cosine matrix into the principal rotation vector of the same rotation:
 * the unit axis times the angle, so the norm of the result is the angle.
 *
 * The DCM maps reference-frame components to body-frame components, so its transpose is the rotation matrix that
 * Eigen uses. Eigen converts that rotation matrix to an angle and a unit axis. Eigen::AngleAxis takes the angle from
 * |q0|, so the angle is in [0, pi], up to rounding, and the result represents the shortest rotation. At an angle of
 * exactly pi, both axis directions give the same rotation. The identity matrix gives a zero vector.
 *
 * @param dcm [-] direction cosine matrix of a frame relative to a reference frame, a proper rotation
 * @return [-] principal rotation vector of the frame relative to the reference frame, norm in [0, pi]
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> dcmToPrv(const Eigen::Matrix3<ScalarT>& dcm) {
    const Eigen::AngleAxis<ScalarT> angleAxis(dcm.transpose());
    return angleAxis.angle() * angleAxis.axis();
}

/**
 * Compute the MRP time derivative from the angular velocity,
 * d(sigma)/dt = 1/4 [B(sigma)] omega.
 *
 * @param mrp [-] MRP set of a frame relative to a reference frame
 * @param omega [rad/s] angular velocity of the same frame relative to the reference frame, in components of the
 * frame the MRP set describes
 * @return [1/s] MRP time derivative
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> dmrp(const Eigen::Vector3<ScalarT>& mrp, const Eigen::Vector3<ScalarT>& omega) {
    const Eigen::Matrix3<ScalarT> B = bmatMrp(mrp);
    return B * omega / ScalarT(4);
}

/**
 * Compute the angular velocity from the MRP time derivative, omega = 4 [B(sigma)]^-1 d(sigma)/dt, with
 * [B(sigma)]^-1 from binvMrp. This is the inverse of dmrp.
 *
 * @param mrp [-] MRP set of a frame relative to a reference frame
 * @param dmrp [1/s] MRP time derivative
 * @return [rad/s] angular velocity of the frame relative to the reference frame, in components of the frame the MRP
 * set describes
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> dmrpToOmega(const Eigen::Vector3<ScalarT>& mrp, const Eigen::Vector3<ScalarT>& dmrp) {
    const Eigen::Matrix3<ScalarT> Binv = binvMrp(mrp);
    return ScalarT(4) * Binv * dmrp;
}

/**
 * Compute the second time derivative of the MRP set from the angular velocity and angular acceleration,
 *   d^2(sigma)/dt^2 = 1/4 ([B(sigma)] d(omega)/dt + [dB/dt] omega)
 * with [B(sigma)] from bmatMrp and [dB/dt] from bmatDotMrp.
 *
 * @param mrp [-] MRP set of a frame relative to a reference frame
 * @param dmrp [1/s] MRP time derivative; must equal dmrp(mrp, omega)
 * @param omega [rad/s] angular velocity of the frame relative to the reference frame, in components of the frame the
 * MRP set describes
 * @param domega [rad/s^2] angular acceleration of the frame relative to the reference frame, in the same components
 * @return [1/s^2] second time derivative of the MRP set
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> ddmrp(const Eigen::Vector3<ScalarT>& mrp,
                              const Eigen::Vector3<ScalarT>& dmrp,
                              const Eigen::Vector3<ScalarT>& omega,
                              const Eigen::Vector3<ScalarT>& domega) {
    const Eigen::Matrix3<ScalarT> B = bmatMrp(mrp);
    const Eigen::Matrix3<ScalarT> Bdot = bmatDotMrp(mrp, dmrp);

    return (B * domega + Bdot * omega) / ScalarT(4);
}

/**
 * Compute the angular acceleration from the first and second time derivatives of the MRP set,
 *   d(omega)/dt = 4 [B(sigma)]^-1 (d^2(sigma)/dt^2 - [dB/dt] [B(sigma)]^-1 d(sigma)/dt)
 * with [B(sigma)]^-1 from binvMrp and [dB/dt] from bmatDotMrp.
 *
 * @param mrp [-] MRP set of a frame relative to a reference frame
 * @param dmrp [1/s] MRP time derivative
 * @param ddmrp [1/s^2] second time derivative of the MRP set
 * @return [rad/s^2] angular acceleration of the frame relative to the reference frame, in components of the frame the
 * MRP set describes
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> ddmrpTodOmega(const Eigen::Vector3<ScalarT>& mrp,
                                      const Eigen::Vector3<ScalarT>& dmrp,
                                      const Eigen::Vector3<ScalarT>& ddmrp) {
    const Eigen::Matrix3<ScalarT> Binv = binvMrp(mrp);
    const Eigen::Matrix3<ScalarT> Bdot = bmatDotMrp(mrp, dmrp);

    return ScalarT(4) * Binv * (ddmrp - Bdot * Binv * dmrp);
}

/**
 * Convert Euler parameters to the principal MRP set.
 * The result represents the shortest rotation, with norm <= 1
 * up to floating-point rounding.
 * At exactly 180 deg, q and -q may produce opposite MRP sets
 * that represent the same attitude.
 *
 * @param ep [-] unit Euler parameters (q0, q1, q2, q3), scalar first
 * @return [-] principal MRP set
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> epToMrp(const Eigen::Vector4<ScalarT>& ep) {
    if (ep(0) >= ScalarT(0)) {
        return ep.template tail<3>() / (ScalarT(1) + ep(0));
    }
    return -ep.template tail<3>() / (ScalarT(1) - ep(0));
}

/**
 * Convert a direction cosine matrix to the MRP set with norm at most 1.
 * The DCM maps reference-frame components to body-frame components, so its transpose is the rotation matrix that
 * Eigen uses. Eigen converts that rotation matrix to a quaternion, which is reordered to scalar first,
 * (q0, q1, q2, q3), and converted to the MRP set with epToMrp.
 *
 * @param dcm [-] direction cosine matrix; must be a proper rotation (orthonormal, det = +1)
 * @return [-] MRP set, norm <= 1 up to rounding (equal to 1 at a 180 deg rotation)
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> dcmToMrp(const Eigen::Matrix3<ScalarT>& dcm) {
    const Eigen::Quaternion<ScalarT> q(dcm.transpose());
    return epToMrp(Eigen::Vector4<ScalarT>(q.w(), q.x(), q.y(), q.z()));
}

/**
 * Compute the skew-symmetric cross-product matrix of a 3D vector.
 *
 * The matrix satisfies [v~]u = v x u, where
 *   [v~] = [  0  -v3   v2 ]
 *          [ v3    0  -v1 ]
 *          [-v2   v1    0 ]
 *
 * @param vector input 3D vector v = (v1, v2, v3)
 * @return skew-symmetric cross-product matrix
 */
template <typename ScalarT>
Eigen::Matrix3<ScalarT> tildeMatrix(const Eigen::Vector3<ScalarT>& vector) {
    Eigen::Matrix3<ScalarT> tilde;
    tilde << ScalarT(0), -vector(2), vector(1), vector(2), ScalarT(0), -vector(0), -vector(1), vector(0), ScalarT(0);
    return tilde;
}

/**
 * Convert an MRP set to Euler parameters,
 * q0 = (1 - |sigma|^2) / (1 + |sigma|^2) and (q1, q2, q3) = 2 sigma / (1 + |sigma|^2), scalar first.
 *
 * A shadow set (|sigma| > 1) gives q0 < 0, which describes the same attitude as the principal set.
 *
 * @param mrp [-] MRP set of a frame relative to a reference frame
 * @return [-] unit Euler parameters (q0, q1, q2, q3), scalar first
 */
template <typename ScalarT>
Eigen::Vector4<ScalarT> mrpToEp(const Eigen::Vector3<ScalarT>& mrp) {
    const ScalarT mrpSquared = mrp.squaredNorm();
    const ScalarT denom = ScalarT(1) + mrpSquared;
    Eigen::Vector4<ScalarT> ep;
    ep(0) = (ScalarT(1) - mrpSquared) / denom;
    ep.template tail<3>() = ScalarT(2) * mrp / denom;
    return ep;
}

/**
 * Convert an MRP set to its direction cosine matrix.
 * The MRP set is converted to Euler parameters with mrpToEp. The Euler parameters are passed to the Eigen quaternion
 * constructor scalar first, (q0, q1, q2, q3), and Eigen converts the quaternion to its rotation matrix. The DCM maps
 * reference-frame components to body-frame components, so it is the transpose of that rotation matrix.
 *
 * Principal and shadow MRP sets produce the same DCM.
 *
 * @param mrp [-] MRP set of a frame relative to a reference frame
 * @return [-] 3x3 direction cosine matrix
 */
template <typename ScalarT>
Eigen::Matrix3<ScalarT> mrpToDcm(const Eigen::Vector3<ScalarT>& mrp) {
    const Eigen::Vector4<ScalarT> ep = mrpToEp(mrp);
    const Eigen::Quaternion<ScalarT> q(ep(0), ep(1), ep(2), ep(3));
    return q.toRotationMatrix().transpose();
}

/**
 * Convert an MRP set to the principal rotation vector, prv = 4 atan(|sigma|) sigma / |sigma|.
 *
 * The angle is in [0, pi] for a principal set (|sigma| <= 1) and in (pi, 2 pi) for a shadow set (|sigma| > 1); the
 * function does not switch a shadow set to the short rotation. A zero MRP set gives a zero vector, and any nonzero
 * set, however small, keeps its rotation.
 *
 * @param mrp [-] MRP set of a frame relative to a reference frame
 * @return [-] principal rotation vector, angle times unit axis
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> mrpToPrv(const Eigen::Vector3<ScalarT>& mrp) {
    const ScalarT norm = mrp.stableNorm();
    if (norm == ScalarT(0)) {
        return Eigen::Vector3<ScalarT>::Zero();
    }
    return mrp / norm * (ScalarT(4) * std::atan(norm));
}

/**
 * Convert an MRP set to 3-2-1 Euler angles (yaw, pitch, roll).
 *
 * The MRP set is converted to Euler parameters with mrpToEp. The angles are then
 * extracted directly from the required DCM entries expressed in terms of the
 * Euler parameters, without constructing the full DCM.
 *
 * Pitch is computed using atan2 rather than asin to improve numerical
 * robustness near +/-90 deg and avoid domain errors caused by
 * floating-point rounding.
 *
 * The 3-2-1 Euler angle representation is singular at +/-90 deg pitch.
 * Near these singularities, yaw and roll become ill-conditioned.
 * At the singularities, yaw and roll cannot be uniquely determined
 * individually. No explicit gimbal-lock convention is applied.
 *
 * @param mrp [-] MRP set of a frame relative to a reference frame
 * @return [rad] 3-2-1 Euler angles (yaw, pitch, roll);
 *         yaw and roll in [-pi, pi], pitch in [-pi/2, pi/2]
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> mrpToEulerAngles321(const Eigen::Vector3<ScalarT>& mrp) {
    const Eigen::Vector4<ScalarT> ep = mrpToEp(mrp);

    const ScalarT r00 = ep(0) * ep(0) + ep(1) * ep(1) - ep(2) * ep(2) - ep(3) * ep(3);
    const ScalarT r01 = ScalarT(2) * (ep(1) * ep(2) + ep(0) * ep(3));
    const ScalarT r02 = ScalarT(2) * (ep(1) * ep(3) - ep(0) * ep(2));

    return Eigen::Vector3<ScalarT>(std::atan2(r01, r00),
                                   std::atan2(-r02, std::sqrt(r00 * r00 + r01 * r01)),
                                   std::atan2(ScalarT(2) * (ep(2) * ep(3) + ep(0) * ep(1)),
                                              ep(0) * ep(0) - ep(1) * ep(1) - ep(2) * ep(2) + ep(3) * ep(3)));
}

/**
 * Convert a principal rotation vector to its direction cosine matrix.
 * The angle is the norm of the PRV and the unit axis is the PRV divided by the angle. Eigen converts the angle and axis
 * to a quaternion and the quaternion to its rotation matrix. The DCM maps reference-frame components to rotated-frame
 * components, so it is the transpose of that rotation matrix. Any angle is valid.
 *
 * @param prv [-] principal rotation vector, angle times unit axis
 * @return [-] direction cosine matrix; identity if prv is zero
 */
template <typename ScalarT>
Eigen::Matrix3<ScalarT> prvToDcm(const Eigen::Vector3<ScalarT>& prv) {
    const ScalarT angle = prv.stableNorm();
    if (angle == ScalarT(0)) {
        return Eigen::Matrix3<ScalarT>::Identity();
    }
    const Eigen::Quaternion<ScalarT> q(Eigen::AngleAxis<ScalarT>(angle, prv / angle));
    return q.toRotationMatrix().transpose();
}

/**
 * Convert a principal rotation vector to the MRP set, sigma = tan(|prv| / 4) prv / |prv|.
 *
 * For an angle up to pi the result is the principal set (|sigma| <= 1); for an angle in (pi, 2 pi) it is the shadow
 * set (|sigma| > 1), which describes the same attitude; mrpSwitch gives the principal set. The norm grows without
 * bound as the angle approaches 2 pi. A zero PRV gives a zero MRP set, and any nonzero PRV, however small, keeps its
 * rotation.
 *
 * @param prv [-] principal rotation vector, angle times unit axis
 * @return [-] MRP set
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> prvToMrp(const Eigen::Vector3<ScalarT>& prv) {
    const ScalarT angle = prv.stableNorm();
    if (angle == ScalarT(0)) {
        return Eigen::Vector3<ScalarT>::Zero();
    }
    return prv / angle * std::tan(angle / ScalarT(4));
}

/**
 * Convert 3-2-1 Euler angles (yaw, pitch, roll) to the MRP set with norm at most 1.
 * Eigen builds the quaternion as the product of the three axis rotations, yaw about Z, then pitch about Y, then roll
 * about X. The quaternion is reordered to scalar first, (q0, q1, q2, q3), and converted to the MRP set with epToMrp.
 *
 * @param euler321 [rad] 3-2-1 Euler angles (yaw, pitch, roll)
 * @return [-] MRP set, norm <= 1
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> eulerAngles321ToMrp(const Eigen::Vector3<ScalarT>& euler321) {
    const Eigen::Quaternion<ScalarT> q = Eigen::AngleAxis<ScalarT>(euler321(0), Eigen::Vector3<ScalarT>::UnitZ()) *
                                         Eigen::AngleAxis<ScalarT>(euler321(1), Eigen::Vector3<ScalarT>::UnitY()) *
                                         Eigen::AngleAxis<ScalarT>(euler321(2), Eigen::Vector3<ScalarT>::UnitX());
    return epToMrp(Eigen::Vector4<ScalarT>(q.w(), q.x(), q.y(), q.z()));
}

/**
 * Compute the principal rotation vector of two successive rotations: first prv1, then prv2 relative
 * to the frame that prv1 reaches. For example, prv_BN = addPrv(prv_PN, prv_BP).
 *
 * Eigen converts each rotation, its norm as the angle and the PRV divided by the norm as the axis, to a quaternion; a
 * zero PRV gives the identity quaternion. The quaternions are multiplied, q1 * q2, which applies prv1 first and then
 * prv2. Eigen::AngleAxis converts the product to an angle and a unit axis. It takes the angle from |q0|, so the
 * result is the short rotation, with an angle in [0, pi]. A composition equal to the identity gives a zero vector.
 *
 * @param prv1 [-] principal rotation vector of the first rotation, frame 1 relative to the reference frame
 * @param prv2 [-] principal rotation vector of the second rotation, frame 2 relative to frame 1
 * @return [-] principal rotation vector of frame 2 relative to the reference frame, norm in [0, pi]
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> addPrv(const Eigen::Vector3<ScalarT>& prv1, const Eigen::Vector3<ScalarT>& prv2) {
    const ScalarT angle1 = prv1.stableNorm();
    const ScalarT angle2 = prv2.stableNorm();
    const Eigen::Quaternion<ScalarT> q1 =
        (angle1 == ScalarT(0)) ? Eigen::Quaternion<ScalarT>::Identity()
                               : Eigen::Quaternion<ScalarT>(Eigen::AngleAxis<ScalarT>(angle1, prv1 / angle1));
    const Eigen::Quaternion<ScalarT> q2 =
        (angle2 == ScalarT(0)) ? Eigen::Quaternion<ScalarT>::Identity()
                               : Eigen::Quaternion<ScalarT>(Eigen::AngleAxis<ScalarT>(angle2, prv2 / angle2));
    const Eigen::AngleAxis<ScalarT> result(q1 * q2);
    return result.angle() * result.axis();
}

/**
 * Compute the MRP set of two successive rotations: first mrp1, then mrp2 relative to the frame that
 * mrp1 reaches. For example, sigma_BN = addMrp(sigma_PN, sigma_BP).
 * If the denominator is near zero, the shadow set of mrp1 is used instead.
 * The result represents the shortest total rotation. Near 180 deg both MRP sets are almost equally
 * short, so a small change in the inputs can switch the result to the other set.
 *
 * @param mrp1 [-] MRP set of the first rotation, frame 1 relative to the reference frame
 * @param mrp2 [-] MRP set of the second rotation, frame 2 relative to frame 1
 * @return [-] MRP set of frame 2 relative to the reference frame, norm <= 1
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> addMrp(const Eigen::Vector3<ScalarT>& mrp1, const Eigen::Vector3<ScalarT>& mrp2) {
    const ScalarT mrp2Squared = mrp2.squaredNorm();
    Eigen::Vector3<ScalarT> mrp1Shadow(mrp1);
    ScalarT denominator = ScalarT(1) + mrp1.squaredNorm() * mrp2Squared - ScalarT(2) * mrp1.dot(mrp2);
    if (std::abs(denominator) < ScalarT(0.1)) {
        mrp1Shadow = mrpShadow(mrp1);  // Shadow set
        denominator = ScalarT(1) + mrp1Shadow.squaredNorm() * mrp2Squared - ScalarT(2) * mrp1Shadow.dot(mrp2);
    }
    assert(std::abs(denominator) > Types<ScalarT>::eps);
    const Eigen::Vector3<ScalarT> numerator = (ScalarT(1) - mrp1Shadow.squaredNorm()) * mrp2 +
                                              (ScalarT(1) - mrp2Squared) * mrp1Shadow -
                                              ScalarT(2) * mrp2.cross(mrp1Shadow);
    // Return the principal MRP set (norm <= 1).
    return mrpSwitch(Eigen::Vector3<ScalarT>(numerator / denominator), ScalarT(1));
}

/**
 * Compute the MRP set of the relative rotation from frame 2 to frame 1, given the MRP sets of both
 * frames relative to a common reference frame. For example, sigma_BR = subMrp(sigma_BN, sigma_RN).
 * If the denominator is near zero, the shadow set of mrp1 is used instead.
 * The result represents the shortest rotation between the two frames. Near 180 deg both MRP sets are
 * almost equally short, so a small change in the inputs can switch the result to the other set.
 *
 * @param mrp1 [-] MRP set of frame 1 relative to the reference frame
 * @param mrp2 [-] MRP set of frame 2 relative to the reference frame
 * @return [-] MRP set of frame 1 relative to frame 2, norm <= 1
 */
template <typename ScalarT>
Eigen::Vector3<ScalarT> subMrp(const Eigen::Vector3<ScalarT>& mrp1, const Eigen::Vector3<ScalarT>& mrp2) {
    const ScalarT mrp2Squared = mrp2.squaredNorm();
    Eigen::Vector3<ScalarT> mrp1Shadow(mrp1);
    ScalarT denominator = ScalarT(1) + mrp2Squared * mrp1.squaredNorm() + ScalarT(2) * mrp2.dot(mrp1);
    if (std::abs(denominator) < ScalarT(0.1)) {
        mrp1Shadow = mrpShadow(mrp1);  // Shadow set
        denominator = ScalarT(1) + mrp2Squared * mrp1Shadow.squaredNorm() + ScalarT(2) * mrp2.dot(mrp1Shadow);
    }
    assert(std::abs(denominator) > Types<ScalarT>::eps);
    const Eigen::Vector3<ScalarT> numerator = (ScalarT(1) - mrp2Squared) * mrp1Shadow -
                                              (ScalarT(1) - mrp1Shadow.squaredNorm()) * mrp2 +
                                              ScalarT(2) * mrp1Shadow.cross(mrp2);
    // Return the principal MRP set (norm <= 1).
    return mrpSwitch(Eigen::Vector3<ScalarT>(numerator / denominator), ScalarT(1));
}

#endif  // RIGIDBODYKINEMATICS_HPP
