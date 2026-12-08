// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <Eigen/Core>

namespace _adaptive_laws_ {
enum class AdaptiveGradientDirection { Negative, Positive };

// The error dynamics determine the gradient sign. Leakage damps the estimate
// for either sign. Gamma is positive definite, gate is in [0,1], and sigma >= 0.
template<class G,class Phi,class Q,class K>
inline typename K::PlainObject gradientDeadZoneEMod(
    const Eigen::MatrixBase<G>& Gamma,double gate,
    const Eigen::MatrixBase<Phi>& phi,const Eigen::MatrixBase<Q>& q,
    double sigma,const Eigen::MatrixBase<K>& estimate,
    AdaptiveGradientDirection direction)
{
    const double sign=direction==AdaptiveGradientDirection::Negative?-1.:1.;
    return (gate*Gamma*(sign*phi*q-sigma*q.norm()*estimate)).eval();
}

} // namespace _adaptive_laws_
