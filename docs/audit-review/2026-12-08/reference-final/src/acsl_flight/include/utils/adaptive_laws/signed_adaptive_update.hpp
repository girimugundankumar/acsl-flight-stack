// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <Eigen/Core>

namespace _adaptive_laws_ {
enum class ParameterControlSign { Additive, Subtractive };
enum class AdaptiveGradientDirection { Negative, Positive };

// Explicit gradient orientation for architectures such as two-layer MRAC,
// where it must follow the derived error dynamics, not just one control term.
// Gamma is positive definite; gate is in [0,1], sigma >= 0. Leakage always
// damps the supplied estimate/offset, independently of gradient orientation.
// All inputs are finite and dimensionally compatible. Return owns its data.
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

// Ordinary direct-MRAC sign convention: additive K^T phi has negative gradient;
// subtractive Theta^T phi has positive gradient. This helper does not establish
// matching or select the correct signal for a different adaptive architecture.
template<class G,class Phi,class Q,class K>
inline typename K::PlainObject signedDeadZoneEMod(
    const Eigen::MatrixBase<G>& Gamma,double gate,
    const Eigen::MatrixBase<Phi>& phi,const Eigen::MatrixBase<Q>& q,
    double sigma,const Eigen::MatrixBase<K>& estimate,
    ParameterControlSign control_sign)
{
    return gradientDeadZoneEMod(Gamma,gate,phi,q,sigma,estimate,
        control_sign==ParameterControlSign::Additive?
        AdaptiveGradientDirection::Negative:AdaptiveGradientDirection::Positive);
}
} // namespace _adaptive_laws_
