# Superseded attitude-reference experiment

The earlier `attitude_reference_inertia_v1` experiment adapted a physical
inertia parameterization. It does not meet the project's direct-MRAC requirement
and has been removed from the current source.

Use [Direct geometric MRAC](Direct-Geometric-MRAC.md) for the replacement:
independent controller gains Kx, Kr and Theta, an attitude-aware reference model,
explicit matching equations and a joint rotational Lyapunov argument. No online
physical inertia estimate is formed. The configuration, validation limits and
remaining tasks are described there and in
[Control correction to-do](Control-Correction-TODO.md).
