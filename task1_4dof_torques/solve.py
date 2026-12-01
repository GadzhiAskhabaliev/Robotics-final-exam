#!/usr/bin/env python3
"""Final Exam Task 1 — aligned with Robotics_13 Static Forces / Jacobian lecture.

Prints DH table, transforms, Jᵀ, and torques from:
  • force propagation (lecture)
  • τ = Jᵀ F
"""

from __future__ import annotations

import sympy as sp

from dh import cumulative_transforms, dh_rows, symbols_robot
from statics import force_propagation, geometric_jacobian_base, torques_via_jacobian


def main():
    q, L, force = symbols_robot()
    joints, tool = dh_rows(q, L)

    print("=== Modified DH (lecture form: α_{i-1}, a_{i-1}, d_i, θ_i) ===")
    print("i | a_{i-1} | alpha_{i-1} | d_i | theta_i")
    for i, (a, alpha, d, theta) in enumerate(joints, start=1):
        print(f"{i} | {a} | {alpha} | {d} | {theta}")
    print(f"5(tool) | {tool[0]} | {tool[1]} | {tool[2]} | {tool[3]}")

    Ts = cumulative_transforms(q, L)
    print("\n=== ^0T_5 (simplified) ===")
    sp.pprint(Ts[-1])

    J = geometric_jacobian_base(q, L)
    print("\n=== J (6×4, base) ===")
    sp.pprint(J)
    print("\n=== J^T (4×6)  [Task 1.2] ===")
    sp.pprint(J.T)

    tau_prop = force_propagation(q, L, force)
    tau_jac, _, F0 = torques_via_jacobian(q, L, force)

    print("\n=== Tip wrench in base F0 = [R5 ⁵F; 0] ===")
    sp.pprint(F0)
    print("\n=== τ from force propagation (lecture) ===")
    sp.pprint(tau_prop)
    print("\n=== τ = J^T F0 ===")
    sp.pprint(tau_jac)
    print("\n=== difference (should be ~0) ===")
    sp.pprint(sp.simplify(tau_prop - tau_jac))

    subs = {
        q[0]: sp.Rational(1, 5),
        q[1]: -sp.Rational(2, 5),
        q[2]: sp.Rational(1, 2),
        q[3]: -sp.Rational(1, 4),
        L[0]: sp.Rational(2, 5),
        L[1]: sp.Rational(1, 5),
        force[0]: 10,
        force[1]: 3,
        force[2]: -5,
    }
    print("\n=== numeric τ (propagation) ===")
    print([float(t.subs(subs)) for t in tau_prop])
    print("=== numeric τ (J^T) ===")
    print([float(t.subs(subs)) for t in tau_jac])


if __name__ == "__main__":
    main()
