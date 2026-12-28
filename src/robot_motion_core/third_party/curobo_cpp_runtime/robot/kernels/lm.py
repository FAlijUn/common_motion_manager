# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""LM matrix solve and trust-region kernels shared by full and differential IK."""

import warp as wp


@wp.func
def _accept_lm_step(
    current_error: wp.float32,
    candidate_error: wp.float32,
    predicted_reduction: wp.float32,
    rho_min: wp.float32,
) -> wp.bool:
    actual_reduction = current_error - candidate_error
    trust_ratio = actual_reduction / (predicted_reduction + 1.0e-8)
    return (
        predicted_reduction > 0.0
        and wp.isfinite(predicted_reduction)
        and wp.isfinite(trust_ratio)
        and actual_reduction >= 0.0
        and trust_ratio >= rho_min
    )


def create_lm_warp_kernel(dof: int, n_res: int, warp_kernel):
    RES = wp.constant(n_res)
    COORD = wp.constant(dof)

    # create warp kernel here:
    def _lm_step_template(
        jacobians: wp.array3d(dtype=wp.float32),  # (num_problems, n_residuals, n_coords)
        Jtresiduals: wp.array2d(dtype=wp.float32),  # (num_problems, n_coords)
        lambda_values: wp.array1d(dtype=wp.float32),  # (num_problems)
        joint_position_in: wp.array2d(dtype=wp.float32),  # (num_problems, n_coords)
        # outputs
        new_joint_position: wp.array2d(dtype=wp.float32),  # (num_problems, n_coords)
        pred_reduction_out: wp.array1d(dtype=wp.float32),  # (num_problems)
    ):
        problem_idx = wp.tid()
        J = wp.tile_load(jacobians[problem_idx], shape=(RES, COORD))
        lam = lambda_values[problem_idx]
        Jt = wp.tile_transpose(J)
        JtJ = wp.tile_zeros(shape=(COORD, COORD), dtype=wp.float32)
        wp.tile_matmul(Jt, J, JtJ)

        diag = wp.tile_zeros(shape=(COORD,), dtype=wp.float32)
        for i in range(COORD):
            diag[i] = lam

        A = wp.tile_diag_add(JtJ, diag)

        g = wp.tile_load(Jtresiduals[problem_idx], shape=(COORD,))

        rhs = wp.tile_map(wp.neg, g)
        L = wp.tile_cholesky(A)
        delta = wp.tile_cholesky_solve(L, rhs)

        local_joint_position = wp.tile_load(joint_position_in[problem_idx], shape=(COORD))

        updated_joint_position = wp.tile_map(wp.add, local_joint_position, delta)

        wp.tile_store(new_joint_position[problem_idx], updated_joint_position)

        lambda_delta = wp.tile_zeros(shape=(COORD), dtype=wp.float32)
        for i in range(COORD):
            lambda_delta[i] = lam * delta[i]

        diff = wp.tile_map(wp.sub, lambda_delta, g)
        prod = wp.tile_map(wp.mul, delta, diff)
        red = wp.tile_sum(prod)[0]
        pred_reduction_out[problem_idx] = 0.5 * red

    lm_solve_tiled = warp_kernel(
        f"_lm_solve_tiled_{COORD}_{RES}",
        enable_backward=False,
    )(_lm_step_template)

    return lm_solve_tiled


def create_lm_update_kernels(dof: int, num_links: int, warp_kernel):
    residuals = wp.constant(6 * num_links + dof)

    def _update_template(
        joint_position: wp.array2d(dtype=wp.float32),
        candidate: wp.array2d(dtype=wp.float32),
        jacobian: wp.array3d(dtype=wp.float32),
        candidate_jacobian: wp.array3d(dtype=wp.float32),
        jt_error: wp.array2d(dtype=wp.float32),
        candidate_jt_error: wp.array2d(dtype=wp.float32),
        current_error: wp.array(dtype=wp.float32),
        candidate_error: wp.array(dtype=wp.float32),
        predicted_reduction: wp.array(dtype=wp.float32),
        damping: wp.array(dtype=wp.float32),
        rho_min: wp.float32,
        damping_factor: wp.float32,
        damping_min: wp.float32,
        damping_max: wp.float32,
    ):
        problem_idx, joint_idx = wp.tid()
        accepted = _accept_lm_step(
            current_error[problem_idx], candidate_error[problem_idx],
            predicted_reduction[problem_idx], rho_min,
        )
        if accepted:
            joint_position[problem_idx, joint_idx] = candidate[problem_idx, joint_idx]
            jt_error[problem_idx, joint_idx] = candidate_jt_error[problem_idx, joint_idx]
            for row in range(residuals):
                jacobian[problem_idx, row, joint_idx] = candidate_jacobian[
                    problem_idx, row, joint_idx
                ]
        if joint_idx == 0:
            current_damping = damping[problem_idx]
            if accepted:
                current_damping = current_damping / damping_factor
            else:
                current_damping = current_damping * damping_factor
            damping[problem_idx] = wp.clamp(current_damping, damping_min, damping_max)

    update = warp_kernel(f"seed_ik_update_{dof}_{num_links}", enable_backward=False)(
        _update_template
    )

    def _update_error_template(
        current_error: wp.array(dtype=wp.float32),
        candidate_error: wp.array(dtype=wp.float32),
        predicted_reduction: wp.array(dtype=wp.float32),
        rho_min: wp.float32,
    ):
        problem_idx = wp.tid()
        if _accept_lm_step(
            current_error[problem_idx], candidate_error[problem_idx],
            predicted_reduction[problem_idx], rho_min,
        ):
            current_error[problem_idx] = candidate_error[problem_idx]

    # Update objectives after every joint lane has read the old objective.
    update_error = warp_kernel(f"seed_ik_update_error_{dof}_{num_links}", enable_backward=False)(
        _update_error_template
    )

    return update, update_error
