"""Motor-axis dry friction and viscosity from the 1 ms replay model."""

import torch
import warp as wp

from .motor_drive_math import joint_to_motor_velocity


wp.init()


@wp.kernel
def _solve_dry_friction(
    mobility: wp.array3d(dtype=wp.float32),
    free_velocity: wp.array2d(dtype=wp.float32),
    limit: float,
    reaction: wp.array2d(dtype=wp.float32),
):
    env = wp.tid()
    # Coordinate descent for the box-constrained friction reaction. Each
    # environment is independent, while its twelve motor axes are coupled.
    for iteration in range(60):
        largest_change = float(0.0)
        for axis in range(12):
            velocity = free_velocity[env, axis]
            for other in range(12):
                velocity += mobility[env, axis, other] * reaction[env, other]
            old = reaction[env, axis]
            new = wp.clamp(old - velocity / mobility[env, axis, axis], -limit, limit)
            reaction[env, axis] = new
            largest_change = wp.max(largest_change, wp.abs(new - old))
        if largest_change < 1e-8:
            break


def passive_motor_effort(mobility, free_velocity, identity, dry_friction_nm, viscous_nm_s_rad):
    """Solve the shared midpoint where dry friction and viscosity both act."""
    # Eliminate viscous torque first. The reduced problem has the same dry
    # friction limit at rest and in motion as the selected replay candidate.
    reduced = torch.linalg.solve_ex(
        identity + viscous_nm_s_rad * mobility,
        torch.cat((free_velocity.unsqueeze(-1), mobility), dim=-1),
    ).result
    free_dry = reduced[..., 0].contiguous()
    dry_mobility = reduced[..., 1:].contiguous()
    reaction = torch.zeros_like(free_dry)
    device = free_velocity.device
    stream = wp.stream_from_torch(torch.cuda.current_stream(device)) if free_velocity.is_cuda else None
    wp.launch(
        _solve_dry_friction,
        dim=free_dry.shape[0],
        inputs=[wp.from_torch(dry_mobility), wp.from_torch(free_dry), dry_friction_nm],
        outputs=[wp.from_torch(reaction)],
        device=str(device),
        stream=stream,
    )
    midpoint = free_dry + (dry_mobility @ reaction.unsqueeze(-1)).squeeze(-1)
    return reaction - viscous_nm_s_rad * midpoint


class MotorPassiveResistance:
    def __init__(self, robot, actuator, physics_dt, dry_friction_nm, viscous_nm_s_rad):
        self.view = robot.root_physx_view
        self.half_dt = 0.5 * physics_dt
        self.dry_friction_nm = dry_friction_nm
        self.viscous_nm_s_rad = viscous_nm_s_rad
        self.identity = torch.eye(12, device=actuator.motor_effort.device, dtype=torch.float32)
        axes = joint_to_motor_velocity(self.identity, actuator.thigh, actuator.shin)
        self.joint_map = axes[:, actuator.raw_transform.indices].contiguous()
        root_dofs = 0 if self.view.shared_metatype.fixed_base else 6
        self.motor_map = torch.nn.functional.pad(self.joint_map, (0, 0, root_dofs, 0))

    def __call__(self, joint_effort, motor_velocity, guarded):
        mass = self.view.get_generalized_mass_matrices()
        bias = (self.view.get_gravity_compensation_forces()
                + self.view.get_coriolis_and_centrifugal_compensation_forces())
        # Floating-base rows are unactuated. Include their inertia and
        # gravity so a free body can respond to joint torque.
        force = torch.nn.functional.pad(joint_effort, (mass.shape[-1] - 12, 0)) - bias
        motor_map = self.motor_map.expand(mass.shape[0], -1, -1)
        response = torch.linalg.solve_ex(mass, torch.cat((force.unsqueeze(-1), motor_map), dim=-1)).result
        motor_response = self.half_dt * (self.motor_map.T @ response)
        effort = passive_motor_effort(
            motor_response[..., 1:], motor_velocity + motor_response[..., 0],
            self.identity, self.dry_friction_nm, self.viscous_nm_s_rad,
        )
        return joint_effort + torch.where(guarded, 0.0, effort) @ self.joint_map.T


def bind_passive_resistance(env, env_ids, dry_friction_nm, viscous_nm_s_rad):
    """Bind the batched PhysX view after the scene has been created."""
    robot = env.scene["robot"]
    actuator = robot.actuators["legs"]
    actuator._passive_resistance = MotorPassiveResistance(
        robot, actuator, env.physics_dt, dry_friction_nm, viscous_nm_s_rad,
    )
    print(f"SIM2REAL_MOTOR_RESISTANCE dry_Nm={dry_friction_nm:g} "
          f"viscous_Nm_s_rad={viscous_nm_s_rad:g}", flush=True)
