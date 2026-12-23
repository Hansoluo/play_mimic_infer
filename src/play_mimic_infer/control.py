"""Pure control computation: observation assembly, policy call, joint targets.

Copied from play_supermimic/inference/control_step.py. No SDK, clock, disk or
simulator dependency; the hardware adapter feeds a StateSnapshot and a TaskCommand.
"""

import numpy as np

from .contract import (
    DEFAULT_Q,
    HIGH,
    LOW,
    POLICY_DT,
    ActuationCommand,
    ControlContext,
    finite,
    normalize_command,
)


def observation(state, command, context, tcp):
    velocity = normalize_command(command.velocity)
    phase = (
        np.array(
            [context.phase, (context.phase + 0.5) % 1, (context.phase + 0.5) % 1, context.phase]
        )
        if np.any(velocity)
        else np.zeros(4)
    )
    goal = finite(command.tcp, (3,))
    return finite(
        np.concatenate(
            (
                state.gyro,
                -state.upvector,
                velocity,
                phase,
                finite(state.q, (18,)) - DEFAULT_Q,
                finite(state.dq, (18,)),
                tcp,
                goal,
                tcp - goal,
                finite(context.previous_action, (18,)),
            )
        ).astype(np.float32),
        (76,),
    )


class Controller:
    """sm_direct_v2 mapping: legs from policy, arm from policy increments."""

    def __init__(self, policy, kinematics, hold_target, leg_scale=0.25, arm_scale=0.2):
        self.policy = policy
        self.kinematics = kinematics
        self.hold_target = np.asarray(hold_target, dtype=np.float32)
        self.leg_scale = float(leg_scale)
        self.arm_scale = float(arm_scale)

    def step(self, state, command, context, hold_arm=False):
        if command.frame != "armbase":
            raise ValueError("Adapter must convert targets to armbase before the pure control step")
        p = self.kinematics.tcp(state.q[12:])
        obs = observation(state, command, context, p)
        action = finite(self.policy(obs), (18,)).astype(np.float32)
        if hold_arm:
            arm = self.hold_target.astype(np.float32)
        else:
            arm = state.q[12:] + self.arm_scale * np.clip(action[12:], -1, 1)
        unclipped = np.r_[DEFAULT_Q[:12] + self.leg_scale * action[:12], arm]
        target = np.clip(unclipped, LOW, HIGH).astype(np.float32)
        phase = (
            (context.phase + 2 * POLICY_DT) % 1
            if np.any(normalize_command(command.velocity))
            else 0.0
        )
        return ActuationCommand(
            target,
            action,
            obs,
            arm - state.q[12:],
            ControlContext(phase, action.copy()),
            unclipped.copy(),
        )
