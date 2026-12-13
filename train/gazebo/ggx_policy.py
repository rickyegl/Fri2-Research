"""Opt-in GraspGen-X starting grasps for simulated Gazebo tool transfers."""
from sim.scene import SIDES
from .ggx import choose
from .ggx_proposals import infer, nominal, samplers

TOOLS = frozenset({'ycb_037_scissors', 'ycb_042_adjustable_wrench'})


class ToolPlanner:
    """Initialize once per process. Feed the same stereo observation as plan_pair."""

    def __init__(self, weights, device='cpu'):
        self.models = samplers(weights, device)
        self.device = device

    def plan_pair(self, obs, xyz, j, seed, index):
        original = nominal(obs, xyz, j)
        if not original or obs[0].name not in TOOLS or len(xyz) < 100:
            return original
        arm = original[0].owners[j]
        if arm not in SIDES:
            return original
        poses, scores, _ = infer(xyz, arm, seed, obs[0].name, index, self.device,
                                 models=self.models)
        moves, _ = choose(obs[0], xyz, j, arm, poses, scores)
        return moves or original
