import pathlib
from typing import Protocol

import mink
import mujoco
import numpy as np
import numpy.typing as npt


class ArmSolver(Protocol):
    def forward(self, joints: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]: ...

    def backward(
        self,
        pose: npt.NDArray[np.float64],
        prev_joints: npt.NDArray[np.float64] | None = None,
    ) -> npt.NDArray[np.float64]: ...


class MujocoSolver:
    def __init__(self, xml_file: pathlib.Path, max_iters: int = 20):
        spec = mujoco.MjSpec.from_file(str(xml_file))
        # only kinematics and inertia are needed, skip loading the meshes
        for geom in [g for g in spec.geoms if g.type == mujoco.mjtGeom.mjGEOM_MESH]:
            spec.delete(geom)
        for mesh in list(spec.meshes):
            spec.delete(mesh)
        # End Effector Frame, we will protrude it a little from the
        # last motor (for grippers)
        spec.joint("joint6").parent.add_site(name="ee", pos=[0, 0, 0.2])
        self.model = spec.compile()
        self.configuration = mink.Configuration(self.model)
        self.limits = [mink.ConfigurationLimit(self.model)]
        self.max_iters = max_iters

        # position matters more than orientation, with a light pull towards
        # zero to keep away from odd configurations
        self.ef_task = mink.FrameTask(
            frame_name="ee",
            frame_type="site",
            position_cost=1.0,
            orientation_cost=0.3,
            lm_damping=1.0,
        )
        self.posture_task = mink.PostureTask(self.model, cost=0.003)
        self.posture_task.set_target(np.zeros(self.model.nq))
        # l2 regularisation towards the previous solution, keeps consecutive
        # solves from jumping between ik branches
        self.smooth_task = mink.PostureTask(self.model, cost=0.1)

    def forward(self, joints: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
        self.configuration.update(joints)
        return self.configuration.get_transform_frame_to_world("ee", "site").as_matrix()

    def backward(
        self,
        pose: npt.NDArray[np.float64],
        prev_joints: npt.NDArray[np.float64] | None = None,
    ) -> npt.NDArray[np.float64]:
        if prev_joints is None:
            prev_joints = np.zeros(6)
        self.configuration.update(prev_joints)
        self.ef_task.set_target(mink.SE3.from_matrix(pose))
        self.smooth_task.set_target(prev_joints)
        tasks = [self.ef_task, self.posture_task, self.smooth_task]
        for _ in range(self.max_iters):
            # dt = 1 so each step is a full joint displacement
            vel = mink.solve_ik(
                self.configuration,
                tasks,
                1.0,
                "quadprog",
                damping=1e-3,
                limits=self.limits,
            )
            self.configuration.integrate_inplace(vel, 1.0)
            if np.linalg.norm(vel) < 1e-4:
                break
        return self.configuration.q.copy()
