"""Optional rigid-body contact model. No attachment constraint or cube teleport."""

import pybullet as b


class Contact:
    def __init__(self, s):
        self.cid = b.connect(b.DIRECT)
        b.setGravity(0, 0, -9.81)
        b.setTimeStep(1 / 240)
        b.setPhysicsEngineParameter(numSolverIterations=120, numSubSteps=4)

        def box(half, pos, mass=0):
            return b.createMultiBody(
                mass, b.createCollisionShape(b.GEOM_BOX, halfExtents=half), -1, pos
            )

        box([1, 1, 0.01], [0, 0, -0.01])
        self.wall = box([0.4, 0.012, s.wall / 2], [0.36, 0, s.wall / 2])
        self.cube = box([0.02] * 3, [s.x, s.y, 0.0201], s.mass)
        b.changeDynamics(self.cube, -1, lateralFriction=s.mu)
        finger = b.createCollisionShape(b.GEOM_BOX, halfExtents=[0.015, 0.004, 0.018])
        self.hand = b.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=-1,
            basePosition=[0.34, -0.16, 0.18],
            linkMasses=[0.02, 0.02],
            linkCollisionShapeIndices=[finger, finger],
            linkVisualShapeIndices=[-1, -1],
            linkPositions=[[0, 0, 0]] * 2,
            linkOrientations=[[0, 0, 0, 1]] * 2,
            linkInertialFramePositions=[[0, 0, 0]] * 2,
            linkInertialFrameOrientations=[[0, 0, 0, 1]] * 2,
            linkParentIndices=[0, 0],
            linkJointTypes=[b.JOINT_PRISMATIC] * 2,
            linkJointAxis=[[0, 1, 0], [0, -1, 0]],
        )
        for j in range(2):
            b.resetJointState(self.hand, j, 0.039)
            b.changeDynamics(self.hand, j, lateralFriction=1)
        # A parallel gripper has one opening degree of freedom. Without a
        # mechanical coupling both jaws can drift together during transport.
        gear = b.createConstraint(
            self.hand, 0, self.hand, 1, b.JOINT_GEAR,
            [0, 1, 0], [0, 0, 0], [0, 0, 0]
        )
        # The joint axes point in opposite directions, so q0 == q1.
        b.changeConstraint(gear, gearRatio=-1, erp=0.5, maxForce=40)
        self.last = (0.34, -0.16, 0.18)

    def step(self, tip, stage, force, i):
        closed = stage in ("close", "lift", "carry", "lower")
        b.resetBasePositionAndOrientation(self.hand, self.last, [0, 0, 0, 1])
        b.resetBaseVelocity(self.hand, [(x - y) * 240 for x, y in zip(tip, self.last)])
        self.last = tip
        for j in range(2):
            b.setJointMotorControl2(
                self.hand,
                j,
                b.POSITION_CONTROL,
                targetPosition=0.012 if closed else 0.039,
                force=force,
                maxVelocity=0.12,
            )
        b.stepSimulation()
        hit = any(
            b.getContactPoints(self.wall, body) for body in (self.hand, self.cube)
        )
        return b.getBasePositionAndOrientation(self.cube)[0], hit

    def close(self):
        b.disconnect(self.cid)
