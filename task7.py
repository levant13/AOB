from math import pi
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


def get_joint_tree(sim, root_handle):

    joints = []
    def walk(obj):
        index = 0
        while True:
            child = sim.getObjectChild(obj, index)
            if child == -1:
                break

            obj_type = sim.getObjectType(child)
            if obj_type == sim.object_joint_type:
                joints.append(child)

            walk(child)
            index += 1

    walk(root_handle)
    return joints

def print_joint_info(sim, joints):
    print("Detected joints:")
    for i, j in enumerate(joints, start=1):
        alias = sim.getObjectAlias(j, 5)
        pos = sim.getJointPosition(j)
        print(f"  J{i}: handle={j}, alias={alias}, pos={pos:.4f}")


def set_joint_targets(sim, joints, q):
    for joint, angle in zip(joints, q):
        sim.setJointTargetPosition(joint, angle)


def step_n(sim, n):
    for _ in range(n):
        sim.step()


def main():
    client = RemoteAPIClient(host='localhost', port=23000)
    sim = client.require('sim')

    # Lấy robot UR5 theo tên trong Scene hierarchy
    ur5 = sim.getObject('/UR5')

    # Tự tìm toàn bộ joint nằm dưới UR5
    joints = get_joint_tree(sim, ur5)

    if len(joints) < 6:
        raise RuntimeError(
            f"Tìm thấy {len(joints)} joint dưới /UR5, chưa đủ 6 joint. "
            "Hãy expand cây UR5 trong CoppeliaSim để kiểm tra lại tên/path."
        )

    # Thường UR5 có đúng 6 joint chính
    joints = joints[:6]

    print_joint_info(sim, joints)

    sim.setStepping(True)
    sim.startSimulation()

    try:
        q_home = [0, 0, 0, 0, 0, 0]
        set_joint_targets(sim, joints, q_home)
        step_n(sim, 80)
        print("Home:", [round(sim.getJointPosition(j), 3) for j in joints])
        q1 = [0, -pi/4, pi/3, 0, pi/4, 0]
        set_joint_targets(sim, joints, q1)
        step_n(sim, 120)
        print("Pose 1:", [round(sim.getJointPosition(j), 3) for j in joints])
        q2 = [pi/6, -pi/3, pi/2, -pi/6, pi/3, pi/4]
        set_joint_targets(sim, joints, q2)
        step_n(sim, 120)
        print("Pose 2:", [round(sim.getJointPosition(j), 3) for j in joints])
        set_joint_targets(sim, joints, q_home)
        step_n(sim, 120)
        print("Back home:", [round(sim.getJointPosition(j), 3) for j in joints])

    finally:
        sim.stopSimulation()


if __name__ == "__main__":
    main()
    