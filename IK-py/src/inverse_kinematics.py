from robot_ik.lib.transport import GATEWAY
from robot_ik.nodes.inverse_kinematics_node import node


def main():
    print("inverse_kinematics connecting to {}:{}".format(*GATEWAY), flush=True)
    node.run(GATEWAY)


if __name__ == "__main__":
    main()
