from urdf_fk.nodes.joint_state_publisher_node import node
from urdf_fk.transport import GATEWAY


def main():
    print("joint_state_publisher connecting to {}:{}".format(*GATEWAY), flush=True)
    node.run(GATEWAY)


if __name__ == "__main__":
    main()
