from urdf_fk.lib.transport import GATEWAY
from urdf_fk.nodes.robot_world_state_publisher_node import node


def main():
    print("robot_world_state_publisher connecting to {}:{}".format(*GATEWAY), flush=True)
    node.run(GATEWAY)


if __name__ == "__main__":
    main()
