from motion_planning.lib.transport import GATEWAY
from motion_planning.nodes.path_planner_2d_node import node


def main():
    print("path_planner_2d connecting to {}:{}".format(*GATEWAY), flush=True)
    node.run(GATEWAY)


if __name__ == "__main__":
    main()
