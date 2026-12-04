from motion_planning.lib.transport import GATEWAY
from motion_planning.nodes.motion_planner_node import node


def main():
    print("motion_planner connecting to {}:{}".format(*GATEWAY), flush=True)
    node.run(GATEWAY)


if __name__ == "__main__":
    main()
