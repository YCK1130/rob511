from astar_project.nodes import planner_node
from astar_project.transport import GATEWAY


def main():
    print("astar_node connecting to {}:{}".format(*GATEWAY), flush=True)
    planner_node.run(GATEWAY)


if __name__ == "__main__":
    main()
