from astar_project.nodes import heap_node
from astar_project.transport import GATEWAY


def main():
    print("heap_node connecting to {}:{}".format(*GATEWAY), flush=True)
    heap_node.run(GATEWAY)


if __name__ == "__main__":
    main()
