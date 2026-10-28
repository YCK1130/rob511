from astar_project.lib.transport import GATEWAY
from astar_project.nodes import heap_node


def main():
    print("heap_node connecting to {}:{}".format(*GATEWAY), flush=True)
    heap_node.run(GATEWAY)


if __name__ == "__main__":
    main()
