from pendularm.nodes.ik_node import node
from pendularm.transport import GATEWAY


def main():
    print("ik_node connecting to {}:{}".format(*GATEWAY), flush=True)
    node.run(GATEWAY)


if __name__ == "__main__":
    main()
