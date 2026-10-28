from pendularm.lib.transport import GATEWAY
from pendularm.nodes.ik_action_node import node


def main():
    print("ik_action_node connecting to {}:{}".format(*GATEWAY), flush=True)
    node.run(GATEWAY)


if __name__ == "__main__":
    main()
