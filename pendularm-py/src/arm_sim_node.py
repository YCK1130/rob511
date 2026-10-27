import os

from pendularm.nodes.arm_sim_node import node
from pendularm.transport import GATEWAY


def link_count():
    return 3 if os.environ.get("ARM_SIM_LINKS") == "3" else 2


def main():
    links = link_count()
    print("arm_sim_node ({} links) connecting to {}:{}".format(links, *GATEWAY), flush=True)
    node.run(GATEWAY, links)


if __name__ == "__main__":
    main()
