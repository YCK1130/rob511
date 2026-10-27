from urdf_fk.nodes.finite_state_machine_node import node
from urdf_fk.transport import GATEWAY


def main():
    print("finite_state_machine connecting to {}:{}".format(*GATEWAY), flush=True)
    node.run(GATEWAY)


if __name__ == "__main__":
    main()
