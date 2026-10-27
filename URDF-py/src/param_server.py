from urdf_fk.nodes.param_server_node import node
from urdf_fk.transport import GATEWAY


def main():
    print("param_server connecting to {}:{}".format(*GATEWAY), flush=True)
    node.run(GATEWAY)


if __name__ == "__main__":
    main()
