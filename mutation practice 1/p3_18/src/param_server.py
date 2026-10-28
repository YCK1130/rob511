from urdf_fk.lib.transport import GATEWAY
from urdf_fk.nodes.param_server_node import node


def main():
    print("param_server connecting to {}:{}".format(*GATEWAY), flush=True)
    node.run(GATEWAY)


if __name__ == "__main__":
    main()
