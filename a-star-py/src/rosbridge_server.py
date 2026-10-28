from astar_project.lib.broker import Broker
from astar_project.lib.server import serve
from astar_project.lib.transport import GATEWAY, listen


def main():
    listener = listen(GATEWAY)
    print("rosbridge_server listening on {}:{}".format(*GATEWAY), flush=True)
    serve(listener, Broker())


if __name__ == "__main__":
    main()
