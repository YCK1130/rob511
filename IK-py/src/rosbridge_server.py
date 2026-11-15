from robot_ik.lib.broker import Broker
from robot_ik.lib.server import serve
from robot_ik.lib.transport import GATEWAY, listen


def main():
    listener = listen(GATEWAY)
    print("rosbridge_server listening on {}:{}".format(*GATEWAY), flush=True)
    serve(listener, Broker())


if __name__ == "__main__":
    main()
