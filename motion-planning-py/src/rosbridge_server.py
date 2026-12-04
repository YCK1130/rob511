from motion_planning.lib.broker import Broker
from motion_planning.lib.server import serve
from motion_planning.lib.transport import GATEWAY, listen


def main():
    listener = listen(GATEWAY)
    print("rosbridge_server listening on {}:{}".format(*GATEWAY), flush=True)
    serve(listener, Broker())


if __name__ == "__main__":
    main()
