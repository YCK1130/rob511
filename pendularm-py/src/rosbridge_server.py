from pendularm.broker import Broker
from pendularm.server import serve
from pendularm.transport import GATEWAY, listen


def main():
    listener = listen(GATEWAY)
    print("rosbridge_server listening on {}:{}".format(*GATEWAY), flush=True)
    serve(listener, Broker())


if __name__ == "__main__":
    main()
