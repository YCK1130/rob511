from urdf_fk.broker import Broker
from urdf_fk.server import serve
from urdf_fk.transport import GATEWAY, listen


def main():
    listener = listen(GATEWAY)
    print("rosbridge_server listening on {}:{}".format(*GATEWAY), flush=True)
    serve(listener, Broker())


if __name__ == "__main__":
    main()
