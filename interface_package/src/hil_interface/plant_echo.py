import argparse
import time

import grpc

from hil_interface.grpc_gen import hardware_pb2, hardware_pb2_grpc

def main():
    """PlantService stream printer, like ros2 topic echo / ros2 topic hz.
    Run the node first, then: python -m hil_interface.plant_echo
    """
    parser = argparse.ArgumentParser(description="print the PlantService stream")
    parser.add_argument("--host", default="localhost:50051", help="node address host:port")
    parser.add_argument("--hz", action="store_true", help="print the message rate instead")
    parser.add_argument("--once", action="store_true", help="print one message and exit")
    args = parser.parse_args()

    channel = grpc.insecure_channel(args.host)
    stub = hardware_pb2_grpc.PlantServiceStub(channel)
    count = 0
    window_start = time.perf_counter()
    try:
        for msg in stub.StreamPlant(hardware_pb2.StreamRequest()):
            if args.hz:
                count += 1
                elapsed = time.perf_counter() - window_start
                if elapsed >= 1.0:
                    print(f"average rate: {count / elapsed:.1f} Hz")
                    count = 0
                    window_start = time.perf_counter()
                continue
            q = msg.q
            print(
                f"stamp: {msg.stamp.ToDatetime().time()}  "
                f"q: w={q.w:+.5f} x={q.x:+.5f} y={q.y:+.5f} z={q.z:+.5f}"
            )
            if args.once:
                break
    except (KeyboardInterrupt, BrokenPipeError):
        pass  # Ctrl+C, or piped into head / grep that already exited
    except grpc.RpcError as error:
        print(f"stream ended: {error.code().name} {error.details()}")
    finally:
        channel.close()

if __name__ == "__main__":
    main()
