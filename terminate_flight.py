"""
python.exe .\terminate_flight.py tcp 127.0.0.1:5762 
"""

from pymavlink import mavutil
import sys

def connect_drone(target_protocol, target_ip, target_port):
    master = mavutil.mavlink_connection(f'{target_protocol}:{target_ip}:{target_port}')
    master.wait_heartbeat()
    print("Connected to the drone.")
    return master

def execute_flight_termination(master):
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_FLIGHTTERMINATION,
        0,
        1, 0, 0, 0, 0, 0, 0
    )
    print("Flight termination command sent.")


def main(target_protocol, target_ip, target_port):
    master = connect_drone(target_protocol, target_ip, target_port)
    execute_flight_termination(master)

    while True:
        msg = master.recv_match(blocking=True)
        if not msg:
            continue
        print(f"Received message: {msg}")
        if msg.get_type() == 'COMMAND_ACK':
            if msg.command == mavutil.mavlink.MAV_CMD_DO_FLIGHTTERMINATION:
                if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    print("Flight termination command accepted.")
                else:
                    print(f"Flight termination failed: {msg.result}")
            break

if __name__ == "__main__":
    if len(sys.argv) != 3:
        print("Usage: python flight_termination.py <protocol> <target_ip:target_port>")
        sys.exit(1)

    target_protocol = sys.argv[1]
    target_ip, target_port = sys.argv[2].split(':')
    target_port = int(target_port)
    main(target_protocol, target_ip, target_port)