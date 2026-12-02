import numpy as np
from pymavlink import mavutil


"""

Generated looking-like real fly

"""

def generate_flight_flow() -> bytes:
    """Génère un flux binaire MAVLink simulant un vol complet (GCS <-> Drone)."""
    # Émetteur Drone (sysid=1, compid=1)
    drone = mavutil.mavlink.MAVLink(None)
    drone.srcSystem = 1
    drone.srcComponent = 1

    # Émetteur Station Sol / GCS (sysid=255, compid=190)
    gcs = mavutil.mavlink.MAVLink(None)
    gcs.srcSystem = 255
    gcs.srcComponent = 190

    packets: List[bytes] = []
    boot_ms = 1000

    # --- 1. STANDBY (Au sol, désarmé) ---
    packets.append(
        drone.heartbeat_encode(
            type=mavutil.mavlink.MAV_TYPE_QUADROTOR,
            autopilot=mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            custom_mode=4,  # GUIDED
            system_status=mavutil.mavlink.MAV_STATE_STANDBY,
        ).pack(drone)
    )

    # --- 2. ARMEMENT (GCS -> Drone, puis ACK Drone -> GCS) ---
    packets.append(
        gcs.command_long_encode(
            target_system=1,
            target_component=1,
            command=mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            confirmation=0,
            param1=1.0,  # 1 = Armer, 0 = Désarmer
            param2=0.0, param3=0.0, param4=0.0, param5=0.0, param6=0.0, param7=0.0,
        ).pack(gcs)
    )
    packets.append(
        drone.command_ack_encode(
            command=mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            result=mavutil.mavlink.MAV_RESULT_ACCEPTED,
        ).pack(drone)
    )

    # --- 3. DÉCOLLAGE À 20 MÈTRES ---
    packets.append(
        gcs.command_long_encode(
            target_system=1,
            target_component=1,
            command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            confirmation=0,
            param1=0.0, param2=0.0, param3=0.0, param4=0.0,
            param5=0.0, param6=0.0,
            param7=20.0,  # Altitude cible (mètres)
        ).pack(gcs)
    )
    packets.append(
        drone.command_ack_encode(
            command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            result=mavutil.mavlink.MAV_RESULT_ACCEPTED,
        ).pack(drone)
    )

    # --- 4. VOL EN CROISIÈRE (Montée + déplacement + télémétrie) ---
    waypoints = [
        # (lat, lon, alt_m, vx_cms, vy_cms, vz_cms, battery_pct)
        (48.856600, 2.352200, 10.0,   0,   0, -200, 98),  # Montée (vz négatif en NED)
        (48.856600, 2.352200, 20.0, 300,   0,    0, 95),  # Palier à 20 m, avance vers le Nord
        (48.856800, 2.352200, 20.0, 300, 100,    0, 92),  # Déplacement Nord-Est
        (48.857000, 2.352500, 20.0,   0,   0,    0, 89),  # Stationnaire au point cible
    ]

    for lat, lon, alt_m, vx, vy, vz, batt in waypoints:
        boot_ms += 2000

        # Heartbeat actif (armé)
        packets.append(
            drone.heartbeat_encode(
                type=mavutil.mavlink.MAV_TYPE_QUADROTOR,
                autopilot=mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode=(
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                    | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                ),
                custom_mode=4,
                system_status=mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(drone)
        )

        # Position GPS
        packets.append(
            drone.global_position_int_encode(
                time_boot_ms=boot_ms,
                lat=int(lat * 1e7),
                lon=int(lon * 1e7),
                alt=int((35.0 + alt_m) * 1000),  # Altitude AMSL (mm)
                relative_alt=int(alt_m * 1000),  # Altitude relative (mm)
                vx=vx, vy=vy, vz=vz,             # Vitesses (cm/s)
                hdg=4500,                        # Cap 45.00°
            ).pack(drone)
        )

        # Attitude (roulis, tangage, lacet en radians)
        packets.append(
            drone.attitude_encode(
                time_boot_ms=boot_ms,
                roll=0.02,
                pitch=-0.05 if vx > 0 else 0.0,
                yaw=0.785,
                rollspeed=0.0,
                pitchspeed=0.0,
                yawspeed=0.0,
            ).pack(drone)
        )

        # État batterie / système
        packets.append(
            drone.sys_status_encode(
                onboard_control_sensors_present=0,
                onboard_control_sensors_enabled=0,
                onboard_control_sensors_health=0,
                load=250,               # 25.0% CPU
                voltage_battery=15800,  # 15.8 V (LiPo 4S)
                current_battery=1250,   # 12.5 A
                battery_remaining=batt, # %
                drop_rate_comm=0,
                errors_comm=0,
                errors_count1=0, errors_count2=0, errors_count3=0, errors_count4=0,
            ).pack(drone)
        )

    # --- 5. ATTERRISSAGE ---
    packets.append(
        gcs.command_long_encode(
            target_system=1,
            target_component=1,
            command=mavutil.mavlink.MAV_CMD_NAV_LAND,
            confirmation=0,
            param1=0.0, param2=0.0, param3=0.0, param4=0.0,
            param5=48.857000, param6=2.352500, param7=0.0,
        ).pack(gcs)
    )
    packets.append(
        drone.command_ack_encode(
            command=mavutil.mavlink.MAV_CMD_NAV_LAND,
            result=mavutil.mavlink.MAV_RESULT_ACCEPTED,
        ).pack(drone)
    )

    # Position finale au sol
    boot_ms += 4000
    packets.append(
        drone.global_position_int_encode(
            time_boot_ms=boot_ms,
            lat=int(48.857000 * 1e7),
            lon=int(2.352500 * 1e7),
            alt=35_000,
            relative_alt=0,
            vx=0, vy=0, vz=0,
            hdg=4500,
        ).pack(drone)
    )

    # --- 6. DÉSARMEMENT ---
    packets.append(
        gcs.command_long_encode(
            target_system=1,
            target_component=1,
            command=mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            confirmation=0,
            param1=0.0,  # 0 = Désarmer
            param2=0.0, param3=0.0, param4=0.0, param5=0.0, param6=0.0, param7=0.0,
        ).pack(gcs)
    )
    packets.append(
        drone.command_ack_encode(
            command=mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            result=mavutil.mavlink.MAV_RESULT_ACCEPTED,
        ).pack(drone)
    )

    full_stream = b"".join(packets)
    print(f"Flow generated : {len(packets)} packets MAVLink, {len(full_stream)} bytes.")
    return full_stream

# Create mavlink flow

mav_bytes = generate_flight_flow()
print(f"Trame MAVLink ({len(mav_bytes)} o) : {mav_bytes.hex()}")

# Cut the bytes into 4-bit symbols
symbols = []
for b in mav_bytes:
    symbols.append((b >> 4) & 0x0F)
    symbols.append(b & 0x0F)

# HackRF parameters
fs = 2_000_000
bw = 125_000
sf = 7
n_chips = 2 ** sf                 # 128
sps = int(round(fs / bw))         # 16
samples_per_sym = n_chips * sps   # 2048
f_offset = 100_000                # +100 kHz offset

def make_chirp(sym_val: int) -> np.ndarray:
    k = np.arange(samples_per_sym, dtype=np.float64)
    chip_pos = (k / sps) % n_chips
    shifted = (chip_pos + sym_val) % n_chips
    inst_freq = (shifted / n_chips - 0.5) * bw + f_offset
    phase = 2.0 * np.pi * np.cumsum(inst_freq) / fs
    return np.exp(1j * phase)

# Préambule
preamble = np.concatenate([make_chirp(0) for _ in range(8)])
payload = np.concatenate([make_chirp(s % n_chips) for s in symbols])
guard = np.zeros(fs // 20, dtype=np.complex128)

iq_float = np.concatenate([guard, preamble, payload, guard])

# Noise
noise = 0.03 * (np.random.randn(len(iq_float)) + 1j * np.random.randn(len(iq_float))) / np.sqrt(2)
iq_norm = iq_float + noise
iq_norm = iq_norm / np.max(np.abs(iq_norm)) * 0.85

# convert to cs8 format (interleaved I/Q, 1 byte each)
iq_cs8 = np.empty(2 * len(iq_norm), dtype=np.int8)
iq_cs8[0::2] = np.clip(np.round(np.real(iq_norm) * 127.0), -128, 127).astype(np.int8)
iq_cs8[1::2] = np.clip(np.round(np.imag(iq_norm) * 127.0), -128, 127).astype(np.int8)

out_file = "mavlink_lora_hackrf_2msps.cs8"
iq_cs8.tofile(out_file)
print(f"Fichier {out_file} généré : {len(iq_norm)} échantillons IQ ({len(iq_cs8)} octets)")


