"""TCP framing and lockstep transport for RocketPy HIL.

The producer thread queues one simulator payload into ``OneSlotMailbox``. The
TCP thread takes that payload, sends it as ``MSG_TYPE_SIM_INPUT``, waits for one
``MSG_TYPE_FC_COMMAND`` response, and then updates the command handlers before
taking another payload. This one-packet exchange prevents RocketPy/preflight
code from running ahead of the flight controller.

Recoverable socket errors are handled by closing the socket and reconnecting.
Protocol/data errors are printed separately because they indicate a simulator/FC
contract mismatch rather than a normal reset or reconnect.
"""

from __future__ import annotations

import os
import socket
import struct
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

ESP_IP = os.getenv("HIL_FC_HOST", "192.168.4.1")
PORT = int(os.getenv("HIL_FC_PORT", "5000"))

MAGIC = 0xA5A55A5A
HEADER_FMT = "!IHH"
HEADER_SIZE = struct.calcsize(HEADER_FMT)

# Payload format:
# sequence_number, hil_sim_time_s, host_unix_time_s,
# ax_m_s2, ay_m_s2, az_m_s2, gx_rad_s, gy_rad_s, gz_rad_s,
# attitude quaternion w/x/y/z,
# pressure_pa, temperature_k,
# latitude_deg, longitude_deg, altitude_m
PAYLOAD_FMT = "<IfI" + "f" * 15
PAYLOAD_SIZE = struct.calcsize(PAYLOAD_FMT)
# Must match sim_packet_t in components/control/src/tasks/hil/HilSimulationTask.cpp.
assert PAYLOAD_SIZE == 72, PAYLOAD_SIZE

# Extended command format (mirrors fc_command_packet_t in Command.hpp):
# command_sim_time_s, open_main, open_drogue, airbrakes_deployment, fsm_state,
# est_filtered_pressure_pa, est_altitude_m, est_vertical_velocity_mps, est_timestamp_ms,
# then the airbrake controller cycle (AirbrakesTelemetry):
# ab_cycle, ab_timestamp_ms, ab_velocity_timestamp_ms, ab_flags,
# ab_altitude_m, ab_vertical_velocity_mps, ab_deployment, ab_predicted_apogee_m,
# ab_compute_us,
# ab_target_apogee_m, ab_opening_altitude_m, ab_dry_mass_kg, ab_reference_area_m2,
# ab_launch_site_altitude_m, ab_prediction_dt_s, ab_prediction_max_steps
COMMAND_FMT = "<fBBfBfffI" + "IIIB4fI" + "6fI"
COMMAND_SIZE = struct.calcsize(COMMAND_FMT)

# These values intentionally mirror RocketState in IStateMachine.hpp / RocketFSM.
# Do not keep a separate HIL-specific FSM enum.
FSM_STATE_INACTIVE = 0
FSM_STATE_CALIBRATING = 1
FSM_STATE_GROUND_SERVICES = 2
FSM_STATE_READY_FOR_LAUNCH = 3
FSM_STATE_LAUNCH = 4
FSM_STATE_ACCELERATED_FLIGHT = 5
FSM_STATE_BALLISTIC_FLIGHT = 6
FSM_STATE_APOGEE = 7
FSM_STATE_STABILIZATION = 8
FSM_STATE_DECELERATION = 9
FSM_STATE_LANDING = 10
FSM_STATE_RECOVERED = 11

FSM_STATE_NAMES = {
    FSM_STATE_INACTIVE: "INACTIVE",
    FSM_STATE_CALIBRATING: "CALIBRATING",
    FSM_STATE_GROUND_SERVICES: "GROUND_SERVICES",
    FSM_STATE_READY_FOR_LAUNCH: "READY_FOR_LAUNCH",
    FSM_STATE_LAUNCH: "LAUNCH",
    FSM_STATE_ACCELERATED_FLIGHT: "ACCELERATED_FLIGHT",
    FSM_STATE_BALLISTIC_FLIGHT: "BALLISTIC_FLIGHT",
    FSM_STATE_APOGEE: "APOGEE",
    FSM_STATE_STABILIZATION: "STABILIZATION",
    FSM_STATE_DECELERATION: "DECELERATION",
    FSM_STATE_LANDING: "LANDING",
    FSM_STATE_RECOVERED: "RECOVERED",
}

MSG_TYPE_SIM_INPUT = 1
MSG_TYPE_FC_COMMAND = 2
MSG_TYPE_SIM_RESET = 3
MSG_TYPE_SIM_RECOVERED_ACK = 4

# Control messages used only inside the Python process.
# They are not sent as payloads.
RESET_SIMULATION = "RESET_SIMULATION"
STOP_COMMUNICATION = "STOP_COMMUNICATION"


class PeerClosedConnection(ConnectionError):
    """
    Raised only when the peer closes the TCP connection cleanly.

    This is expected when the flight controller performs an FSM transition
    and calls shutdown() + close() on its socket.
    """

    pass


TRANSPORT_ERRORS = (
    PeerClosedConnection,
    BrokenPipeError,
    ConnectionResetError,
    ConnectionAbortedError,
    ConnectionRefusedError,
    socket.timeout,
    OSError,
)


def _transport_error_message(error: BaseException, phase: str) -> str:
    """Return a short reconnect-oriented description for socket failures."""
    if isinstance(error, PeerClosedConnection):
        return f"FC closed TCP connection: {error}"
    if isinstance(error, ConnectionRefusedError):
        return f"FC TCP server not ready at {ESP_IP}:{PORT}: {error}"
    if isinstance(error, socket.timeout):
        return f"FC TCP {phase} timed out for {ESP_IP}:{PORT}: {error}"
    return f"{type(error).__name__}: {error}"


# ---------------------------------------------------------
# Encode message
# ---------------------------------------------------------
def encode_msg(msg_type: int, payload: bytes) -> bytes:
    header = struct.pack(HEADER_FMT, MAGIC, len(payload), msg_type)
    return header + payload


# ---------------------------------------------------------
# Build simulator payload
# ---------------------------------------------------------
def build_sim_input_payload(
    sequence_number,
    hil_sim_time_s,
    ax_m_s2,
    ay_m_s2,
    az_m_s2,
    gx_rad_s,
    gy_rad_s,
    gz_rad_s,
    quaternion_w,
    quaternion_x,
    quaternion_y,
    quaternion_z,
    pressure_pa,
    temperature_k,
    latitude_deg,
    longitude_deg,
    altitude_m,
):
    host_unix_time_s = int(time.time())

    return struct.pack(
        PAYLOAD_FMT,
        sequence_number,
        float(hil_sim_time_s),
        host_unix_time_s,
        float(ax_m_s2),
        float(ay_m_s2),
        float(az_m_s2),
        float(gx_rad_s),
        float(gy_rad_s),
        float(gz_rad_s),
        float(quaternion_w),
        float(quaternion_x),
        float(quaternion_y),
        float(quaternion_z),
        float(pressure_pa),
        float(temperature_k),
        float(latitude_deg),
        float(longitude_deg),
        float(altitude_m),
    )


def decode_sim_input_payload(payload):
    (
        sequence_number,
        hil_sim_time_s,
        host_unix_time_s,
        ax_m_s2,
        ay_m_s2,
        az_m_s2,
        gx_rad_s,
        gy_rad_s,
        gz_rad_s,
        quaternion_w,
        quaternion_x,
        quaternion_y,
        quaternion_z,
        pressure_pa,
        temperature_k,
        latitude_deg,
        longitude_deg,
        altitude_m,
    ) = struct.unpack(
        PAYLOAD_FMT,
        payload,
    )
    return (
        sequence_number,
        hil_sim_time_s,
        host_unix_time_s,
        ax_m_s2,
        ay_m_s2,
        az_m_s2,
        gx_rad_s,
        gy_rad_s,
        gz_rad_s,
        quaternion_w,
        quaternion_x,
        quaternion_y,
        quaternion_z,
        pressure_pa,
        temperature_k,
        latitude_deg,
        longitude_deg,
        altitude_m,
    )


# ---------------------------------------------------------
# Decode commands
# ---------------------------------------------------------
def decode_fc_command(payload):
    if len(payload) != COMMAND_SIZE:
        raise RuntimeError(f"Payload size mismatch: {len(payload)} != {COMMAND_SIZE}")

    values = struct.unpack(COMMAND_FMT, payload)
    (
        command_sim_time_s, open_main, open_drogue, airbrakes_deployment, fsm_state,
        est_filtered_pressure_pa, est_altitude_m, est_vertical_velocity_mps, est_timestamp_ms,
    ) = values[:9]
    (
        ab_cycle, ab_timestamp_ms, ab_velocity_timestamp_ms, ab_flags,
        ab_altitude_m, ab_vertical_velocity_mps, ab_deployment, ab_predicted_apogee_m,
        ab_compute_us,
        ab_target_apogee_m, ab_opening_altitude_m, ab_dry_mass_kg, ab_reference_area_m2,
        ab_launch_site_altitude_m, ab_prediction_dt_s, ab_prediction_max_steps,
    ) = values[9:]
    airbrakes_telemetry = AirbrakesTelemetry(
        cycle=int(ab_cycle),
        timestamp_ms=int(ab_timestamp_ms),
        velocity_timestamp_ms=int(ab_velocity_timestamp_ms),
        armed=bool(ab_flags & 0x01),
        velocity_fresh=bool(ab_flags & 0x02),
        altitude_m=ab_altitude_m,
        vertical_velocity_mps=ab_vertical_velocity_mps,
        deployment=ab_deployment,
        predicted_apogee_m=ab_predicted_apogee_m,
        compute_us=int(ab_compute_us),
        target_apogee_m=ab_target_apogee_m,
        opening_altitude_m=ab_opening_altitude_m,
        dry_mass_kg=ab_dry_mass_kg,
        reference_area_m2=ab_reference_area_m2,
        launch_site_altitude_m=ab_launch_site_altitude_m,
        prediction_dt_s=ab_prediction_dt_s,
        prediction_max_steps=int(ab_prediction_max_steps),
    )
    return (
        command_sim_time_s,
        bool(open_main),
        bool(open_drogue),
        airbrakes_deployment,
        int(fsm_state),
        FcEstimate(
            filtered_pressure_pa=est_filtered_pressure_pa,
            altitude_m=est_altitude_m,
            vertical_velocity_mps=est_vertical_velocity_mps,
            timestamp_ms=int(est_timestamp_ms),
        ),
        airbrakes_telemetry,
    )


def fsm_state_name(state):
    return FSM_STATE_NAMES.get(int(state), f"INVALID_ROCKET_STATE({state})")


# ---------------------------------------------------------
# Receive exactly N bytes
# ---------------------------------------------------------
def recv_all(sock, n):
    data = b""

    while len(data) < n:
        chunk = sock.recv(n - len(data))

        if not chunk:
            raise PeerClosedConnection("peer closed connection")

        data += chunk

    return data


# ---------------------------------------------------------
# Receive one protocol message
# ---------------------------------------------------------
def recv_msg(sock):
    header = recv_all(sock, HEADER_SIZE)

    magic, length, msg_type = struct.unpack(HEADER_FMT, header)

    if magic != MAGIC:
        raise ValueError("Invalid magic")

    payload = recv_all(sock, length) if length else b""

    return msg_type, payload


@dataclass(frozen=True)
class FcEstimate:
    """Altitude-estimator outputs the FC reported with one command (timestamp 0 = none yet)."""

    filtered_pressure_pa: float
    altitude_m: float
    vertical_velocity_mps: float
    timestamp_ms: int


@dataclass(frozen=True)
class AirbrakesTelemetry:
    """Airbrake controller cycle reported with one command (cycle 0 = law not run yet).

    Mirrors AirbrakesTelemetry in AirbrakesData.hpp. Altitudes are m AGL.
    """

    cycle: int
    timestamp_ms: int
    velocity_timestamp_ms: int
    armed: bool
    velocity_fresh: bool
    altitude_m: float
    vertical_velocity_mps: float
    deployment: float
    predicted_apogee_m: float
    compute_us: int
    target_apogee_m: float
    opening_altitude_m: float
    dry_mass_kg: float
    reference_area_m2: float
    launch_site_altitude_m: float
    prediction_dt_s: float
    prediction_max_steps: int


@dataclass
class CommandHandlers:
    on_open_main: Optional[Callable[[float], None]] = None
    on_open_drogue: Optional[Callable[[float], None]] = None
    on_set_air_brakes: Optional[Callable[[float, float], None]] = None
    on_fsm_state: Optional[Callable[[float, int], None]] = None
    on_fc_estimate: Optional[Callable[[FcEstimate], None]] = None
    on_airbrakes_telemetry: Optional[Callable[[AirbrakesTelemetry], None]] = None


class OneSlotMailbox:
    """
    Single-slot mailbox storing exactly one value.

    Producer: put(value) -> blocks if slot is full.
    Consumer: take()    -> blocks if slot is empty.

    This is intentionally one-slot for HIL lockstep. The TCP thread sends one
    simulator sample and waits for the FC command before taking the next value.
    """

    def __init__(self):
        self._cv = threading.Condition()
        self._full = False
        self._value = None

    def put(self, value):
        """Blocking put."""
        with self._cv:
            while self._full:
                self._cv.wait()

            self._value = value
            self._full = True

            self._cv.notify_all()

    def take(self):
        """Blocking take."""
        with self._cv:
            while not self._full:
                self._cv.wait()

            value = self._value
            self._value = None
            self._full = False

            self._cv.notify_all()

            return value

    def clear(self):
        """Drop the queued value, if any, and unblock a producer waiting to retry."""
        with self._cv:
            self._value = None
            self._full = False
            self._cv.notify_all()


# ---------------------------------------------------------
# Main loop
# ---------------------------------------------------------
def tcp_client(
    esp_connected: threading.Semaphore,
    mailbox: OneSlotMailbox,
    handlers: CommandHandlers,
    esp_reconnected: Optional[threading.Semaphore] = None,
):
    announced_first_connection = False
    stop_requested = False

    # Message flow during a normal run:
    #   startup reset -> reconnect -> calibration samples -> flight samples -> local stop
    #
    # RESET_SIMULATION sends MSG_TYPE_SIM_RESET to the FC, but keeps this Python
    # communication thread alive so it can reconnect and continue with calibration.
    #
    # STOP_COMMUNICATION is local-only: it does not send anything to the FC. It
    # simply closes the current socket and exits the thread cleanly.

    while not stop_requested:
        sock = None
        socket_phase = "connect"

        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(15.0)
            sock.connect((ESP_IP, PORT))

            if not announced_first_connection:
                esp_connected.release()
                announced_first_connection = True
                print("[READY] ESP connection semaphore released")
            else:
                if esp_reconnected is not None:
                    esp_reconnected.release()
                print("[READY] ESP reconnected")

            while not stop_requested:
                # ===== GET PAYLOAD / CONTROL MESSAGE =====
                payload = mailbox.take()

                if payload == RESET_SIMULATION:
                    frame = encode_msg(MSG_TYPE_SIM_RESET, b"")
                    sock.sendall(frame)
                    print(
                        "[RESET] Board is rebooting. Reconnect this computer to "
                        "the Aurora SoftAP if it does not reconnect automatically."
                    )

                    # Do not stop the TCP client. The FC may close/recreate its
                    # HIL task while resetting the FSM. Close our current socket
                    # and let the outer loop reconnect.
                    break

                if payload == STOP_COMMUNICATION:
                    print("[TCP] stop requested, closing socket without FC reset")
                    stop_requested = True
                    break

                # ===== ENCODE + SEND SIMULATION INPUT =====
                frame = encode_msg(MSG_TYPE_SIM_INPUT, payload)
                socket_phase = "send"
                sock.sendall(frame)

                # ===== RECEIVE FC COMMAND =====
                socket_phase = "receive"
                msg_type, rx_payload = recv_msg(sock)
                socket_phase = "idle"

                # ===== VALIDATE =====
                if msg_type != MSG_TYPE_FC_COMMAND:
                    raise RuntimeError(f"Invalid message type: {msg_type}")

                if len(rx_payload) != COMMAND_SIZE:
                    raise RuntimeError(
                        f"Payload size mismatch: {len(rx_payload)} != {COMMAND_SIZE}"
                    )

                # ===== DECODE =====
                (
                    command_sim_time_s,
                    open_main,
                    open_drogue,
                    airbrakes_deployment,
                    fsm_state,
                    fc_estimate,
                    airbrakes_telemetry,
                ) = decode_fc_command(rx_payload)

                # ===== HANDLE =====
                if open_main and handlers.on_open_main:
                    handlers.on_open_main(command_sim_time_s)

                if open_drogue and handlers.on_open_drogue:
                    handlers.on_open_drogue(command_sim_time_s)

                if handlers.on_set_air_brakes:
                    handlers.on_set_air_brakes(command_sim_time_s, airbrakes_deployment)

                # Before on_fsm_state: that call releases the producer waiting on
                # this response, so the estimate is recorded first.
                if handlers.on_fc_estimate:
                    handlers.on_fc_estimate(fc_estimate)

                if handlers.on_airbrakes_telemetry:
                    handlers.on_airbrakes_telemetry(airbrakes_telemetry)

                if handlers.on_fsm_state:
                    handlers.on_fsm_state(command_sim_time_s, fsm_state)

                # The FC holds its post-recovery reboot until this ACK arrives
                if fsm_state == FSM_STATE_RECOVERED:
                    socket_phase = "send"
                    sock.sendall(encode_msg(MSG_TYPE_SIM_RECOVERED_ACK, b""))
                    socket_phase = "idle"

        # Protocol/data errors:
        # These should not be hidden as normal reconnects.
        except (ValueError, RuntimeError, struct.error) as e:
            message = f"{type(e).__name__}: {e}"
            print(f"[PROTOCOL ERROR] {message}")

        # Recoverable transport errors. Startup reset and FC task restarts can
        # close the socket; reconnect and let the producer resend/tolerate the
        # missed response through its normal timeout path.
        except TRANSPORT_ERRORS as e:
            if not stop_requested:
                message = _transport_error_message(e, socket_phase)
                print(f"[TCP] {message}; reconnecting")

        # Actual programming bugs:
        # Do not hide them, otherwise debugging becomes impossible.
        except Exception as e:
            print(f"[BUG] Unexpected error: {type(e).__name__}: {e}")
            raise

        finally:
            if sock is not None:
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass

                try:
                    sock.close()
                except OSError:
                    pass

            if not stop_requested:
                time.sleep(1.0)

    print("[TCP] communication thread stopped")


def tcp_client_thread_start(
    esp_connected,
    mailbox,
    handlers,
    esp_reconnected=None,
):
    th = threading.Thread(
        target=tcp_client,
        args=(esp_connected, mailbox, handlers, esp_reconnected),
        daemon=True,
    )
    th.start()
    return th
