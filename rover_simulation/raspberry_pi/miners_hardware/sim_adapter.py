"""
M.I.N.E.R.S. Simulation Hardware Adapter (Client to Isaac Lab + Newton)
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236
"""

import socket
import time
from typing import Dict, Any, Optional, List
import json

from raspberry_pi.miners_hardware.base_adapter import BaseHardwareAdapter

class SimHardwareAdapter(BaseHardwareAdapter):
    """
    Connects Raspberry Pi software to Isaac Lab simulation via UDP.
    Receives TelemetryPacket and sends MotorCommandPacket.
    """
    def __init__(
        self,
        sim_ip: str = "127.0.0.1",
        telemetry_port: int = 9870,
        command_port: int = 9871,
        timeout_s: float = 0.5,
    ):
        self.sim_ip = sim_ip
        self.telemetry_port = telemetry_port
        self.command_port = command_port
        self.timeout_s = timeout_s

        self.rx_socket: Optional[socket.socket] = None
        self.tx_socket: Optional[socket.socket] = None
        self.command_sequence = 0
        self.last_telemetry_time = 0.0
        self.latest_telemetry: Dict[str, Any] = {}

    def initialize(self) -> bool:
        try:
            # Telemetry RX socket
            self.rx_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.rx_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.rx_socket.bind(("0.0.0.0", self.telemetry_port))
            self.rx_socket.setblocking(False)

            # Command TX socket
            self.tx_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            return True
        except Exception as e:
            print(f"[SimHardwareAdapter] Error initializing sockets: {e}")
            return False

    def read_sensors(self) -> Dict[str, Any]:
        """Drains socket buffer and returns most recent telemetry packet."""
        if self.rx_socket is None:
            return {}

        now = time.time()
        last_pkt_data = None
        while True:
            try:
                data, _ = self.rx_socket.recvfrom(65535)
                last_pkt_data = data
            except BlockingIOError:
                break
            except Exception:
                break

        if last_pkt_data is not None:
            try:
                parsed = json.loads(last_pkt_data.decode("utf-8"))
                self.latest_telemetry = parsed
                self.last_telemetry_time = now
            except Exception as e:
                pass

        return self.latest_telemetry

    def send_motor_command(
        self,
        linear_v: float,
        angular_w: float,
        e_stop: bool = False,
        individual_wheels: Optional[List[float]] = None,
        steer_angles: Optional[List[float]] = None,
    ) -> bool:
        if self.tx_socket is None:
            return False

        self.command_sequence += 1
        mode = "individual" if individual_wheels is not None else "skid"
        wheels = individual_wheels if individual_wheels is not None else [0.0]*6
        steer = steer_angles if steer_angles is not None else [0.0]*4

        pkt = {
            "sequence": self.command_sequence,
            "timestamp": time.time(),
            "mode": mode,
            "linear_v": float(linear_v),
            "angular_w": float(angular_w),
            "individual_wheels": [float(w) for w in wheels],
            "steer_angles": [float(s) for s in steer],
            "e_stop": bool(e_stop),
        }

        try:
            data = json.dumps(pkt).encode("utf-8")
            self.tx_socket.sendto(data, (self.sim_ip, self.command_port))
            return True
        except Exception as e:
            return False

    def is_connected(self) -> bool:
        return self.last_telemetry_time > 0.0 and (time.time() - self.last_telemetry_time) < self.timeout_s

    def shutdown(self) -> None:
        self.send_motor_command(0.0, 0.0, e_stop=True)
        try:
            if self.rx_socket:
                self.rx_socket.close()
            if self.tx_socket:
                self.tx_socket.close()
        except Exception:
            pass
