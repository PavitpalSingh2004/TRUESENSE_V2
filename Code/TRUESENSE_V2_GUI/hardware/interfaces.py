import threading
import queue
import socket
import time
import os
from datetime import datetime
import numpy as np

try:
    import ftd2xx as ftdi
except ImportError:
    ftdi = None


class DataStreamer:
    """Base class for hardware interfaces."""
    def __init__(self, pixels=288):
        self.pixels = pixels
        self.data_queue = queue.Queue(maxsize=10)
        self.msg_queue = queue.Queue(maxsize=100)  # Queue for ESP console/status messages
        self.is_streaming = False
        self.thread = None

        # ─── Live Telemetry Metrics ───
        self.reset_telemetry()

        # ─── Data Logging State ───
        self.is_logging = False
        self.log_buffer = []      
        self.log_frame_counter = 0

    def reset_telemetry(self):
        self.incoming_bytes_count = 0
        self.incoming_frames_count = 0
        self.current_mbps = 0.0
        self.current_hardware_fps = 0.0
        self.last_metrics_time = time.time()

    def start_stream(self):
        self.is_streaming = True
        self.reset_telemetry()
        self.thread = threading.Thread(target=self._receive_loop, daemon=True)
        self.thread.start()

    def stop_stream(self):
        self.is_streaming = False
        if self.thread is not None and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        self.reset_telemetry()

    def update_telemetry(self, new_bytes):
        self.incoming_bytes_count += new_bytes
        now = time.time()
        elapsed = now - self.last_metrics_time
        if elapsed >= 1.0:
            self.current_mbps = (self.incoming_bytes_count * 8) / (elapsed * 1_000_000.0)
            self.current_hardware_fps = self.incoming_frames_count / elapsed
            self.incoming_bytes_count = 0
            self.incoming_frames_count = 0
            self.last_metrics_time = now

    def _log_msg(self, msg_str):
        """Helper to append timestamped text to the GUI console queue."""
        ts = datetime.now().strftime("%H:%M:%S")
        try:
            self.msg_queue.put_nowait(f"[{ts}] {msg_str}")
        except queue.Full:
            pass

    def start_logging(self):
        self.log_buffer.clear()
        self.log_frame_counter = 0
        self.is_logging = True
        self._log_msg("Logging started.")

    def stop_logging(self, metadata=None, wavelengths=None):
        self.is_logging = False
        if not self.log_buffer:
            return None

        os.makedirs("logs", exist_ok=True)
        timestamp_file = datetime.now().strftime("%Y%m%d_%H%M%S")
        filepath = os.path.join("logs", f"spectrum_{timestamp_file}.csv")

        try:
            with open(filepath, "w", encoding="utf-8") as f:
                f.write("# ==========================================\n")
                f.write("# Spectrometer/Reflectometer Data Log\n")
                f.write(f"# File Created: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
                if metadata:
                    for key, val in metadata.items():
                        f.write(f"# {key}: {val}\n")
                f.write("# ==========================================\n")

                if wavelengths is not None and len(wavelengths) == self.pixels:
                    pixel_headers = [f"{wl:.2f}nm" for wl in wavelengths]
                else:
                    pixel_headers = [f"Pixel_{i}" for i in range(self.pixels)]

                header_line = "Timestamp,Frame_ID," + ",".join(pixel_headers) + "\n"
                f.write(header_line)

                for ts, frame_id, samples in self.log_buffer:
                    samples_str = ",".join(map(str, samples.astype(int)))
                    f.write(f"{ts},{frame_id},{samples_str}\n")

            self._log_msg(f"Saved {len(self.log_buffer)} frames to CSV")
            self.log_buffer.clear()
            return filepath
        except Exception as e:
            self._log_msg(f"Logger Error: {e}")
            return None

    def _record_frame(self, samples):
        self.incoming_frames_count += 1
        if self.is_logging:
            self.log_frame_counter += 1
            ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")
            self.log_buffer.append((ts, self.log_frame_counter, samples.copy()))

    def _receive_loop(self):
        raise NotImplementedError("Subclasses must implement the receive loop.")

    def send_command(self, cmd_string):
        raise NotImplementedError("Subclasses must implement command sending.")


class UDPStreamer(DataStreamer):
    def __init__(self, ip="192.168.4.1", port=3333, pixels=288):
        super().__init__(pixels)
        self.ip = ip
        self.port = port
        self.frame_bytes = 4 + (self.pixels * 2) + 2
        self.sock = None

        self.heartbeat_active = True
        self.heartbeat_thread = threading.Thread(target=self._heartbeat_loop, daemon=True)
        self.heartbeat_thread.start()

    def _heartbeat_loop(self):
        while self.heartbeat_active:
            if not self.is_streaming and self.sock:
                try:
                    self.sock.sendto(b"PING", (self.ip, self.port))
                except Exception:
                    pass
            time.sleep(1.5)

    def start_stream(self):
        if self.sock is None:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
            self.sock.bind(("", self.port))
            self.sock.settimeout(1.0)
        super().start_stream()

    def stop_stream(self):
        self.heartbeat_active = False  # Add this line to terminate heartbeat thread[cite: 8]
        super().stop_stream()
        if self.sock:
            try: 
                self.sock.close()
            except Exception: 
                pass
            self.sock = None

    def send_command(self, cmd_string):
        temp_sock = None
        target_sock = self.sock
        
        if target_sock is None:
            try:
                temp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                target_sock = temp_sock
            except Exception as e:
                print(f"[UDP Socket Error]: {e}")
                return

        try:
            full_cmd = (cmd_string.strip() + "\n").encode('utf-8')
            target_sock.sendto(full_cmd, (self.ip, self.port))
            self._log_msg(f"TX (UDP) -> {cmd_string.strip()}")

            if temp_sock:
                temp_sock.settimeout(0.3)
                try:
                    resp, _ = temp_sock.recvfrom(1024)
                    resp_str = resp.decode('utf-8', errors='ignore').strip()
                    if resp_str:
                        self._log_msg(f"RX (UDP) -> {resp_str}")
                except socket.timeout:
                    pass
        except Exception as e:
            print(f"[UDP TX Error]: {e}")
        finally:
            if temp_sock:
                temp_sock.close()

    def _receive_loop(self):
        while self.is_streaming:
            if not self.sock:
                break
            try:
                data, addr = self.sock.recvfrom(2048)
            except socket.timeout:
                continue

            if len(data) != self.frame_bytes:
                try:
                    text = data.decode('utf-8', errors='ignore').strip()
                    if text:
                        for line in text.splitlines():
                            if line.strip():
                                self._log_msg(f"RX (UDP) -> {line.strip()}")
                except Exception:
                    pass
                continue

            self.update_telemetry(len(data))

            if data[0] != 0xAA or data[1] != 0x55 or data[-2] != 0xFF or data[-1] != 0xFF:
                continue

                        # Interpret big-endian 16-bit signed int 2's complement (-32768 to 32767)
            alpha = np.frombuffer(data[4:4 + self.pixels * 2], dtype='>i2').astype(np.float32)

            # Add 32768 to shift scale to 0 to 65535
            samples = 2*alpha + 32768.0
            self._record_frame(samples)

            if self.data_queue.full():
                try: 
                    self.data_queue.get_nowait()
                except queue.Empty: 
                    pass
            try: 
                self.data_queue.put_nowait(samples)
            except queue.Full: 
                pass


class FTDIStreamer(DataStreamer):
    def __init__(self, pixels=288, baud=115200):
        super().__init__(pixels)
        self.baud = baud
        self.devA = None
        self.devB = None
        self.payload_len = 2 + (self.pixels * 2) + 2

    def start_stream(self):
        if ftdi is None:
            self._log_msg("[FTDI Error] ftd2xx library not installed.")
            return

        try:


            # Dynamic serial detection fallback
            devices = ftdi.listDevices()
            if not devices or len(devices) < 2:
                self._log_msg("[FTDI Error] Less than 2 FTDI channels detected.")
                return

            self.devA = ftdi.open(1)
           



            # Channel A (UART for Commands & Text Status Messages)
            #self.devA = ftdi.openEx(b'FTBME05UA', ftdi.defines.OPEN_BY_SERIAL_NUMBER)
            ##self.devA = ftdi.open(0)
            self.devA.resetDevice()
            self.devA.setBitMode(0x00, 0x00)
            time.sleep(0.01)
            self.devA.setBaudRate(self.baud)
            self.devA.setDataCharacteristics(8, 0, 0)
            self.devA.setFlowControl(ftdi.defines.FLOW_NONE, 0, 0)
            self.devA.setDtr()
            self.devA.setRts()
            
            self.devA.purge(ftdi.defines.PURGE_RX | ftdi.defines.PURGE_TX)

            self.devA.write("aeszxdfcgvhbjknhuytrzxdfcghvh")

            self.devB = ftdi.open(0)

            # Channel B (Synchronous FIFO for Spectrum Data Frames)
            #self.devB = ftdi.openEx(b'FTBME05UB', ftdi.defines.OPEN_BY_SERIAL_NUMBER)
            #self.devB = ftdi.open(1)
            self.devB.resetDevice()
            
            time.sleep(0.01)
            #self.devB.setBitMode(0x00, 0x01)  # Single Channel Synchronous 245 FIFO
            time.sleep(0.01)
            self.devB.setUSBParameters(65536, 65536)
            self.devB.setTimeouts(1000, 1000)
            #self.devB.purge(ftdi.defines.PURGE_RX | ftdi.defines.PURGE_TX)
            
            self._log_msg("FTDI Channels A & B Connected.")

            
            self.devA.write("aeszxdfcgvhbjknhuytrzxdfcghvh")
        except Exception as e:
            self._log_msg(f"FTDI Init Error: {e}")
            self.stop_stream()
            return

        super().start_stream()

    def stop_stream(self):
        super().stop_stream()
        if self.devA:
            try: 
                self.devA.close()
            except Exception: 
                pass
            self.devA = None

        if self.devB:
            try: 
                self.devB.close()
            except Exception: 
                pass
            self.devB = None

    def _check_uart_channel_a(self):
        """Polls FTDI Channel A (UART) for incoming status/error response strings from ESP32."""
        if self.devA:
            try:
                n = self.devA.getQueueStatus()
                if n > 0:
                    raw_data = self.devA.read(n)
                    text = raw_data.decode('utf-8', errors='ignore')
                    if text:
                        for line in text.splitlines():
                            if line.strip():
                                self._log_msg(f"RX (UART) -> {line.strip()}")
            except Exception as e:
                print(f"[UART RX Error]: {e}")

    def send_command(self, cmd_string):
        if self.devA:
            try:
                full_cmd = (cmd_string.strip() + "\n").encode('utf-8')
                written = self.devA.write(full_cmd)
                self._log_msg(f"TX (UART) -> {cmd_string.strip()}")

                # Wait briefly and check Channel A for response pulses (e.g. after SINGLE command)
                time.sleep(0.05)
                self._check_uart_channel_a()
            except Exception as e:
                print(f"[FTDI TX Error]: {e}")

    def _receive_loop(self):
        raw_buffer = bytearray()

        while self.is_streaming:
            # Poll Channel A for incoming text messages from ESP32
            self._check_uart_channel_a()

            if not self.devB:
                break

            try:
                n = self.devB.getQueueStatus()
                if n > 0:
                    data = self.devB.read(min(n, 4096))
                    raw_buffer.extend(data)
                    self.update_telemetry(len(data))
            except Exception as e:
                print(f"[FTDI Read Error]: {e}")
                break

            # Frame Parsing Loop
            while len(raw_buffer) >= self.payload_len:
                idx = raw_buffer.find(b'\xAA\x55')
                if idx == -1:
                    raw_buffer = raw_buffer[-1:]
                    break

                if idx == 0:
                    if raw_buffer[self.payload_len - 2 : self.payload_len] == b'\xFF\xFF':
                        frame_data = raw_buffer[:self.payload_len]

                        # Interpret big-endian 16-bit signed int 2's complement (-32768 to 32767)
                        alpha = np.frombuffer(frame_data[2:2 + self.pixels * 2], dtype='>i2').astype(np.float32)

                        # Add 32768 to shift scale to 0 to 65535
                        samples = 2*alpha + 32768.0
                        
                        self._record_frame(samples)

                        if self.data_queue.full():
                            try: 
                                self.data_queue.get_nowait()
                            except queue.Empty: 
                                pass
                        try: 
                            self.data_queue.put_nowait(samples)
                        except queue.Full: 
                            pass

                        raw_buffer = raw_buffer[self.payload_len:]
                    else:
                        raw_buffer = raw_buffer[1:]
                else:
                    raw_buffer = raw_buffer[idx:]

            time.sleep(0.0005)



            # hardware/interfaces.py

class ESP32Interface:
    def __init__(self, serial_port):
        self.ser = serial_port

    def send_config_parameter(self, command_str: str, expected_ack: str, timeout_sec: float = 0.5) -> bool:
        self.ser.reset_input_buffer()
        self.ser.write(f"{command_str}\n".encode('utf-8'))
        
        start_time = time.time()
        while time.time() - start_time < timeout_sec:
            line = self.ser.readline().decode('utf-8', errors='ignore').strip()
            if expected_ack in line:
                time.sleep(0.03)
                return True
            time.sleep(0.005)
        return False

    def apply_full_configuration(self, delay: int, interval: int) -> bool:
        """Public method to send only delay (steps) and interval (us) commands."""
        sequence = [
            (f"DELAY={delay}", "DELAY_UPDATED"),
            (f"INTERVAL={interval}", "INTERVAL_UPDATED"),
        ]
        for cmd, ack in sequence:
            if not self.send_config_parameter(cmd, ack):
                return False
        return True