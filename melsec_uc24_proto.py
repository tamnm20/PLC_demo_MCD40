import threading
import time
import serial


class MELSEC_Respond:
    def __init__(self, address="", reg="", bit=0, type="", station=0, plc_no=0, data=None, bcc=0):
        self.address = address
        self.reg = reg
        self.bit = bit
        self.type = type
        self.station = station
        self.plc_no = plc_no
        self.data = data if data is not None else []
        self.bcc = bcc
        self._lock = threading.Lock()

    def __repr__(self):
        return (
            f"MELSEC_Respond(type={self.type!r}, station={self.station}, "
            f"plc_no={self.plc_no}, reg={self.address}{self.reg}, data={self.data})"
        )


class ComPortConfig:
    def __init__(
        self,
        port="COM5",
        baudrate="38400",
        data_bits="8",
        parity="None",
        stop_bits="1"
    ):
        self.port = port
        self.baudrate = baudrate
        self.data_bits = data_bits
        self.parity = parity
        self.stop_bits = stop_bits


class MELSECProtocol:
    """Tầng giao thức MELSEC-UC24(1) truyền thông qua Serial."""

    def __init__(self):
        self.serial = None
        self._lock = threading.Lock()

    # =========================
    # KẾT NỐI VẬT LÝ (SERIAL)
    # =========================
    def connect(self, config: ComPortConfig) -> bool:
        try:
            parity_map = {
                "None": serial.PARITY_NONE,
                "Even": serial.PARITY_EVEN,
                "Odd": serial.PARITY_ODD
            }
            self.serial = serial.Serial(
                port=config.port,
                baudrate=int(config.baudrate),
                bytesize=int(config.data_bits),
                parity=parity_map[config.parity],
                stopbits=float(config.stop_bits),
                timeout=1
            )
            print(f"[OK] Connected to {config.port} ({config.baudrate} bps)")
            return True
        except serial.SerialException as e:
            self.serial = None
            print(f"[LỖI] Connect failed: {e}")
            return False

    def disconnect(self) -> bool:
        if self.serial is not None and self.serial.is_open:
            port_name = self.serial.port
            self.serial.close()
            print(f"[OK] Disconnected from {port_name}")
            return True
        return False

    # =========================
    # LỆNH ĐỌC / GHI KHUNG TRUYỀN
    # =========================
    def read_words(self, address: str, count: int):
        formatted_addr = self._address_format(address)
        formatted_count = self._format_count(count)
        body = "00" + "00" + "QR" + "0" + formatted_addr + formatted_count
        response = self.request(body)
        return self._parse_response(response, formatted_addr)

    def write_words(self, address: str, values) -> bool:
        formatted_addr = self._address_format(address)
        if isinstance(values, int):
            values = [values]
        if not isinstance(values, list):
            raise TypeError("write values must be int or list[int]")
        if len(values) == 0:
            raise ValueError("write values cannot be empty")
        if not all(isinstance(value, int) for value in values):
            raise TypeError("write values must contain only int")

        formatted_count = self._format_count(len(values))
        data = ""
        for value in values:
            if value < 0 or value > 0xFFFF:
                raise ValueError(f"Word value out of range (0..65535): {value}")
            data += f"{value:04X}"

        body = "00" + "00" + "QW" + "0" + formatted_addr + formatted_count + data
        response = self.request(body)
        if response.startswith(b"\x06"):
            return True
        if response.startswith(b"\x15"):
            return False
        raise ValueError(f"Unexpected PLC response: {response!r}")

    def read_bits(self, address: str, count: int):
        formatted_addr = self._address_format(address)
        formatted_count = self._format_count(count)
        body = "00" + "00" + "JR" + "0" + formatted_addr + formatted_count
        response = self.request(body)
        return self._parse_response_bit(response)

    def write_bits(self, address: str, values) -> bool:
        formatted_addr = self._address_format(address)
        if isinstance(values, int):
            values = [values]
        if not isinstance(values, list):
            raise TypeError("values must be int or list[int]")
        if len(values) == 0:
            raise ValueError("values cannot be empty")
        if not all(isinstance(value, int) for value in values):
            raise TypeError("values must contain only int")
        if not all(value in (0, 1) for value in values):
            raise ValueError("bit values must be 0 or 1")

        formatted_count = self._format_count(len(values))
        data = "".join(str(value) for value in values)
        body = "00" + "00" + "JW" + "0" + formatted_addr + formatted_count + data
        response = self.request(body)
        if response.startswith(b"\x06"):
            return True
        if response.startswith(b"\x15"):
            return False
        raise ValueError(f"Unexpected PLC response: {response!r}")

    def request(self, body: str) -> bytes:
        with self._lock:
            frame = self._build_frame(body)
            self._send(frame)
            return self._receive()

    # =========================
    # XỬ LÝ KHUNG TIN & CHECKSUM
    # =========================
    def _address_format(self, address: str) -> str:
        address = address.upper()
        i = 0
        while i < len(address) and address[i].isalpha():
            i += 1
        prefix = address[:i]
        value = address[i:].zfill(6)
        return prefix + value

    def _format_count(self, count: int) -> str:
        if count <= 0 or count > 64:
            raise ValueError(f"Invalid count (1..64): {count}")
        return f"{int(count):02X}"

    def _calculate_bcc(self, body: str) -> str:
        data = body.encode("ascii")
        bcc = sum(data) & 0xFF
        return f"{bcc:02X}"

    def _build_frame(self, body: str) -> bytes:
        bcc = self._calculate_bcc(body)
        return b"\x05" + body.encode("ascii") + bcc.encode("ascii")

    def _send(self, frame: bytes):
        if self.serial is None or not self.serial.is_open:
            raise RuntimeError("Serial port is not connected")
        self.serial.write(frame)
        self.serial.flush()

    def _receive(self, timeout=1.0, idle_timeout=0.1) -> bytes:
        if self.serial is None or not self.serial.is_open:
            raise RuntimeError("Serial port is not connected")

        response = bytearray()
        start_time = time.time()
        last_data_time = start_time

        while True:
            if self.serial.in_waiting > 0:
                data = self.serial.read(self.serial.in_waiting)
                response.extend(data)
                last_data_time = time.time()

            now = time.time()
            if len(response) == 0:
                if now - start_time >= timeout:
                    raise TimeoutError("Timeout waiting for PLC response")
            else:
                if now - last_data_time >= idle_timeout:
                    break
            time.sleep(0.001)
        return bytes(response)

    def _parse_response(self, response: bytes, address: str):
        if not response:
            raise ValueError("Empty response")
        if response[0] == 0x15:
            return {"type": "NAK", "raw": response}
        if response[0] != 0x02:
            raise ValueError(f"Unknown response header: 0x{response[0]:02X}")

        try:
            etx_index = response.index(0x03)
        except ValueError:
            raise ValueError("ETX not found")

        if len(response) < etx_index + 3:
            raise ValueError("Incomplete response")

        body = response[1:etx_index + 1].decode("ascii")
        bcc_text = response[etx_index + 1:etx_index + 3].decode("ascii")

        station = int(body[0:2])
        plc_no = int(body[2:4])
        data_text = body[4:-1]

        bcc_expected = self._calculate_bcc(body)
        if bcc_text != bcc_expected:
            raise ValueError(f"BCC error: received={bcc_text}, expected={bcc_expected}")

        data = []
        if len(data_text) % 4 == 0:
            for i in range(0, len(data_text), 4):
                word = int(data_text[i:i + 4], 16)
                data.append(int(word))

        i = 0
        while i < len(address) and address[i].isalpha():
            i += 1
        prefix = address[:i]
        value = address[i:]

        return MELSEC_Respond(
            address=prefix,
            reg=value,
            bit=0,
            type="NORMAL",
            station=station,
            plc_no=plc_no,
            data=data,
            bcc=int(bcc_text, 16)
        )

    def _parse_response_bit(self, response: bytes):
        if not response:
            raise ValueError("Empty response")
        if response[0] == 0x15:
            return {"type": "NAK", "raw": response}
        if response[0] != 0x02:
            raise ValueError(f"Unknown response header: 0x{response[0]:02X}")

        try:
            etx_index = response.index(0x03)
        except ValueError:
            raise ValueError("ETX not found")

        if len(response) < etx_index + 3:
            raise ValueError("Incomplete response")

        body = response[1:etx_index + 1].decode("ascii")
        bcc_text = response[etx_index + 1:etx_index + 3].decode("ascii")

        station = int(body[0:2])
        plc_no = int(body[2:4])
        data_text = body[4:-1]

        bcc_expected = self._calculate_bcc(body)
        if bcc_text != bcc_expected:
            raise ValueError(f"BCC error: received={bcc_text}, expected={bcc_expected}")

        bits = [int(bit) for bit in data_text]
        return MELSEC_Respond(
            type="NORMAL",
            station=station,
            plc_no=plc_no,
            data=bits,
            bcc=int(bcc_text, 16)
        )