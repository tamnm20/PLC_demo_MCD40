from melsec_uc24_proto import ComPortConfig, MELSEC_Respond, MELSECProtocol


class MCD40API:
    """Tầng API cung cấp các hàm đọc/ghi theo từng vùng thanh ghi của PLC MCD-40."""

    device_map = {
        "I": "R",
        "Q": "L",
        "T": "TC",
        "C": "CC"
    }

    def __init__(self, protocol: MELSECProtocol = None):
        self.protocol = protocol if protocol is not None else MELSECProtocol()

    # =========================
    # CONNECTION
    # =========================
    def connect(self, config: ComPortConfig) -> bool:
        return self.protocol.connect(config)

    def disconnect(self) -> bool:
        return self.protocol.disconnect()

    @staticmethod
    def _validate_bit(bit: int):
        if not (0 <= bit <= 15):
            raise ValueError("Giá trị bit phải nằm trong khoảng 0 đến 15")

    # =========================
    # X: H/W Input (Read Only)
    # =========================
    def read_word_X(self, address: int, count: int):
        return self.protocol.read_words("X" + str(address * 10), count)

    def read_bit_X(self, byte: int, bit: int, count: int):
        self._validate_bit(bit)
        return self.protocol.read_bits("X" + str(byte) + format(bit, "X"), count)

    # =========================
    # Y: H/W Output (Read / Write)
    # =========================
    def read_word_Y(self, address: int, count: int):
        return self.protocol.read_words("Y" + str(address * 10), count)

    def read_bit_Y(self, byte: int, bit: int, count: int):
        self._validate_bit(bit)
        return self.protocol.read_bits("Y" + str(byte) + format(bit, "X"), count)

    def write_word_Y(self, address: int, values):
        return self.protocol.write_words("Y" + str(address * 10), values)

    def write_bit_Y(self, byte: int, bit: int, values):
        self._validate_bit(bit)
        return self.protocol.write_bits("Y" + str(byte) + format(bit, "X"), values)

    # =========================
    # I: MC -> PLC Status (Read Only, ánh xạ R)
    # =========================
    def read_word_I(self, address: int, count: int):
        return self.protocol.read_words("R" + str(address), count)

    def read_bit_I(self, byte: int, bit: int, count: int):
        self._validate_bit(bit)
        return self.protocol.read_bits("R" + str(byte * 16 + bit), count)

    # =========================
    # Q: PLC -> MC Control (Read / Write, ánh xạ L)
    # =========================
    def read_word_Q(self, address: int, count: int):
        return self.protocol.read_words("L" + str(address * 16), count)

    def read_bit_Q(self, byte: int, bit: int, count: int):
        self._validate_bit(bit)
        return self.protocol.read_bits("L" + str(byte * 16 + bit), count)

    def write_word_Q(self, address: int, values):
        return self.protocol.write_words("L" + str(address * 16), values)

    def write_bit_Q(self, byte: int, bit: int, values):
        self._validate_bit(bit)
        return self.protocol.write_bits("L" + str(byte * 16 + bit), values)

    # =========================
    # M: Auxiliary Contact (Read / Write)
    # =========================
    def read_word_M(self, address: int, count: int):
        return self.protocol.read_words("M" + str(address * 16), count)

    def read_bit_M(self, byte: int, bit: int, count: int):
        self._validate_bit(bit)
        return self.protocol.read_bits("M" + str(byte * 16 + bit), count)

    def write_word_M(self, address: int, values):
        return self.protocol.write_words("M" + str(address * 16), values)

    def write_bit_M(self, byte: int, bit: int, values):
        self._validate_bit(bit)
        return self.protocol.write_bits("M" + str(byte * 16 + bit), values)

    # =========================
    # D: Data Register 16-bit (Read / Write)
    # =========================
    def read_word_D(self, address: int, count: int):
        return self.protocol.read_words("D" + str(address), count)

    def read_bit_D(self, byte: int, bit: int, count: int):
        self._validate_bit(bit)
        return self.protocol.read_bits("D" + str(byte * 16 + bit), count)

    def write_word_D(self, address: int, values):
        return self.protocol.write_words("D" + str(address), values)

    def write_bit_D(self, byte: int, bit: int, values):
        self._validate_bit(bit)
        return self.protocol.write_bits("D" + str(byte * 16 + bit), values)

    # =========================
    # L: 32-bit MC Program Variable (Read / Write, ánh xạ W)
    # =========================
    def read_word_L(self, address: int, count: int):
        """Đọc thô danh sách Word 16-bit (2 Word = 1 thanh ghi L)."""
        return self.protocol.read_words("W" + str(address), count * 2)

    def write_word_L(self, address: int, values):
        """Ghi thô danh sách Word 16-bit xuống vùng W."""
        return self.protocol.write_words("W" + str(address), values)

    def read_dword_L(self, address: int, count: int):
        """Đọc biến L và tự động ghép 2 Word [Low, High] thành giá trị 32-bit."""
        res = self.read_word_L(address, count)
        if isinstance(res, MELSEC_Respond):
            values_32 = [
                (res.data[i + 1] << 16) | res.data[i]
                for i in range(0, len(res.data) - 1, 2)
            ]
            return res, values_32
        return res, []

    def write_dword_L(self, address: int, values) -> tuple[bool, list[int]]:
        """Tách các giá trị 32-bit thành cặp Word [Low_16bit, High_16bit] và ghi xuống thanh ghi L."""
        if isinstance(values, int):
            values = [values]

        vals_32 = []
        word_values = []
        for v in values:
            if v < -0x80000000 or v > 0xFFFFFFFF:
                raise ValueError(f"Giá trị 32-bit vượt phạm vi: {v}")
            val_32 = v & 0xFFFFFFFF
            vals_32.append(val_32)
            word_values.append(val_32 & 0xFFFF)          # Word thấp (Low)
            word_values.append((val_32 >> 16) & 0xFFFF)  # Word cao (High)

        ok = self.write_word_L(address, word_values)
        return ok, vals_32

    # =========================
    # F: System Flag (Read Only)
    # =========================
    def read_word_F(self, address: int, count: int):
        return self.protocol.read_words("F" + str(address * 16), count)

    def read_bit_F(self, byte: int, bit: int, count: int):
        self._validate_bit(bit)
        return self.protocol.read_bits("F" + str(byte * 16 + bit), count)

    # =========================
    # T: Timer Contact Point (Read Only, ánh xạ TC)
    # =========================
    def read_word_T(self, address: int, count: int):
        return self.protocol.read_words("TC" + str(address * 16), count)

    def read_bit_T(self, byte: int, bit: int, count: int):
        self._validate_bit(bit)
        return self.protocol.read_bits("TC" + str(byte * 16 + bit), count)

    # =========================
    # C: Counter Contact Point (Read Only, ánh xạ CC)
    # =========================
    def read_word_C(self, address: int, count: int):
        return self.protocol.read_words("CC" + str(address * 16), count)

    def read_bit_C(self, byte: int, bit: int, count: int):
        self._validate_bit(bit)
        return self.protocol.read_bits("CC" + str(byte * 16 + bit), count)