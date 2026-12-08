from melsec_uc24_api import MCD40API
from melsec_uc24_proto import ComPortConfig, MELSEC_Respond


def get_legend_text() -> str:
    return (
        "=" * 78 + "\n"
        "BẢNG CHÚ GIẢI THANH GHI & CÚ PHÁP NHẬP LỆNH NHANH (1 DÒNG)\n"
        + "=" * 78 + "\n"
        "1. DANH SÁCH THANH GHI HỖ TRỢ:\n"
        "   - X (X00~X05)   : Ngõ vào vật lý (H/W Input)        | Kiểu: W, B | Chỉ đọc\n"
        "   - Y (Y00~Y05)   : Ngõ ra vật lý (H/W Output)        | Kiểu: W, B | Đọc / Ghi\n"
        "   - I (I00~I99)   : Trạng thái MC -> PLC              | Kiểu: W, B | Chỉ đọc\n"
        "   - Q (Q00~Q99)   : Điều khiển PLC -> MC              | Kiểu: W, B | Đọc / Ghi\n"
        "   - M (M00~M99)   : Tiếp điểm trung gian / phụ        | Kiểu: W, B | Đọc / Ghi\n"
        "   - D (D0~D511)   : Thanh ghi dữ liệu 16-bit          | Kiểu: W, B | Đọc / Ghi\n"
        "       * D0~D383   : Dữ liệu người dùng | D384~D447: Timer (Set/Curr)\n"
        "       * D448~D511 : Counter (Set/Curr)\n"
        "   - L (L0~L7999)  : Biến Motion 32-bit (W = L * 2)    | Kiểu: W    | Đọc / Ghi\n"
        "   - F (F00~F09)   : Cờ hệ thống (System Flag)         | Kiểu: W, B | Chỉ đọc\n"
        "   - T (T00~T01)   : Tiếp điểm đầu ra Timer            | Kiểu: W, B | Chỉ đọc\n"
        "   - C (C00~C01)   : Tiếp điểm đầu ra Counter          | Kiểu: W, B | Chỉ đọc\n"
        + "-" * 78 + "\n"
        "2. CÚ PHÁP NHẬP LỆNH: <R|W> <THANH_GHI> <W|B> <ĐỊA_CHỈ> [SỐ_LƯỢNG / GIÁ_TRỊ...]\n"
        "   - Đọc Word      : R D W 0 5          (Đọc 5 Word từ D0 đến D4)\n"
        "   - Ghi nhiều Word: W D W 0 10 20 0x30 (Ghi D0=10, D1=20, D2=48)\n"
        "   - Đọc/Ghi L 32b : W L W 0 0x00010002 | R L W 0 2\n"
        "   - Đọc Bit       : R Y B 0.0 4        (Đọc 4 bit từ Y0.0 đến Y0.3)\n"
        "   - Ghi nhiều Bit : W Y B 0.2 1        (Bật Y0.2 = 1)\n"
        "   - Lệnh khác     : HELP (Xem hướng dẫn) | CLEAR (Xóa log UI) | EXIT (Thoát)\n"
        + "=" * 78
    )


def print_legend():
    print("\n" + get_legend_text())


def parse_bit_index(bit_str: str) -> int:
    """Hỗ trợ nhập vị trí bit dạng thập phân (0..15) hoặc Hex (0..F)."""
    bit_str = bit_str.strip()
    if len(bit_str) == 1 and bit_str.upper() in "ABCDEF":
        return int(bit_str, 16)
    return int(bit_str, 0)


def execute_single_line_command(plc: MCD40API, line: str):
    tokens = line.replace(",", " ").split()
    if len(tokens) < 4:
        print("[LỖI CÚ PHÁP] Cần ít nhất 4 tham số: <R|W> <THANH_GHI> <W|B> <ĐỊA_CHỈ> [...]")
        return

    op = tokens[0].upper()       # R hoặc W
    reg = tokens[1].upper()      # X, Y, I, Q, M, D, L, F, T, C
    dtype = tokens[2].upper()    # W (Word) hoặc B (Bit)
    addr_token = tokens[3]
    extra = tokens[4:]

    read_only_regs = {"X", "I", "F", "T", "C"}
    all_regs = {"X", "Y", "I", "Q", "M", "D", "L", "F", "T", "C"}

    if op not in ("R", "W"):
        print(f"[LỖI] Lệnh '{op}' không hợp lệ. Chỉ dùng 'R' (Đọc) hoặc 'W' (Ghi).")
        return
    if reg not in all_regs:
        print(f"[LỖI] Thanh ghi '{reg}' không được hỗ trợ.")
        return
    if dtype not in ("W", "B"):
        print(f"[LỖI] Kiểu dữ liệu '{dtype}' không hợp lệ. Chỉ dùng 'W' (Word) hoặc 'B' (Bit).")
        return
    if op == "W" and reg in read_only_regs:
        print(f"[TỪ CHỐI] Thanh ghi '{reg}' là vùng CHỈ ĐỌC (READ Only), không thể ghi!")
        return
    if reg == "L" and dtype == "B":
        print("[LỖI] Biến 'L' (32-bit) chỉ hỗ trợ thao tác theo Word ('W').")
        return

    # --- XỬ LÝ KIỂU WORD (W) ---
    if dtype == "W":
        address = int(addr_token, 0)
        if op == "R":
            count = int(extra[0], 0) if len(extra) >= 1 else 1
            if reg == "L":
                res, vals_32 = plc.read_dword_L(address, count)
                print(f"[KẾT QUẢ ĐỌC L{address} (x{count})]: {res}")
                if isinstance(res, MELSEC_Respond):
                    hex_32 = [f"0x{v:08X}" for v in vals_32]
                    print(f"   -> HEX (4 bytes): {hex_32}\n   -> DEC: {vals_32}")
            else:
                func = getattr(plc, f"read_word_{reg}")
                res = func(address, count)
                print(f"[KẾT QUẢ ĐỌC {reg}{address} (x{count})]: {res}")
                if isinstance(res, MELSEC_Respond):
                    hex_vals = [f"0x{v:04X}" for v in res.data]
                    print(f"   -> DEC: {res.data}\n   -> HEX: {hex_vals}")
        else:
            if not extra:
                print("[LỖI] Vui lòng nhập ít nhất 1 giá trị cần ghi!")
                return
            raw_values = [int(v, 0) for v in extra]
            if reg == "L":
                res, vals_32 = plc.write_dword_L(address, raw_values)
                hex_32 = [f"0x{v:08X}" for v in vals_32]
                print(
                    f"[KẾT QUẢ GHI L{address} <- {hex_32} (DEC: {vals_32})]: "
                    f"{'Thành công (ACK)' if res else 'Thất bại (NAK)'}"
                )
            else:
                func = getattr(plc, f"write_word_{reg}")
                res = func(address, raw_values)
                hex_vals = [f"0x{v:04X}" for v in raw_values]
                print(
                    f"[KẾT QUẢ GHI {reg}{address} <- {hex_vals} (DEC: {raw_values})]: "
                    f"{'Thành công (ACK)' if res else 'Thất bại (NAK)'}"
                )

    # --- XỬ LÝ KIỂU BIT (B) ---
    elif dtype == "B":
        if "." in addr_token:
            w_part, b_part = addr_token.split(".", 1)
            byte_idx = int(w_part, 0)
            bit_idx = parse_bit_index(b_part)
            rem = extra
        else:
            if len(extra) < 1:
                print("[LỖI] Thiếu vị trí bit! Nhập dạng '0.3' hoặc '0 3'.")
                return
            byte_idx = int(addr_token, 0)
            bit_idx = parse_bit_index(extra[0])
            rem = extra[1:]

        if op == "R":
            count = int(rem[0], 0) if len(rem) >= 1 else 1
            func = getattr(plc, f"read_bit_{reg}")
            res = func(byte_idx, bit_idx, count)
            print(f"[KẾT QUẢ ĐỌC BIT {reg}{byte_idx}.{bit_idx:X} (x{count})]: {res}")
            if isinstance(res, MELSEC_Respond):
                print(f"   -> Trạng thái Bit: {res.data}")
        else:
            if not rem:
                print("[LỖI] Vui lòng nhập ít nhất 1 giá trị bit (0 hoặc 1)!")
                return
            values = [int(v, 0) for v in rem]
            func = getattr(plc, f"write_bit_{reg}")
            res = func(byte_idx, bit_idx, values)
            print(
                f"[KẾT QUẢ GHI BIT {reg}{byte_idx}.{bit_idx:X} <- {values}]: "
                f"{'Thành công (ACK)' if res else 'Thất bại (NAK)'}"
            )


def main():
    print("=== TERMINAL DEMO ĐIỀU KHIỂN PLC MOTION MCD-40 ===")

    com_input = input("Nhập cổng COM (Enter = COM5): ").strip()
    port_name = com_input if com_input else "COM5"

    baud_input = input("Nhập Baudrate (Enter = 38400): ").strip()
    baud_rate = baud_input if baud_input else "38400"

    config = ComPortConfig(
        port=port_name,
        baudrate=baud_rate,
        data_bits="8",
        parity="None",
        stop_bits="1"
    )

    plc = MCD40API()
    if not plc.connect(config):
        return

    print_legend()

    try:
        while True:
            cmd = input("\nMCD-40 > ").strip()
            if not cmd:
                continue

            cmd_upper = cmd.upper()
            if cmd_upper in ("0", "EXIT", "QUIT", "Q"):
                break
            if cmd_upper in ("HELP", "?"):
                print_legend()
                continue

            try:
                execute_single_line_command(plc, cmd)
            except Exception as e:
                print(f"[LỖI THỰC THI]: {e}")

    except KeyboardInterrupt:
        print("\nĐã dừng chương trình.")
    finally:
        plc.disconnect()


if __name__ == "__main__":
    main()