"""tools 裡的程式共用: 缺套件時說明怎麼裝、找 Arty A7 的序列埠"""
import sys


def missing(e):
    sys.exit(f"缺少 Python 套件 {e.name}，請先執行:\n  python -m pip install pyserial numpy matplotlib")


def find_port():
    """Arty A7 的 USB 晶片是 FT2232 (0403:6010)。只有一個就直接用，否則列出來讓使用者選"""
    from serial.tools import list_ports
    ports = sorted(list_ports.comports(), key=lambda p: p.device)
    arty = [p for p in ports if (p.vid, p.pid) == (0x0403, 0x6010)]
    if len(arty) > 1:                                   # 兩個通道都有序列埠時，UART 是 B 通道
        arty = [p for p in arty if (p.serial_number or "").endswith("B")] or arty
    if len(arty) == 1:
        print(f"序列埠: {arty[0].device}")
        return arty[0].device
    msg = "有好幾塊板子，請在指令後面加上序列埠編號" if arty else "找不到 Arty A7: 檢查 USB 線和電源；接好了還是找不到，就在指令後面加上序列埠編號"
    sys.exit(msg + "\n目前的序列埠:\n" + ("\n".join(f"  {p.device}  {p.description}" for p in ports) or "  (沒有)"))
