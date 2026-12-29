"""Resolve the single chassis adapter by hardware identity."""
from pathlib import Path

SERIAL = "004600285246570520323934"

def chassis_interface(root=Path('/sys/class/net')):
    matches=[]
    for iface in root.glob('can[0-9]*'):
        usb=iface/'device'/'..'
        try:
            if ((usb/'serial').read_text().strip()==SERIAL and
                    (usb/'product').read_text().strip()=='candleLight USB to CAN adapter'):
                matches.append(iface.name)
        except FileNotFoundError:
            continue
    if len(matches)!=1:
        raise OSError('底盘独立 USB-CAN 未找到或匹配不唯一，请检查转换器连接')
    return matches[0]

