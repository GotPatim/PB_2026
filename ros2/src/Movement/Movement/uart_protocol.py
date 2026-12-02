"""Protocolo binário UART compartilhado entre HWInterface (PC) e ESP32 / FakeESP.
 
Frame: SOF(0xAA) | payload | CRC8 | EOF(0xBB)
 
PC  -> ESP  (comando):  '<ff'   wl, wr [rad/s]                      (8 bytes  -> frame de 11)
ESP -> PC   (encoder):  '<iiff' ticks_l, ticks_r, wl, wr [rad/s]    (16 bytes -> frame de 19)
Little endian, ticks ABSOLUTOS em int32.
"""
import struct
 
SOF = 0xAA
EOF = 0xBB
 
CMD_FMT = '<ff' # PC ---> ESP
ENC_FMT = '<iiff' # ESP ----> PC
CMD_SIZE = struct.calcsize(CMD_FMT)   # 8
ENC_SIZE = struct.calcsize(ENC_FMT)   # 16
    
 
def crc8(data): # Serve de um digito verificador, tp o final do CPF
    """CRC-8, polinômio 0x07, init 0x00."""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc
 
 
def pack_frame(payload: bytes) -> bytes:
    return bytes([SOF]) + payload + bytes([crc8(payload), EOF])
 
 
class FrameParser:
    """Acumula bytes e devolve payloads válidos.
 
    Em caso de erro (EOF ou CRC), descarta só 1 byte e procura o próximo SOF,
    então um 0xAA dentro do payload não faz perder um frame bom.
    """
 
    def __init__(self, payload_size):
        self.n = payload_size
        self.size = payload_size + 3
        self.buf = bytearray()
        self.errors = 0
 
    def feed(self, data: bytes):
        self.buf.extend(data)
        out = []
        while True:
            i = self.buf.find(bytes([SOF]))
            if i < 0:
                self.buf.clear()
                break
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < self.size:
                break
            frame = self.buf[:self.size]
            payload = bytes(frame[1:1 + self.n])
            if frame[-1] == EOF and crc8(payload) == frame[1 + self.n]:
                out.append(payload)
                del self.buf[:self.size]
            else:
                self.errors += 1
                del self.buf[:1]
        return out
 