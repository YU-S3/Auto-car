import os,tempfile,ctypes,struct
from pathlib import Path
b=Path(tempfile.gettempdir())/'wenjie-tas-host-build'
dllpath=os.add_dll_directory(r'C:\Program Files\DAS64\clients')
m=ctypes.CDLL(str(b/'framebridge.dll'))
m.transfer.argtypes=[ctypes.c_uint32,ctypes.c_void_p,ctypes.c_uint32,ctypes.c_int]
def read(a,n=4):
    v=ctypes.create_string_buffer(n)
    if not m.transfer(a,v,n,0):raise RuntimeError(f'read failed at {a:08x}')
    return v.raw
def reg(a):return int.from_bytes(read(a),'little')
def write(a,data):
    if not m.transfer(a,data,len(data),1):raise RuntimeError(f'write failed at {a:08x}')
def wr(a,v):write(a,struct.pack('<I',v))
if __name__=='__main__':
    try:
        assert m.start()
        print('core states',m.corestate(0),m.corestate(1))
        for a in [0xf0036140,0xf881fd00,0xf883fd00,0xf0036108,0xf0036114,0xf00360f8,0xf0038cd4,0xf0038cd8]:
            print(hex(a),hex(reg(a)))
    finally:m.finish()
