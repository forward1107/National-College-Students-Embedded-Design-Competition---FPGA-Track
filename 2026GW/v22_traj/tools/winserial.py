import os,re,ctypes
class WindowsSerial:
    def __init__(self, port, baud=115200):
        if os.name != 'nt':
            raise OSError('Live capture requires Windows; offline decoding works on any OS')
        from ctypes import wintypes as w
        if not re.fullmatch(r'COM[1-9][0-9]*', port.upper()):
            raise ValueError('Use a Windows port name such as COM4')
        class DCB(ctypes.Structure):
            _fields_ = [('length', w.DWORD), ('baud', w.DWORD), ('flags', w.DWORD),
                        ('reserved', w.WORD), ('xon_lim', w.WORD), ('xoff_lim', w.WORD),
                        ('byte_size', w.BYTE), ('parity', w.BYTE), ('stop_bits', w.BYTE),
                        ('xon_char', ctypes.c_char), ('xoff_char', ctypes.c_char),
                        ('error_char', ctypes.c_char), ('eof_char', ctypes.c_char),
                        ('evt_char', ctypes.c_char), ('reserved1', w.WORD)]
        class Timeouts(ctypes.Structure):
            _fields_ = [(x, w.DWORD) for x in ('interval', 'read_mult', 'read_const', 'write_mult', 'write_const')]
        assert ctypes.sizeof(DCB) == 28
        self.k = ctypes.WinDLL('kernel32', use_last_error=True)
        self.k.CreateFileW.argtypes = [w.LPCWSTR, w.DWORD, w.DWORD, w.LPVOID, w.DWORD, w.DWORD, w.HANDLE]
        self.k.CreateFileW.restype = w.HANDLE
        for name in ('GetCommState', 'SetCommState', 'SetCommTimeouts'):
            getattr(self.k, name).argtypes = [w.HANDLE, w.LPVOID]
            getattr(self.k, name).restype = w.BOOL
        for name in ('ReadFile', 'WriteFile'):
            getattr(self.k, name).argtypes = [w.HANDLE, w.LPVOID, w.DWORD, ctypes.POINTER(w.DWORD), w.LPVOID]
            getattr(self.k, name).restype = w.BOOL
        self.k.CloseHandle.argtypes = [w.HANDLE]
        self.k.CloseHandle.restype = w.BOOL
        self.handle = self.k.CreateFileW(chr(92)*2+'.'+chr(92)+port.upper(), 0xc0000000, 0, None, 3, 0, None)
        if self.handle == ctypes.c_void_p(-1).value:
            self.handle = None
            raise ctypes.WinError(ctypes.get_last_error())
        try:
            dcb = DCB(); dcb.length = ctypes.sizeof(dcb)
            self.check(self.k.GetCommState(self.handle, ctypes.byref(dcb)))
            # fBinary=1, no parity, no handshake, DTR/RTS disabled, no software flow control.
            dcb.baud = baud; dcb.flags = 1; dcb.byte_size = 8; dcb.parity = 0; dcb.stop_bits = 0
            self.check(self.k.SetCommState(self.handle, ctypes.byref(dcb)))
            timeout = Timeouts(0xffffffff, 0, 0, 0, 1000)
            self.check(self.k.SetCommTimeouts(self.handle, ctypes.byref(timeout)))
        except BaseException:
            self.close()
            raise

    @staticmethod
    def check(ok):
        if not ok:
            raise ctypes.WinError(ctypes.get_last_error())

    def read(self):
        buf = ctypes.create_string_buffer(4096)
        count = ctypes.c_ulong()
        self.check(self.k.ReadFile(self.handle, buf, len(buf), ctypes.byref(count), None))
        return buf.raw[:count.value]

    def write(self, data):
        buf = ctypes.create_string_buffer(data)
        count = ctypes.c_ulong()
        self.check(self.k.WriteFile(self.handle, buf, len(data), ctypes.byref(count), None))
        if count.value != len(data):
            raise OSError('Partial serial command write; outcome unknown, do not automatically retry')

    def close(self):
        if self.handle is not None:
            self.k.CloseHandle(self.handle)
            self.handle = None

