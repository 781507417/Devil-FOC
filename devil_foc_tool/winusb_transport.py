"""Optional Windows bulk transport. Importing this module never touches USB.

One session owns all native handles and OVERLAPPED buffers. Reads stay pending
in the driver; writes are bounded and never retried. Cancellation is drained
before releasing buffers/handles. SerialLink's close timeout prevents replacing
a worker while a Windows cancellation is still finishing.
"""
import ctypes as C
from ctypes import wintypes as W
import os
import uuid

INTERFACE_GUID='{B616B6D5-13B6-4BC5-BF26-72AF647C3A17}'
WINUSB_PREFIX='winusb://'


class WinUSBTransport:
    READ_SIZE=8192
    def __init__(self,path,api=None):
        if not isinstance(path,str) or not path: raise ValueError('WinUSB设备路径为空')
        self._session=(api or NativeWinUSBApi()).open(path)
        self._closed=False; self._buffer=b''; self._offset=0; self._pending=None
        try: self._pending=self._session.submit_read(self.READ_SIZE)
        except Exception:
            self.close(); raise

    @property
    def is_open(self): return not self._closed

    def _collect(self):
        if self._closed or self._pending is None: return
        try:
            data=self._session.poll_read(self._pending)
            if data is None: return
            if not isinstance(data,bytes) or len(data)>self.READ_SIZE:
                raise OSError('WinUSB返回非法读取长度')
            self._pending=None; self._buffer=data; self._offset=0
            if not data: self._pending=self._session.submit_read(self.READ_SIZE)
        except Exception:
            self.close(); raise

    @property
    def in_waiting(self):
        self._collect()
        return len(self._buffer)-self._offset

    def read(self,count):
        if count<0: raise ValueError('negative read length')
        self._collect()
        end=min(len(self._buffer),self._offset+int(count))
        result=self._buffer[self._offset:end]; self._offset=end
        if not self._closed and self._offset==len(self._buffer) and self._pending is None:
            self._buffer=b''; self._offset=0
            try: self._pending=self._session.submit_read(self.READ_SIZE)
            except Exception:
                self.close(); raise
        return result

    def write(self,data):
        if self._closed: raise OSError('WinUSB会话已关闭')
        return self._session.write(bytes(data),200)

    def close(self):
        if self._closed: return
        self._closed=True
        # Native session keeps pending memory alive until CancelIoEx is drained.
        self._session.close()
        self._pending=None; self._buffer=b''; self._offset=0


def enumerate_winusb(api=None):
    """Explicit user-requested discovery only; tests inject an API."""
    return (api or NativeWinUSBApi()).enumerate()


def open_transport(name):
    if name.startswith(WINUSB_PREFIX): return WinUSBTransport(name[len(WINUSB_PREFIX):])
    from serial_link import open_serial
    return open_serial(name)


class GUID(C.Structure):
    _fields_=[('Data1',W.DWORD),('Data2',W.WORD),('Data3',W.WORD),('Data4',C.c_ubyte*8)]


class INTERFACE_DATA(C.Structure):
    _fields_=[('cbSize',W.DWORD),('InterfaceClassGuid',GUID),('Flags',W.DWORD),('Reserved',C.c_size_t)]


class OVERLAPPED(C.Structure):
    _fields_=[('Internal',C.c_size_t),('InternalHigh',C.c_size_t),
              ('Offset',W.DWORD),('OffsetHigh',W.DWORD),('hEvent',W.HANDLE)]


class USB_INTERFACE_DESCRIPTOR(C.Structure):
    _pack_=1
    _fields_=[(name,C.c_ubyte) for name in ('length','type','number','alternate','endpoints','klass','subclass','protocol','string')]


class PIPE_INFORMATION(C.Structure):
    _fields_=[('kind',C.c_int),('pipe',C.c_ubyte),('packet',W.USHORT),('interval',C.c_ubyte)]


class NativeWinUSBApi:
    """ctypes bindings loaded only on explicit discovery or connection."""
    def __init__(self):
        if os.name!='nt': raise OSError('WinUSB仅支持Windows；请选择CDC')
        self.kernel=C.WinDLL('kernel32',use_last_error=True)
        self.usb=C.WinDLL('winusb',use_last_error=True)
        self.setup=C.WinDLL('setupapi',use_last_error=True)
        ptr=C.c_void_p; dwordp=C.POINTER(W.DWORD); ovp=C.POINTER(OVERLAPPED)
        definitions=(
            (self.kernel,'CreateFileW',W.HANDLE,[W.LPCWSTR,W.DWORD,W.DWORD,ptr,W.DWORD,W.DWORD,W.HANDLE]),
            (self.kernel,'CloseHandle',W.BOOL,[W.HANDLE]),
            (self.kernel,'CreateEventW',W.HANDLE,[ptr,W.BOOL,W.BOOL,W.LPCWSTR]),
            (self.kernel,'CancelIoEx',W.BOOL,[W.HANDLE,ovp]),
            (self.kernel,'WaitForSingleObject',W.DWORD,[W.HANDLE,W.DWORD]),
            (self.usb,'WinUsb_Initialize',W.BOOL,[W.HANDLE,C.POINTER(ptr)]),
            (self.usb,'WinUsb_Free',W.BOOL,[ptr]),
            (self.usb,'WinUsb_QueryInterfaceSettings',W.BOOL,[ptr,C.c_ubyte,C.POINTER(USB_INTERFACE_DESCRIPTOR)]),
            (self.usb,'WinUsb_QueryPipe',W.BOOL,[ptr,C.c_ubyte,C.c_ubyte,C.POINTER(PIPE_INFORMATION)]),
            (self.usb,'WinUsb_ReadPipe',W.BOOL,[ptr,C.c_ubyte,ptr,W.ULONG,dwordp,ovp]),
            (self.usb,'WinUsb_WritePipe',W.BOOL,[ptr,C.c_ubyte,ptr,W.ULONG,dwordp,ovp]),
            (self.usb,'WinUsb_GetOverlappedResult',W.BOOL,[ptr,ovp,dwordp,W.BOOL]),
            (self.setup,'SetupDiGetClassDevsW',W.HANDLE,[C.POINTER(GUID),W.LPCWSTR,W.HWND,W.DWORD]),
            (self.setup,'SetupDiEnumDeviceInterfaces',W.BOOL,[W.HANDLE,ptr,C.POINTER(GUID),W.DWORD,C.POINTER(INTERFACE_DATA)]),
            (self.setup,'SetupDiGetDeviceInterfaceDetailW',W.BOOL,[W.HANDLE,C.POINTER(INTERFACE_DATA),ptr,W.DWORD,dwordp,ptr]),
            (self.setup,'SetupDiDestroyDeviceInfoList',W.BOOL,[W.HANDLE]),
        )
        for dll,name,result,args in definitions:
            fn=getattr(dll,name); fn.restype=result; fn.argtypes=args

    @staticmethod
    def error(operation):
        error=C.get_last_error()
        return OSError(error,'%s: %s'%(operation,C.FormatError(error)))

    def enumerate(self):
        guid=GUID.from_buffer_copy(uuid.UUID(INTERFACE_GUID).bytes_le)
        handle=self.setup.SetupDiGetClassDevsW(C.byref(guid),None,None,0x12)
        if handle==C.c_void_p(-1).value: raise self.error('SetupDiGetClassDevs')
        result=[]
        try:
            for index in range(256):
                info=INTERFACE_DATA(); info.cbSize=C.sizeof(info)
                if not self.setup.SetupDiEnumDeviceInterfaces(handle,None,C.byref(guid),index,C.byref(info)):
                    if C.get_last_error()==259: break
                    raise self.error('SetupDiEnumDeviceInterfaces')
                size=W.DWORD()
                self.setup.SetupDiGetDeviceInterfaceDetailW(handle,C.byref(info),None,0,C.byref(size),None)
                if not 6<=size.value<=65536: raise OSError('USB设备路径长度非法')
                data=C.create_string_buffer(size.value)
                C.cast(data,C.POINTER(W.DWORD))[0]=8 if C.sizeof(C.c_void_p)==8 else 6
                if not self.setup.SetupDiGetDeviceInterfaceDetailW(handle,C.byref(info),data,size,C.byref(size),None):
                    raise self.error('SetupDiGetDeviceInterfaceDetail')
                # cbSize includes native alignment; WCHAR DevicePath itself is
                # at offset4 in both Windows32 and Windows64 API layouts.
                path=C.wstring_at(C.addressof(data)+4)
                result.append(dict(path=path,label='Devil FOC WinUSB · '+path))
        finally: self.setup.SetupDiDestroyDeviceInfoList(handle)
        return result

    def open(self,path): return _NativeSession(self,path)


class _Transfer:
    def __init__(self,api,data_or_size):
        self.buffer=C.create_string_buffer(data_or_size)
        self.length=data_or_size if isinstance(data_or_size,int) else len(data_or_size)
        self.ov=OVERLAPPED(); self.count=W.DWORD(); self.pending=False; self.done=False
        self.ov.hEvent=api.kernel.CreateEventW(None,True,False,None)
        if not self.ov.hEvent: raise api.error('CreateEvent')


class _NativeSession:
    def __init__(self,api,path):
        self.api=api; self.file=None; self.interface=C.c_void_p(); self.read_token=None
        self.in_pipe=None; self.out_pipe=None
        try:
            self.file=api.kernel.CreateFileW(path,0xc0000000,3,None,3,0x40000000,None)
            if self.file==C.c_void_p(-1).value:
                self.file=None; raise api.error('CreateFile WinUSB')
            if not api.usb.WinUsb_Initialize(self.file,C.byref(self.interface)): raise api.error('WinUsb_Initialize')
            descriptor=USB_INTERFACE_DESCRIPTOR()
            if not api.usb.WinUsb_QueryInterfaceSettings(self.interface,0,C.byref(descriptor)):
                raise api.error('WinUsb_QueryInterfaceSettings')
            for index in range(descriptor.endpoints):
                pipe=PIPE_INFORMATION()
                if not api.usb.WinUsb_QueryPipe(self.interface,0,index,C.byref(pipe)): raise api.error('WinUsb_QueryPipe')
                if pipe.kind==2 and pipe.packet==64:
                    if pipe.pipe&0x80: self.in_pipe=pipe.pipe
                    else: self.out_pipe=pipe.pipe
            if self.in_pipe is None or self.out_pipe is None: raise OSError('缺少FS bulk IN/OUT端点')
        except Exception:
            self.close(); raise

    def _submit(self,token,pipe,read):
        fn=self.api.usb.WinUsb_ReadPipe if read else self.api.usb.WinUsb_WritePipe
        ok=fn(self.interface,pipe,token.buffer,token.length,C.byref(token.count),C.byref(token.ov))
        if ok:
            token.done=True
            if token.count.value>token.length:
                raise OSError('WinUSB completion length exceeds buffer')
        elif C.get_last_error()==997: token.pending=True
        else: raise self.api.error('WinUSB read' if read else 'WinUSB write')

    def _finish(self,token,wait=False):
        if token.done: return True
        ok=self.api.usb.WinUsb_GetOverlappedResult(self.interface,C.byref(token.ov),C.byref(token.count),wait)
        if not ok:
            code=C.get_last_error()
            if not wait and code==996: return False
            token.pending=False
            raise self.api.error('WinUSB completion')
        token.pending=False; token.done=True
        if token.count.value>token.length: raise OSError('WinUSB completion length exceeds buffer')
        return True

    def _release(self,token):
        if token.pending:
            self.api.kernel.CancelIoEx(self.file,C.byref(token.ov))
            # Wait for the OS to stop owning OVERLAPPED and its byte buffer.
            # Failure here is normally ERROR_OPERATION_ABORTED/disconnection;
            # do not release while a nonblocking poll merely says incomplete.
            self.api.usb.WinUsb_GetOverlappedResult(self.interface,C.byref(token.ov),C.byref(token.count),True)
            token.pending=False
        if token.ov.hEvent:
            self.api.kernel.CloseHandle(token.ov.hEvent); token.ov.hEvent=None

    def submit_read(self,size):
        if self.read_token is not None: raise OSError('WinUSB read already pending')
        token=_Transfer(self.api,size); self.read_token=token
        try: self._submit(token,self.in_pipe,True)
        except Exception:
            self._release(token); self.read_token=None; raise
        return token

    def poll_read(self,token):
        if token is not self.read_token: raise OSError('stale WinUSB read completion')
        if not self._finish(token): return None
        result=bytes(token.buffer.raw[:token.count.value])
        self._release(token); self.read_token=None
        return result

    def write(self,data,timeout_ms):
        if not data: return 0
        token=_Transfer(self.api,data)
        try:
            self._submit(token,self.out_pipe,False)
            if token.pending:
                result=self.api.kernel.WaitForSingleObject(token.ov.hEvent,timeout_ms)
                if result==258: raise TimeoutError('WinUSB写入超时；结果未知，不重发')
                if result!=0: raise self.api.error('WinUSB write wait')
                self._finish(token,True)
            return token.count.value
        finally: self._release(token)

    def close(self):
        if self.read_token is not None:
            self._release(self.read_token); self.read_token=None
        if self.interface.value:
            self.api.usb.WinUsb_Free(self.interface); self.interface=C.c_void_p()
        if self.file is not None:
            self.api.kernel.CloseHandle(self.file); self.file=None
