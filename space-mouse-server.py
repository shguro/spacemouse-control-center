import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox
import serial
import serial.tools.list_ports
import threading
import time
from collections import deque
import math
import socket
import struct
import queue

# =============================================================================
# MAGELLAN DEVICE LOGIC (Verified against Programmer's Guide v3.1)
# =============================================================================

def blocks(n, seq):
    """Yield successive n-sized chunks from seq."""
    block = []
    for x in seq:
        block.append(x)
        if len(block) >= n:
            yield block
            block = []
    if len(block) > 0:
        yield block

def bitcount(n):
    """Count the number of set bits in an integer."""
    c = 0
    while n:
        c += n & 1
        n >>= 1
    return c

def decode_nibbles(nibbles, width):
    """
    Decodes a sequence of nibbles into a signed integer.
    This matches the formulas on pages 9 (standard) and 17 (turbo)
    of the Programmer's Guide.
    - For standard 16-bit values: N=4, width=4 -> offset=32768
    - For turbo 12-bit values: N=2, width=6 -> offset=2048
    """
    N = len(nibbles)
    value = sum(n << (width * i) for i, n in enumerate(reversed(nibbles)))
    offset = 2 ** (width * N - 1)
    return value - offset

def magellan_encode(*values):
    """
    Encodes values into a Magellan command packet.
    This follows the nibble encoding table on page 5 of the guide.
    Returns bytes, as required by pyserial in Python 3.
    """
    res = []
    for v in values:
        if isinstance(v, str):
            res.append(v)
        elif isinstance(v, int):
            assert 0 <= v <= 15
            # Set parity bits (bits 4 and 5)
            v |= (3 + (bitcount(v) & 1)) << 4
            res.append(chr(v))
        else:
            raise TypeError("Invalid type for encoding")
    
    return (''.join(res) + "\r").encode('ascii')


class Magellan:
    """A class to manage communication with a Magellan/SpaceMouse device."""
    def __init__(self, data_callback=None, log_callback=None):
        self.ser = None
        self.is_running = False
        self._buffer = b''
        self.compressed = True # Default to compressed (Turbo) mode

        # Callbacks to update the UI
        self.data_callback = data_callback
        self.log_callback = log_callback
        
    def connect(self, comport):
        """Establish serial connection and initialize the device."""
        if self.is_running:
            return True
        try:
            self.log(f"--> Connecting to {comport}...")
            # Settings from manual page 10: 9600 baud, 8 data bits, 2 stop bits, RTS/CTS
            self.ser = serial.Serial(port=comport, baudrate=9600, stopbits=serial.STOPBITS_TWO, rtscts=True, timeout=1.0)
            self._initialize_device()
            self.is_running = True
            self.log(f"<-- Connected successfully.")
            return True
        except serial.SerialException as e:
            self.log(f"<-- ERROR: Failed to open {comport}: {e}")
            self.ser = None
            return False

    def _initialize_device(self):
        """Send initialization sequence to the device."""
        self.ser.reset_input_buffer()
        # Set data rate: 40ms interval (p <max> <min>, page 7)
        self.send_command(magellan_encode('p', 1, 1), "Set period to 40ms")
        time.sleep(0.05)
        # Set compressed mode (c <nibble1> <nibble2>, page 6)
        # <nibble1>=0b0011 (no mode change), <nibble2>=0b0101 (compress=1)
        self.send_command(magellan_encode('c', 0b0011, 0b0101), "Enable compressed mode")
        
        time.sleep(0.05)
        self.ser.reset_input_buffer()
        time.sleep(0.20)

        self.send_command(magellan_encode('z'), "Zeroing device")


    def send_command(self, command_bytes, description=""):
        """Sends a command and logs it."""
        if self.ser and self.ser.is_open:
            self.ser.write(command_bytes)
            self.log(f"--> CMD: {command_bytes.decode('ascii').strip()} ({description})")

    def disconnect(self):
        """Stops the reading thread and closes the serial port."""
        if self.is_running:
            self.log("--> Disconnecting...")
        self.is_running = False
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.ser = None

    def read_loop(self):
        """Continuously reads from the serial port in a dedicated thread."""
        while self.is_running:
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
                if not chunk:
                    continue
                self._buffer += chunk
                
                while b'\r' in self._buffer:
                    pos = self._buffer.find(b'\r')
                    packet = self._buffer[:pos]
                    self._buffer = self._buffer[pos+1:]
                    if packet:
                        self.dispatch_packet(packet)
            except serial.SerialException:
                self.log("<-- ERROR: Device disconnected or serial error.")
                self.disconnect()
            except Exception as e:
                self.log(f"<-- ERROR: An unexpected error occurred: {e}")
                self.disconnect()
        self.log("<-- Communication stopped.")

    def dispatch_packet(self, packet):
        """Decodes a received packet and triggers the appropriate callback."""
        try:
            ptype = chr(packet[0])
            data = packet[1:]
            self.log(f"<-- RCV: {packet.decode('ascii', errors='ignore')}")

            if ptype == 'd' and self.data_callback:
                if self.compressed:
                    # 6-bit nibbles, 2 per axis (12 bytes total data + 2 checksum)
                    nibbles = [b & 0x3f for b in data]
                    if len(nibbles) >= 12:
                        values = [decode_nibbles(val, width=6) for val in blocks(2, nibbles[:12])]
                        self.data_callback('data', values)
                else:
                    # 4-bit nibbles, 4 per axis (24 bytes total data)
                    nibbles = [b & 0x0f for b in data]
                    if len(nibbles) >= 24:
                        values = [decode_nibbles(val, width=4) for val in blocks(4, nibbles)]
                        self.data_callback('data', values)
            elif ptype == 'k': # Keyboard packet (page 5)
                # Further decoding could be added here for button presses
                pass
        except Exception as e:
            self.log(f"<-- ERROR: Failed to dispatch packet {packet}: {e}")
    
    def log(self, message):
        """Utility to send log messages to the UI thread-safely."""
        if self.log_callback:
            self.log_callback(message)

# =============================================================================
# USBIP IMPLEMENTATION (Self-contained minimal server and HID SpaceMouse)
# =============================================================================

# Directions
USBIP_DIR_OUT = 0
USBIP_DIR_IN = 1


def _recv_all(sock, length):
    if length == 0:
        return b''
    data = bytearray()
    while len(data) < length:
        try:
            packet = sock.recv(length - len(data))
        except OSError:
            return None
        if not packet:
            return None
        data.extend(packet)
    return bytes(data)


class BaseStructure:
    _byte_order_ = '>'
    _fields_ = []

    def __init__(self, **kwargs):
        self.init_from_dict(**kwargs)
        for field in self._fields_:
            if len(field) > 2 and not hasattr(self, field[0]):
                setattr(self, field[0], field[2])

    def init_from_dict(self, **kwargs):
        for key, value in kwargs.items():
            setattr(self, key, value)

    def size(self):
        return struct.calcsize(self.format())

    def format(self):
        pack_format = self._byte_order_
        for field in self._fields_:
            if isinstance(field[1], BaseStructure):
                pack_format += str(field[1].size()) + 's'
            else:
                pack_format += field[1]
        return pack_format

    def pack(self):
        values = []
        for field in self._fields_:
            value = getattr(self, field[0], 0)
            if isinstance(field[1], BaseStructure):
                values.append(value.pack())
            else:
                values.append(value)
        return struct.pack(self.format(), *values)

    def unpack(self, buf):
        values = struct.unpack(self.format(), buf)
        keys_vals = {}
        for i, val in enumerate(values):
            keys_vals[self._fields_[i][0]] = val
        self.init_from_dict(**keys_vals)


class USBIPHeader(BaseStructure):
    _byte_order_ = '>'
    _fields_ = [('version', 'H', 0x0111), ('command', 'H'), ('status', 'I')]


class USBInterface(BaseStructure):
    _byte_order_ = '>'
    _fields_ = [
        ('bInterfaceClass', 'B'),
        ('bInterfaceSubClass', 'B'),
        ('bInterfaceProtocol', 'B'),
        ('align', 'B', 0),
    ]


class OP_REP_DevList(BaseStructure):
    _byte_order_ = '>'
    _fields_ = [
        ('base', USBIPHeader()),
        ('nExportedDevice', 'I'),
        ('usbPath', '256s'),
        ('busID', '32s'),
        ('busnum', 'I'),
        ('devnum', 'I'),
        ('speed', 'I'),
        ('idVendor', 'H'),
        ('idProduct', 'H'),
        ('bcdDevice', 'H'),
        ('bDeviceClass', 'B'),
        ('bDeviceSubClass', 'B'),
        ('bDeviceProtocol', 'B'),
        ('bConfigurationValue', 'B'),
        ('bNumConfigurations', 'B'),
        ('bNumInterfaces', 'B'),
        ('interfaces', USBInterface()),
    ]


class OP_REP_Import(BaseStructure):
    _byte_order_ = '>'
    _fields_ = [
        ('base', USBIPHeader()),
        ('usbPath', '256s'),
        ('busID', '32s'),
        ('busnum', 'I'),
        ('devnum', 'I'),
        ('speed', 'I'),
        ('idVendor', 'H'),
        ('idProduct', 'H'),
        ('bcdDevice', 'H'),
        ('bDeviceClass', 'B'),
        ('bDeviceSubClass', 'B'),
        ('bDeviceProtocol', 'B'),
        ('bConfigurationValue', 'B'),
        ('bNumConfigurations', 'B'),
        ('bNumInterfaces', 'B'),
    ]


class USBIP_RET_Submit(BaseStructure):
    _byte_order_ = '>'
    _fields_ = [
        ('command', 'I'),
        ('seqnum', 'I'),
        ('devid', 'I', 0),
        ('direction', 'I', 0),
        ('ep', 'I', 0),
        ('status', 'I'),
        ('actual_length', 'I'),
        ('start_frame', 'I', 0),
        ('number_of_packets', 'I', 0xFFFFFFFF),
        ('error_count', 'I'),
        ('padding', 'Q', 0),
    ]

    def pack(self):
        packed_data = BaseStructure.pack(self)
        if hasattr(self, 'data') and self.data:
            packed_data += self.data
        return packed_data


class USBIP_CMD_Submit(BaseStructure):
    _byte_order_ = '>'
    _fields_ = [
        ('command', 'I'),
        ('seqnum', 'I'),
        ('devid', 'I'),
        ('direction', 'I'),
        ('ep', 'I'),
        ('transfer_flags', 'I'),
        ('transfer_buffer_length', 'I'),
        ('start_frame', 'I'),
        ('number_of_packets', 'I'),
        ('interval', 'I'),
        ('setup', '8s'),
    ]


class StandardDeviceRequest(BaseStructure):
    _byte_order_ = '<'
    _fields_ = [
        ('bmRequestType', 'B'),
        ('bRequest', 'B'),
        ('wValue', 'H'),
        ('wIndex', 'H'),
        ('wLength', 'H'),
    ]


class DeviceDescriptor(BaseStructure):
    _byte_order_ = '<'
    _fields_ = [
        ('bLength', 'B', 18),
        ('bDescriptorType', 'B', 1),
        ('bcdUSB', 'H', 0x0200),
        ('bDeviceClass', 'B'),
        ('bDeviceSubClass', 'B'),
        ('bDeviceProtocol', 'B'),
        ('bMaxPacketSize0', 'B'),
        ('idVendor', 'H'),
        ('idProduct', 'H'),
        ('bcdDevice', 'H'),
        ('iManufacturer', 'B'),
        ('iProduct', 'B'),
        ('iSerialNumber', 'B'),
        ('bNumConfigurations', 'B'),
    ]


class DeviceConfiguration(BaseStructure):
    _byte_order_ = '<'
    _fields_ = [
        ('bLength', 'B', 9),
        ('bDescriptorType', 'B', 2),
        ('wTotalLength', 'H'),
        ('bNumInterfaces', 'B'),
        ('bConfigurationValue', 'B', 1),
        ('iConfiguration', 'B', 0),
        ('bmAttributes', 'B', 0x80),
        ('bMaxPower', 'B'),
    ]


class InterfaceDescriptor(BaseStructure):
    _byte_order_ = '<'
    _fields_ = [
        ('bLength', 'B', 9),
        ('bDescriptorType', 'B', 4),
        ('bInterfaceNumber', 'B', 0),
        ('bAlternateSetting', 'B', 0),
        ('bNumEndpoints', 'B', 1),
        ('bInterfaceClass', 'B'),
        ('bInterfaceSubClass', 'B'),
        ('bInterfaceProtocol', 'B'),
        ('iInterface', 'B', 0),
    ]


class EndpointDescriptor(BaseStructure):
    _byte_order_ = '<'
    _fields_ = [
        ('bLength', 'B', 7),
        ('bDescriptorType', 'B', 5),
        ('bEndpointAddress', 'B'),
        ('bmAttributes', 'B'),
        ('wMaxPacketSize', 'H'),
        ('bInterval', 'B'),
    ]


class USBRequest:
    def __init__(self, **kwargs):
        for key, value in kwargs.items():
            setattr(self, key, value)


class USBDevice:
    def __init__(self):
        self.generate_raw_configuration()
        self.connection = None

    def generate_raw_configuration(self):
        all_configurations = bytearray()
        for configuration in self.configurations:
            all_configurations.extend(configuration.pack())
            for interface in configuration.interfaces:
                for interface_alternative in interface:
                    all_configurations.extend(interface_alternative.pack())
                    if hasattr(interface_alternative, 'class_descriptor'):
                        all_configurations.extend(interface_alternative.class_descriptor.pack())
                    for endpoint in interface_alternative.endpoints:
                        all_configurations.extend(endpoint.pack())
        self.all_configurations = all_configurations

    def send_usb_ret(self, usb_req, usb_res, usb_len, status=0):
        if self.connection:
            self.connection.sendall(
                USBIP_RET_Submit(
                    command=0x3,
                    seqnum=usb_req.seqnum,
                    status=status,
                    actual_length=usb_len,
                    data=usb_res,
                ).pack()
            )

    def handle_get_descriptor(self, control_req, usb_req):
        descriptor_type, descriptor_index = control_req.wValue.to_bytes(length=2, byteorder='big')
        if descriptor_type == 0x01:  # Device
            ret = self.device_descriptor.pack()
            self.send_usb_ret(usb_req, ret, len(ret))
            return True
        elif descriptor_type == 0x02:  # Configuration
            ret = self.all_configurations[: control_req.wLength]
            self.send_usb_ret(usb_req, ret, len(ret))
            return True
        elif descriptor_type == 0x03:  # String
            if descriptor_index < len(self.string_descriptors):
                ret = self.string_descriptors[descriptor_index]
                self.send_usb_ret(usb_req, ret, len(ret))
                return True
        return False

    def handle_set_configuration(self, control_req, usb_req):
        self.send_usb_ret(usb_req, b'', 0)
        return True

    def handle_usb_control(self, usb_req):
        control_req = StandardDeviceRequest()
        control_req.unpack(usb_req.setup)
        handled = False
        if control_req.bmRequestType == 0x80:  # IN, Device to Host
            if control_req.bRequest == 0x06:  # GET_DESCRIPTOR
                handled = self.handle_get_descriptor(control_req, usb_req)
        elif control_req.bmRequestType == 0x00:  # OUT, Host to Device
            if control_req.bRequest == 0x09:  # SET_CONFIGURATION
                handled = self.handle_set_configuration(control_req, usb_req)
            elif control_req.bRequest == 0x00:
                self.send_usb_ret(usb_req, b'', 0)
                handled = True

        if not handled:
            self.handle_device_specific_control(control_req, usb_req)

    def handle_usb_request(self, usb_req):
        if usb_req.ep == 0:
            self.handle_usb_control(usb_req)
        else:
            self.handle_data(usb_req)

    # Abstract-like placeholders. Concrete device sets these attributes/methods.
    configurations = []
    device_descriptor = None
    string_descriptors = []

    def handle_data(self, usb_req):
        raise NotImplementedError

    def handle_device_specific_control(self, control_req, usb_req):
        raise NotImplementedError


class USBContainer:
    def __init__(self):
        self.usb_devices = []
        self.running = False
        self.server_socket = None

    def add_usb_device(self, usb_device):
        self.usb_devices.append(usb_device)

    def handle_attach(self):
        usb_dev = self.usb_devices[0]
        dd = usb_dev.device_descriptor
        return OP_REP_Import(
            base=USBIPHeader(command=3, status=0),
            usbPath=b'/sys/devices/usb1/1-1',
            busID=b'1-1',
            busnum=1,
            devnum=2,
            speed=2,
            idVendor=dd.idVendor,
            idProduct=dd.idProduct,
            bcdDevice=dd.bcdDevice,
            bDeviceClass=dd.bDeviceClass,
            bDeviceSubClass=dd.bDeviceSubClass,
            bDeviceProtocol=dd.bDeviceProtocol,
            bConfigurationValue=usb_dev.configurations[0].bConfigurationValue,
            bNumConfigurations=dd.bNumConfigurations,
            bNumInterfaces=usb_dev.configurations[0].bNumInterfaces,
        )

    def handle_device_list(self):
        usb_dev = self.usb_devices[0]
        dd = usb_dev.device_descriptor
        intf = usb_dev.configurations[0].interfaces[0][0]
        return OP_REP_DevList(
            base=USBIPHeader(command=5, status=0),
            nExportedDevice=1,
            usbPath=b'/sys/devices/usb1/1-1',
            busID=b'1-1',
            busnum=1,
            devnum=2,
            speed=2,
            idVendor=dd.idVendor,
            idProduct=dd.idProduct,
            bcdDevice=dd.bcdDevice,
            bDeviceClass=dd.bDeviceClass,
            bDeviceSubClass=dd.bDeviceSubClass,
            bDeviceProtocol=dd.bDeviceProtocol,
            bConfigurationValue=usb_dev.configurations[0].bConfigurationValue,
            bNumConfigurations=dd.bNumConfigurations,
            bNumInterfaces=usb_dev.configurations[0].bNumInterfaces,
            interfaces=USBInterface(
                bInterfaceClass=intf.bInterfaceClass,
                bInterfaceSubClass=intf.bInterfaceSubClass,
                bInterfaceProtocol=intf.bInterfaceProtocol,
            ),
        )

    def shutdown(self):
        self.running = False
        if self.server_socket:
            try:
                self.server_socket.close()
            except OSError:
                pass
            self.server_socket = None

    def run(self, ip='0.0.0.0', port=3240):
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server_socket.bind((ip, port))
        self.server_socket.listen()
        self.running = True

        while self.running:
            try:
                conn, addr = self.server_socket.accept()
            except OSError:
                break
            attached = False
            while self.running:
                try:
                    if not attached:
                        data = _recv_all(conn, 8)
                        if not data:
                            break
                        req = USBIPHeader()
                        req.unpack(data)
                        if req.command == 0x8005:  # OP_REQ_DEVLIST
                            conn.sendall(self.handle_device_list().pack())
                        elif req.command == 0x8003:  # OP_REQ_IMPORT
                            _busid = _recv_all(conn, 32)
                            if not _busid:
                                break
                            conn.sendall(self.handle_attach().pack())
                            attached = True
                    else:
                        cmd = USBIP_CMD_Submit()
                        cmd_header_data = _recv_all(conn, cmd.size())
                        if not cmd_header_data:
                            break
                        cmd.unpack(cmd_header_data)

                        transfer_buffer = None
                        if cmd.direction == USBIP_DIR_OUT:
                            transfer_buffer = _recv_all(conn, cmd.transfer_buffer_length)
                            if transfer_buffer is None:
                                break

                        usb_req = USBRequest(
                            seqnum=cmd.seqnum,
                            devid=cmd.devid,
                            direction=cmd.direction,
                            ep=cmd.ep,
                            flags=cmd.transfer_flags,
                            numberOfPackets=cmd.number_of_packets,
                            interval=cmd.interval,
                            setup=cmd.setup,
                            transfer_buffer=transfer_buffer,
                        )
                        self.usb_devices[0].connection = conn
                        self.usb_devices[0].handle_usb_request(usb_req)
                except (ConnectionResetError, BrokenPipeError):
                    break
                except Exception:
                    break
            try:
                conn.close()
            except Exception:
                pass


class HIDDescriptor(BaseStructure):
    _byte_order_ = '<'
    _fields_ = [
                # Standard HID class descriptor header
                # bLength: size of this descriptor in bytes (9 for HID descriptor)
                ('bLength', 'B', 9),
                # bDescriptorType: HID (0x21)
                ('bDescriptorType', 'B', 0x21),
                # bcdHID: HID Class Specification release number in BCD (1.11)
                ('bcdHID', 'H', 0x0111),
                # bCountryCode: Hardware target country (0 = not localized)
                ('bCountryCode', 'B', 0),
                # bNumDescriptors: Number of subordinate descriptors (we use 1: Report)
                ('bNumDescriptors', 'B', 1),
                # bDescriptorType1: Type of subordinate descriptor = Report (0x22)
                ('bDescriptorType1', 'B', 0x22),
                # wDescriptorLength: Total length of the HID Report Descriptor (filled below)
                ('wDescriptorLength', 'H'),
    ]


"""
HID report descriptor for a 3Dconnexion SpaceMouse Pro–compatible HID device.

Report layout (high level):
    - Report ID 0x01 (Input): 3 axes Translation (X, Y, Z), each 16-bit signed
    - Report ID 0x02 (Input): 3 axes Rotation (Rx, Ry, Rz), each 16-bit signed
    - Report ID 0x03 (Input): Button bits and additional inputs (minimal subset)
    - Report ID 0x04 (Output): LED control (caps/num/scroll style indicator subset)
    - Report IDs 0x05.. vendor-defined Feature reports (as seen on original devices)

Notes:
    - Usage Page 0x01 (Generic Desktop), Usage 0x08 (Multi-axis Controller)
    - Logical/Physical min/max chosen to match 3Dx ranges; host scales to app use.
    - This subset is sufficient for most 3DxWare usages over USB/IP.
"""
DESC_HID_REPORT = bytes([
        # Usage Page (Generic Desktop), Usage (Multi-axis Controller), Collection (Application)
        0x05, 0x01, 0x09, 0x08, 0xA1, 0x01,

        # Collection (Physical) – Report ID 1: Translation X/Y/Z as 16-bit signed
        0xA1, 0x00,              # Collection(Physical)
        0x85, 0x01,              #   Report ID 1
        0x16, 0xA2, 0xFE,        #   Logical Minimum  -350, (0xFEA2)
        0x26, 0x5E, 0x01,        #   Logical Maximum  +350, (0x015E)
        0x36, 0x88, 0xFA,        #   Physical Minimum -1400 (example scaling)
        0x46, 0x78, 0x05,        #   Physical Maximum +1400
        0x55, 0x0C,              #   Unit Exponent -4
        0x65, 0x11,              #   Unit (SI Linear)
        0x09, 0x30,              #   Usage X
        0x09, 0x31,              #   Usage Y
        0x09, 0x32,              #   Usage Z
        0x75, 0x10,              #   Report Size 16
        0x95, 0x03,              #   Report Count 3
        0x81, 0x06,              #   Input (Data, Var, Rel)
        0xC0,                    # End Collection (Physical)

        # Collection (Physical) – Report ID 2: Rotation Rx/Ry/Rz as 16-bit signed
        0xA1, 0x00,              # Collection(Physical)
        0x85, 0x02,              #   Report ID 2
        0x09, 0x33,              #   Usage Rx
        0x09, 0x34,              #   Usage Ry
        0x09, 0x35,              #   Usage Rz
        0x75, 0x10,              #   Report Size 16
        0x95, 0x03,              #   Report Count 3
        0x81, 0x06,              #   Input (Data, Var, Rel)
        0xC0,                    # End Collection (Physical)

        # Collection (Logical) – Report ID 3: Basic button bits (subset)
        0xA1, 0x02,              # Collection(Logical)
        0x85, 0x03,              #   Report ID 3
        0x05, 0x01,              #   Usage Page (Generic Desktop)
        0x05, 0x09,              #   Usage Page (Button)
        0x19, 0x01,              #   Usage Minimum (Button 1)
        0x29, 0x03,              #   Usage Maximum (Button 3)
        0x15, 0x00,              #   Logical Min 0
        0x25, 0x01,              #   Logical Max 1
        0x35, 0x00, 0x45, 0x01,  #   Physical Min 0, Max 1
        0x75, 0x01, 0x95, 0x03,  #   3 button bits
        0x81, 0x02,              #   Input (Data, Var, Abs)
        0x95, 0x01, 0x81, 0x03,  #   1 padding bit (Const)
        0x19, 0x05, 0x29, 0x06,  #   Buttons 5..6
        0x95, 0x02, 0x81, 0x02,  #   2 button bits
        0x95, 0x02, 0x81, 0x03,  #   2 padding bits
        0x09, 0x09,              #   Button 9
        0x95, 0x01, 0x81, 0x02,  #   1 button bit
        0x95, 0x03, 0x81, 0x03,  #   3 padding bits
        0x19, 0x0D, 0x29, 0x10,  #   Buttons 13..16
        0x95, 0x04, 0x81, 0x02,  #   4 button bits
        0x95, 0x06, 0x81, 0x03,  #   padding
        0x19, 0x17, 0x29, 0x1B,  #   Buttons 23..27
        0x95, 0x05, 0x81, 0x02,  #   5 button bits
        0x95, 0x15, 0x81, 0x03,  #   padding to byte boundary
        0xC0,                    # End Collection (Logical)

        # Collection (Logical) – Report ID 4: LED outputs (subset)
        0xA1, 0x02,              # Collection(Logical)
        0x85, 0x04,              #   Report ID 4 (Output)
        0x05, 0x08,              #   Usage Page (LEDs)
        0x09, 0x4B,              #   Usage: Generic LED
        0x15, 0x00, 0x25, 0x01,  #   0/1
        0x95, 0x01, 0x75, 0x01,  #   1 bit
        0x91, 0x02,              #   Output (Data, Var, Abs)
        0x95, 0x01, 0x75, 0x07,  #   padding
        0x91, 0x03,              #   Output (Const)
        0xC0,                    # End Collection (Logical)

        # Vendor-defined feature reports (IDs 5..)
        0x06, 0x00, 0xFF,        # Usage Page (Vendor-defined 0xFF00)
        0x09, 0x01, 0xA1, 0x02,  # Usage 0x01, Collection(Logical)
        0x15, 0x80, 0x25, 0x7F,  # Logical Min/Max (-128..127)
        0x75, 0x08,              # Report Size 8
        0x09, 0x3A, 0xA1, 0x02,  # Usage 0x3A, Collection(Logical)
        0x85, 0x05, 0x09, 0x20,  # Report ID 5, Usage 0x20
        0x95, 0x01, 0xB1, 0x02,  # Feature (Data, Var, Abs)
        0xC0,                    # End Collection
        0xA1, 0x02, 0x85, 0x06, 0x09, 0x21, 0x95, 0x01, 0xB1, 0x02, 0xC0,
        0xA1, 0x02, 0x85, 0x07, 0x09, 0x22, 0x95, 0x01, 0xB1, 0x02, 0xC0,
        0xA1, 0x02, 0x85, 0x08, 0x09, 0x23, 0x95, 0x07, 0xB1, 0x02, 0xC0,
        0xA1, 0x02, 0x85, 0x09, 0x09, 0x24, 0x95, 0x07, 0xB1, 0x02, 0xC0,
        0xA1, 0x02, 0x85, 0x0A, 0x09, 0x25, 0x95, 0x07, 0xB1, 0x02, 0xC0,
        0xA1, 0x02, 0x85, 0x0B, 0x09, 0x26, 0x95, 0x01, 0xB1, 0x02, 0xC0,
        0xA1, 0x02, 0x85, 0x13, 0x09, 0x2E, 0x95, 0x01, 0xB1, 0x02, 0xC0,
        0xA1, 0x02, 0x85, 0x14, 0x09, 0x2F, 0x95, 0x04, 0xB1, 0x02, 0xC0,
        0xA1, 0x02, 0x85, 0x15, 0x09, 0x30, 0x95, 0x01, 0xB1, 0x02, 0xC0,
        0xA1, 0x02, 0x85, 0x16, 0x19, 0x01, 0x29, 0x1F, 0x15, 0x00, 0x25, 0x01,
        0x35, 0x00, 0x45, 0x01, 0x75, 0x01, 0x95, 0x1F, 0x81, 0x02, 0x95, 0x01,
        0x81, 0x03, 0xC0,        # Inputs and padding
        0xC0, 0xC0,              # End Collections
])


magellan_device_descriptor = DeviceDescriptor(
    bDeviceClass=0,
    bDeviceSubClass=0,
    bDeviceProtocol=0,
    bMaxPacketSize0=64,
    idVendor=0x046D,
    idProduct=0xC62B,
    bcdDevice=0x0100,
    iManufacturer=1,
    iProduct=2,
    iSerialNumber=0,
    bNumConfigurations=1,
)


hid_class_descriptor = HIDDescriptor(wDescriptorLength=len(DESC_HID_REPORT))
endpoint_in = EndpointDescriptor(bEndpointAddress=0x81, bmAttributes=0x03, wMaxPacketSize=64, bInterval=1)
interface_descriptor = InterfaceDescriptor(
    bNumEndpoints=1, bInterfaceClass=3, bInterfaceSubClass=0, bInterfaceProtocol=0
)
interface_descriptor.class_descriptor = hid_class_descriptor
interface_descriptor.endpoints = [endpoint_in]
interface_alternative = [interface_descriptor]
total_len = (
    DeviceConfiguration().size()
    + InterfaceDescriptor().size()
    + HIDDescriptor().size()
    + EndpointDescriptor().size()
)
magellan_configuration = DeviceConfiguration(wTotalLength=total_len, bNumInterfaces=1, bMaxPower=250)
magellan_configuration.interfaces = [interface_alternative]


class MagellanUsbDevice(USBDevice):
    configurations = [magellan_configuration]
    device_descriptor = magellan_device_descriptor
    string_descriptors = [
        b"\x04\x03\x09\x04",  # Lang: US English
        b"\x0a\x03F\x00a\x00k\x00e\x00",  # "Fake"
        b"\x1c\x03S\x00p\x00a\x00c\x00e\x00M\x00o\x00u\x00s\x00e\x00 \x00P\x00r\x00o\x00",
    ]

    def __init__(self):
        super().__init__()
        self.report_queue = queue.Queue()

    def handle_data(self, usb_req):
        # Interrupt IN endpoint 1, host polling
        if usb_req.ep == 1 and usb_req.direction == USBIP_DIR_IN:
            try:
                report_id, data_bytes = self.report_queue.get(timeout=0.02)
                full_report = bytes([report_id]) + data_bytes
                self.send_usb_ret(usb_req, full_report, len(full_report))
            except queue.Empty:
                zero_motion_report = b"\x01\x00\x00\x00\x00\x00\x00"
                self.send_usb_ret(usb_req, zero_motion_report, len(zero_motion_report))
        else:
            self.send_usb_ret(usb_req, b'', 0, 0)

    def handle_device_specific_control(self, control_req, usb_req):
        req_type = control_req.bmRequestType
        req = control_req.bRequest

        if req_type == 0x81 and req == 0x06:  # GET_DESCRIPTOR (Class)
            descriptor_type, descriptor_index = control_req.wValue.to_bytes(length=2, byteorder='big')
            if descriptor_type == 0x22:  # HID report descriptor
                self.send_usb_ret(usb_req, DESC_HID_REPORT, len(DESC_HID_REPORT))
                return
        elif req_type == 0xA1 and req == 0x01:  # GET_REPORT
            report_type, report_id = control_req.wValue.to_bytes(length=2, byteorder='big')
            if report_type == 3 and report_id == 8:  # Feature report id 8
                report_data = bytes([8]) + bytearray(7)
                self.send_usb_ret(usb_req, report_data, len(report_data))
                return
        elif req_type == 0x21 and req == 0x0A:  # SET_IDLE
            self.send_usb_ret(usb_req, b'', 0)
            return
        elif req_type == 0x21 and req == 0x09:  # SET_REPORT
            self.send_usb_ret(usb_req, b'', 0)
            return

        self.send_usb_ret(usb_req, b'', 0, 0)

# =============================================================================
# TKINTER UI APPLICATION
# =============================================================================

class MagellanApp(tk.Tk):
    def __init__(self, magellan_controller):
        super().__init__()
        self.magellan = magellan_controller

        # Threads and server state
        self.device_thread = None
        self.usbip_container = None
        self.usbip_device = None
        self.usbip_thread = None
        self.usbip_running = False

        # Window
        self.title("🚀 Magellan SpaceMouse Control Center")
        self.geometry("800x700")
        self.minsize(600, 500)

        # Theme
        self.theme = {
            'app_bg': '#f5f7fa',
            'surface': '#ffffff',
            'surface_alt': '#f0f3f6',
            'border': '#dfe6ea',
            'text': '#1f2937',
            'text_muted': '#6b7280',
            'primary': '#1f2937',
            'on_primary': '#e5e7eb',
            'accent': '#2563eb',
            'accent_active': '#1d4ed8',
            'secondary': '#9b59b6',
            'success': '#2ecc71',
            'warning': '#f39c12',
            'danger': '#e74c3c',
        }

        # ttk styling
        self.configure(bg=self.theme['app_bg'])
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('.', background=self.theme['app_bg'], foreground=self.theme['text'])
        style.configure('App.TFrame', background=self.theme['app_bg'])
        style.configure('Card.TFrame', background=self.theme['surface'])
        style.configure('TLabelframe', background=self.theme['surface'])
        style.configure('Card.TLabelframe', background=self.theme['surface'], bordercolor=self.theme['border'])
        style.configure('Card.TLabelframe.Label', background=self.theme['surface'], foreground=self.theme['text'])
        style.configure('TNotebook', background=self.theme['app_bg'], borderwidth=0)
        style.configure('TNotebook.Tab', background=self.theme['surface_alt'], foreground=self.theme['text_muted'], padding=(14, 8))
        style.map('TNotebook.Tab',
                  background=[('selected', self.theme['surface']), ('active', self.theme['surface'])],
                  foreground=[('selected', self.theme['text']), ('active', self.theme['text'])])
        style.configure('Title.TLabel', font=('Segoe UI', 12, 'bold'), background=self.theme['app_bg'], foreground=self.theme['text'])
        style.configure('Status.TLabel', font=('Segoe UI', 10), background=self.theme['primary'], foreground=self.theme['on_primary'], padding=5)
        style.configure('Data.TLabel', font=('Consolas', 11), background=self.theme['surface'], foreground=self.theme['text'], padding=3)
        style.configure('TButton', background=self.theme['surface_alt'], relief='flat', borderwidth=1)
        style.map('TButton', background=[('active', self.theme['surface'])])
        style.configure('Command.TButton', font=('Segoe UI', 9), background=self.theme['surface_alt'])
        style.map('Command.TButton', background=[('active', self.theme['surface'])])
        style.configure('Accent.TButton', font=('Segoe UI', 10, 'bold'), background=self.theme['accent'], foreground=self.theme['on_primary'])
        style.map('Accent.TButton', background=[('active', self.theme['accent_active'])], foreground=[('active', self.theme['on_primary'])])
        style.configure('TEntry', fieldbackground=self.theme['surface'], background=self.theme['surface'], foreground=self.theme['text'])
        style.map('TEntry', fieldbackground=[('disabled', self.theme['surface_alt']), ('readonly', self.theme['surface'])])
        style.configure('TCombobox', fieldbackground=self.theme['surface'], background=self.theme['surface'], foreground=self.theme['text'], padding=4)
        style.map('TCombobox',
                  fieldbackground=[('readonly', self.theme['surface']), ('disabled', self.theme['surface_alt'])],
                  foreground=[('readonly', self.theme['text'])],
                  background=[('active', self.theme['surface'])])

        self.protocol("WM_DELETE_WINDOW", self.on_closing)

        # UI state
        self.port_var = tk.StringVar()
        self.status_var = tk.StringVar(value="🔴 Disconnected")
        self.data_vars = [tk.StringVar(value=f"{axis}: 0") for axis in ["Tx", "Ty", "Tz", "Rx", "Ry", "Rz"]]
        self.log_queue = deque(maxlen=100)
        self.current_values = [0] * 6
        self.usbip_port_var = tk.IntVar(value=3240)

        # Notebook and tabs
        self.notebook = ttk.Notebook(self, style='TNotebook')
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)
        self.create_main_tab()
        self.create_visualization_tab()
        self.create_settings_tab()
        self.update_ports_list()

        # Auto-start USB/IP server on startup so clients can attach immediately
        self.after(200, self.start_usbip)

    def create_main_tab(self):
        main_frame = ttk.Frame(self.notebook, padding="15", style='App.TFrame')
        self.notebook.add(main_frame, text="🎮 Control")
        main_frame.rowconfigure(2, weight=1)
        main_frame.columnconfigure(0, weight=1)

        header_frame = ttk.Frame(main_frame, style='App.TFrame')
        header_frame.grid(row=0, column=0, sticky="ew", pady=(0, 20))
        header_frame.columnconfigure(1, weight=1)

        ttk.Label(header_frame, text="SpaceMouse Control Center", style='Title.TLabel').grid(row=0, column=0, sticky="w")
        status_frame = ttk.Frame(header_frame, style='App.TFrame')
        status_frame.grid(row=0, column=1, sticky="e")
        self.status_label = ttk.Label(status_frame, textvariable=self.status_var, style='Status.TLabel')
        self.status_label.pack(side=tk.RIGHT, padx=(10, 0))

        conn_frame = ttk.LabelFrame(main_frame, text="🔌 Device Connection", padding="10", style='Card.TLabelframe')
        conn_frame.grid(row=1, column=0, sticky="ew", pady=(0, 15))
        conn_frame.columnconfigure(1, weight=1)
        ttk.Label(conn_frame, text="COM Port:", font=('Segoe UI', 9, 'bold')).grid(row=0, column=0, sticky="w", padx=(0, 10))
        self.port_combo = ttk.Combobox(conn_frame, textvariable=self.port_var, state="readonly", width=15, font=('Consolas', 9))
        self.port_combo.grid(row=0, column=1, sticky="ew", padx=(0, 10))
        self.connect_btn = ttk.Button(conn_frame, text="🔗 Connect", command=self.toggle_connection, style='Accent.TButton')
        self.connect_btn.grid(row=0, column=2, padx=(0, 10))
        ttk.Button(conn_frame, text="🔄 Refresh", command=self.update_ports_list).grid(row=0, column=3)

        dc_frame = ttk.Frame(main_frame, style='App.TFrame')
        dc_frame.grid(row=2, column=0, sticky="nsew", pady=(0, 15))
        dc_frame.columnconfigure(0, weight=1)
        dc_frame.columnconfigure(1, weight=1)
        dc_frame.rowconfigure(0, weight=1)

        data_frame = ttk.LabelFrame(dc_frame, text="📊 Real-time Data", padding="10", style='Card.TLabelframe')
        data_frame.grid(row=0, column=0, sticky="nsew", padx=(0, 10))
        ttk.Label(data_frame, text="Translation:", font=('Segoe UI', 9, 'bold')).grid(row=0, column=0, sticky="w", pady=(0, 5))
        for i in range(3):
            ttk.Label(data_frame, textvariable=self.data_vars[i], style='Data.TLabel').grid(row=i+1, column=0, sticky="ew", pady=1, padx=(10, 0))
        ttk.Label(data_frame, text="Rotation:", font=('Segoe UI', 9, 'bold')).grid(row=4, column=0, sticky="w", pady=(10, 5))
        for i in range(3, 6):
            ttk.Label(data_frame, textvariable=self.data_vars[i], style='Data.TLabel').grid(row=i+2, column=0, sticky="ew", pady=1, padx=(10, 0))

        cmd_frame = ttk.LabelFrame(dc_frame, text="🎛️ Device Commands", padding="10", style='Card.TLabelframe')
        cmd_frame.grid(row=0, column=1, sticky="nsew")
        ttk.Button(cmd_frame, text="🔊 Beep Device",
                   command=lambda: self.magellan.send_command(magellan_encode('b', 0b1100), "Beep 500ms"),
                   style='Command.TButton').pack(pady=(0, 10), fill="x")
        ttk.Button(cmd_frame, text="🎯 Zero Device",
                   command=lambda: self.magellan.send_command(magellan_encode('z'), "Zeroing"),
                   style='Command.TButton').pack(pady=(0, 10), fill="x")
        ttk.Separator(cmd_frame, orient='horizontal').pack(fill='x', pady=10)
        info_text = "Use the SpaceMouse to control\n3D applications with 6DOF input.\n\nTranslation: X, Y, Z movement\nRotation: Roll, Pitch, Yaw"
        ttk.Label(cmd_frame, text=info_text, justify=tk.LEFT, font=('Segoe UI', 8), foreground=self.theme['text_muted']).pack(pady=(0, 10))

        log_frame = ttk.LabelFrame(main_frame, text="📝 Device Log", padding="10", style='Card.TLabelframe')
        log_frame.grid(row=3, column=0, sticky="nsew")
        log_frame.rowconfigure(0, weight=1)
        log_frame.columnconfigure(0, weight=1)
        main_frame.rowconfigure(3, weight=1)
        self.log_text = scrolledtext.ScrolledText(log_frame, height=8, state="disabled", wrap=tk.WORD,
                         font=('Consolas', 9), bg=self.theme['primary'], fg=self.theme['on_primary'],
                         insertbackground=self.theme['on_primary'], selectbackground='#334155')
        self.log_text.grid(row=0, column=0, sticky="nsew")

    def create_visualization_tab(self):
        viz_frame = ttk.Frame(self.notebook, padding="15", style='App.TFrame')
        self.notebook.add(viz_frame, text="📈 Visualization")
        viz_frame.rowconfigure(1, weight=1)
        viz_frame.columnconfigure(0, weight=1)
        ttk.Label(viz_frame, text="Real-time Data Visualization", style='Title.TLabel').grid(row=0, column=0, pady=(0, 20))
        self.viz_canvas = tk.Canvas(viz_frame, bg=self.theme['surface'], height=400, highlightthickness=0)
        self.viz_canvas.grid(row=1, column=0, sticky="nsew", pady=(0, 10))
        instructions = ttk.Label(viz_frame,
                                 text="This visualization shows real-time SpaceMouse input.\nTranslation values are shown as bars, rotation as circular indicators.",
                                 justify=tk.CENTER, font=('Segoe UI', 9), foreground=self.theme['text_muted'])
        instructions.grid(row=2, column=0, pady=10)
        self.update_visualization()

    def create_settings_tab(self):
        settings_frame = ttk.Frame(self.notebook, padding="15", style='App.TFrame')
        self.notebook.add(settings_frame, text="⚙️ Settings")
        ttk.Label(settings_frame, text="Settings & Information", style='Title.TLabel').grid(row=0, column=0, sticky="w", pady=(0, 20))
        info_frame = ttk.LabelFrame(settings_frame, text="📋 Device Information", padding="10", style='Card.TLabelframe')
        info_frame.grid(row=1, column=0, sticky="ew", pady=(0, 15))
        info_frame.columnconfigure(1, weight=1)
        info_items = [
            ("Protocol:", "Magellan SpaceMouse Protocol v3.1"),
            ("Baud Rate:", "9600"),
            ("Data Bits:", "8"),
            ("Stop Bits:", "2"),
            ("Flow Control:", "RTS/CTS"),
            ("Update Rate:", "40ms (25 Hz)")
        ]
        for i, (label, value) in enumerate(info_items):
            ttk.Label(info_frame, text=label, font=('Segoe UI', 9, 'bold')).grid(row=i, column=0, sticky="w", pady=2)
            ttk.Label(info_frame, text=value, font=('Segoe UI', 9)).grid(row=i, column=1, sticky="w", padx=(10, 0), pady=2)
        # USBIP server controls
        usbip_frame = ttk.LabelFrame(settings_frame, text="🌐 USB/IP Server", padding="10", style='Card.TLabelframe')
        usbip_frame.grid(row=2, column=0, sticky="ew", pady=(0, 15))
        usbip_frame.columnconfigure(1, weight=1)
        ttk.Label(usbip_frame, text="Port:", font=('Segoe UI', 9, 'bold')).grid(row=0, column=0, sticky='w')
        ttk.Entry(usbip_frame, textvariable=self.usbip_port_var, width=10).grid(row=0, column=1, sticky='w', padx=(8, 0))
        self.usbip_btn = ttk.Button(usbip_frame, text="Start USBIP Server", command=self.toggle_usbip, style='Accent.TButton')
        self.usbip_btn.grid(row=0, column=2, padx=(10, 0))
        ttk.Label(usbip_frame, text="Expose SpaceMouse over USB/IP so clients can attach via usbip.", foreground=self.theme['text_muted']).grid(row=1, column=0, columnspan=3, sticky='w', pady=(8,0))
        about_frame = ttk.LabelFrame(settings_frame, text="ℹ️ About", padding="10", style='Card.TLabelframe')
        about_frame.grid(row=3, column=0, sticky="ew", pady=(0, 15))
        about_text = """SpaceMouse Control Center v3.0

A modern interface for Magellan SpaceMouse devices. This application provides:
• Real-time 6DOF input monitoring
• Device control and configuration
• Data visualization
• Comprehensive logging

Compatible with 3Dconnexion SpaceMouse devices using the Magellan protocol."""
        ttk.Label(about_frame, text=about_text, justify=tk.LEFT, font=('Segoe UI', 9)).pack(anchor="w")

    def update_visualization(self):
        if not hasattr(self, 'viz_canvas'):
            return
        canvas = self.viz_canvas
        canvas.delete("all")
        width = canvas.winfo_width() or 600
        height = canvas.winfo_height() or 400
        if width <= 1 or height <= 1:
            self.after(100, self.update_visualization)
            return
        # Translation bars
        bar_width = 60
        bar_height = 150
        start_x = 50
        start_y = height - 50
        trans_labels = ["TX", "TY", "TZ"]
        for i in range(3):
            x = start_x + i * (bar_width + 20)
            value = self.current_values[i] if len(self.current_values) > i else 0
            normalized = max(-1, min(1, value / 2048.0))
            bar_fill_height = int(normalized * bar_height / 2)
            canvas.create_rectangle(x, start_y - bar_height, x + bar_width, start_y, fill=self.theme['surface_alt'], outline=self.theme['border'], width=2)
            center_y = start_y - bar_height // 2
            canvas.create_line(x, center_y, x + bar_width, center_y, fill=self.theme['text_muted'], width=1)
            if bar_fill_height > 0:
                canvas.create_rectangle(x, center_y, x + bar_width, center_y - bar_fill_height, fill=self.theme['accent'], outline=self.theme['accent'])
            elif bar_fill_height < 0:
                canvas.create_rectangle(x, center_y, x + bar_width, center_y - bar_fill_height, fill=self.theme['danger'], outline=self.theme['danger'])
            canvas.create_text(x + bar_width // 2, start_y + 15, text=trans_labels[i], font=('Segoe UI', 10, 'bold'), fill=self.theme['text'])
            canvas.create_text(x + bar_width // 2, start_y + 30, text=f"{value:+5d}", font=('Consolas', 9), fill=self.theme['text_muted'])
        # Rotation circles
        circle_radius = 60
        circle_start_x = width - 250
        circle_start_y = 100
        rot_labels = ["RX", "RY", "RZ"]
        for i in range(3):
            x = circle_start_x + (i % 2) * 150
            y = circle_start_y + (i // 2) * 150
            value = self.current_values[i + 3] if len(self.current_values) > i + 3 else 0
            normalized = max(-1, min(1, value / 2048.0))
            canvas.create_oval(x - circle_radius, y - circle_radius, x + circle_radius, y + circle_radius, fill=self.theme['surface_alt'], outline=self.theme['border'], width=2)
            angle = normalized * math.pi
            end_x = x + math.cos(angle) * (circle_radius - 10)
            end_y = y + math.sin(angle) * (circle_radius - 10)
            canvas.create_line(x, y, end_x, end_y, fill=self.theme['accent'], width=4, capstyle=tk.ROUND)
            canvas.create_oval(x - 5, y - 5, x + 5, y + 5, fill=self.theme['accent'], outline=self.theme['accent'])
            canvas.create_text(x, y + circle_radius + 15, text=rot_labels[i], font=('Segoe UI', 10, 'bold'), fill=self.theme['text'])
            canvas.create_text(x, y + circle_radius + 30, text=f"{value:+5d}", font=('Consolas', 9), fill=self.theme['text_muted'])
        self.after(50, self.update_visualization)

    def toggle_connection(self):
        if self.magellan.is_running:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        port = self.port_var.get()
        if not port:
            messagebox.showerror("Connection Error", "Please select a COM port first.")
            return
        if self.magellan.connect(port):
            self.device_thread = threading.Thread(target=self.magellan.read_loop, daemon=True)
            self.device_thread.start()
            self.update_status("🟢 Connected")
            self.connect_btn.config(text="🔌 Disconnect")
            self.add_log_entry(f"✅ Successfully connected to {port}")
        else:
            messagebox.showerror("Connection Failed", f"Failed to connect to {port}.\nPlease check the device and try again.")

    def disconnect(self):
        self.magellan.disconnect()
        self.update_status("🔴 Disconnected")
        self.connect_btn.config(text="🔗 Connect")
        self.reset_data_vars()
        self.add_log_entry("🔌 Device disconnected")

    def update_ports_list(self):
        ports = sorted([port.device for port in serial.tools.list_ports.comports()])
        self.port_combo['values'] = ports
        if ports:
            self.port_var.set(ports[0])
            self.update_status("🔴 Disconnected")
        else:
            self.port_var.set("")
            self.update_status("⚠️ No COM ports found")

    def handle_device_data(self, ptype, values):
        if ptype == 'data' and len(values) >= 6:
            self.current_values = values
            self.after(0, self.update_data_vars, values)
            # Bridge to USBIP HID if running
            if self.usbip_running and self.usbip_device is not None:
                try:
                    tx, ty, tz, rx, ry, rz = [int(v) for v in values[:6]]
                    trans = (
                        int(tx).to_bytes(2, 'little', signed=True)
                        + int(ty).to_bytes(2, 'little', signed=True)
                        + int(tz).to_bytes(2, 'little', signed=True)
                    )
                    rot = (
                        int(rx).to_bytes(2, 'little', signed=True)
                        + int(ry).to_bytes(2, 'little', signed=True)
                        + int(rz).to_bytes(2, 'little', signed=True)
                    )
                    # Report IDs: 1 = translation, 2 = rotation
                    self.usbip_device.report_queue.put_nowait((1, trans))
                    self.usbip_device.report_queue.put_nowait((2, rot))
                except Exception as e:
                    self.add_log_entry(f"USBIP bridge error: {e}")

    def handle_log_message(self, message):
        self.after(0, self.add_log_entry, message)
        if "ERROR" in message or "disconnected" in message:
            if self.magellan.is_running:
                self.after(100, self.disconnect)

    def update_status(self, text):
        self.status_var.set(text)

    def update_data_vars(self, values):
        axes = ["Tx", "Ty", "Tz", "Rx", "Ry", "Rz"]
        for i, (axis, val) in enumerate(zip(axes, values)):
            if abs(val) > 1000:
                color_indicator = "🔴"
            elif abs(val) > 500:
                color_indicator = "🟡"
            else:
                color_indicator = "🟢"
            self.data_vars[i].set(f"{axis}: {val: 6d} {color_indicator}")

    def reset_data_vars(self):
        axes = ["Tx", "Ty", "Tz", "Rx", "Ry", "Rz"]
        for i, axis in enumerate(axes):
            self.data_vars[i].set(f"{axis}:      0 ⚪")
        self.current_values = [0] * 6

    def add_log_entry(self, message):
        self.log_text.config(state="normal")
        timestamp = time.strftime("[%H:%M:%S] ")
        if "ERROR" in message:
            self.log_text.insert(tk.END, timestamp, "timestamp")
            self.log_text.insert(tk.END, message + "\n", "error")
        elif "✅" in message or "Connected" in message:
            self.log_text.insert(tk.END, timestamp, "timestamp")
            self.log_text.insert(tk.END, message + "\n", "success")
        elif "-->" in message:
            self.log_text.insert(tk.END, timestamp, "timestamp")
            self.log_text.insert(tk.END, message + "\n", "sent")
        elif "<--" in message:
            self.log_text.insert(tk.END, timestamp, "timestamp")
            self.log_text.insert(tk.END, message + "\n", "received")
        else:
            self.log_text.insert(tk.END, timestamp, "timestamp")
            self.log_text.insert(tk.END, message + "\n", "normal")
        self.log_text.tag_config("timestamp", foreground=self.theme['text_muted'])
        self.log_text.tag_config("error", foreground=self.theme['danger'])
        self.log_text.tag_config("success", foreground=self.theme['success'])
        self.log_text.tag_config("sent", foreground=self.theme['accent'])
        self.log_text.tag_config("received", foreground=self.theme['secondary'])
        self.log_text.tag_config("normal", foreground=self.theme['on_primary'])
        self.log_text.see(tk.END)
        self.log_text.config(state="disabled")

    def on_closing(self):
        self.disconnect()
        if self.usbip_running:
            self.stop_usbip()
        self.destroy()

    # ----------------------- USBIP controls -----------------------
    def toggle_usbip(self):
        if self.usbip_running:
            self.stop_usbip()
        else:
            self.start_usbip()

    def start_usbip(self):
        if self.usbip_running:
            return
        try:
            port = int(self.usbip_port_var.get())
        except Exception:
            messagebox.showerror("USBIP", "Invalid port")
            return
        self.usbip_device = MagellanUsbDevice()
        self.usbip_container = USBContainer()
        self.usbip_container.add_usb_device(self.usbip_device)
        def _run():
            try:
                self.usbip_container.run(port=port)
            except Exception as e:
                self.after(0, self.add_log_entry, f"USBIP server error: {e}")
                self.usbip_running = False
        self.usbip_thread = threading.Thread(target=_run, daemon=True)
        self.usbip_thread.start()
        self.usbip_running = True
        self.usbip_btn.config(text="Stop USBIP Server")
        self.add_log_entry(f"USBIP: Server started on 0.0.0.0:{port}")

    def stop_usbip(self):
        if not self.usbip_running:
            return
        try:
            if self.usbip_container:
                self.usbip_container.shutdown()
        finally:
            self.usbip_running = False
            self.usbip_btn.config(text="Start USBIP Server")
            self.add_log_entry("USBIP: Server stopped")

if __name__ == "__main__":
    # Create the controller
    app_controller = Magellan()
    # Create the UI and pass it the controller
    app_ui = MagellanApp(app_controller)
    # Set the UI's callback methods in the controller
    app_controller.data_callback = app_ui.handle_device_data
    app_controller.log_callback = app_ui.handle_log_message
    
    app_ui.mainloop()