"""
wheeltec_patrol/ble_goto.py

精简 BLE GATT Server — 仅一个 Write 特征值。
手机/电脑用 nRF Connect 等工具写入停车点编号（如 "2"），小车即导航到该点。

编号从 1 开始，与 Web 界面显示的停车点编号一致：
发布 1 → 第 1 个停车点，发布 2 → 第 2 个停车点……

Service UUID:   a0b1c2d3-0000-1000-8000-00805f9b34fb
Write Char:     a0b1c2d3-0001-1000-8000-00805f9b34fb  (WriteWithoutResponse)

不依赖配对，不依赖 ACK/HMAC/分包，纯单向控制。
"""

import threading
from typing import Callable, Optional

try:
    import dbus
    import dbus.mainloop.glib
    import dbus.service
    from gi.repository import GLib
    DBUS_AVAILABLE = True
except ImportError:
    DBUS_AVAILABLE = False

SERVICE_UUID = "a0b1c2d3-0000-1000-8000-00805f9b34fb"
WRITE_UUID = "a0b1c2d3-0001-1000-8000-00805f9b34fb"

BLUEZ_SERVICE = "org.bluez"
DBUS_OM_IFACE = "org.freedesktop.DBus.ObjectManager"
DBUS_PROP_IFACE = "org.freedesktop.DBus.Properties"
GATT_MGR_IFACE = "org.bluez.GattManager1"
LE_ADV_MGR_IFACE = "org.bluez.LEAdvertisingManager1"
GATT_SERVICE_IFACE = "org.bluez.GattService1"
GATT_CHRC_IFACE = "org.bluez.GattCharacteristic1"
ADAPTER_IFACE = "org.bluez.Adapter1"
ADV_IFACE = "org.bluez.LEAdvertisement1"

APP_PATH = "/org/wheeltec/patrol"
SERVICE_PATH = APP_PATH + "/service"
WRITE_PATH = SERVICE_PATH + "/write"


class BleGotoServer:
    """BLE GATT server with one Write characteristic."""

    def __init__(self, on_goto: Callable[[int], None],
                 adapter: str = "hci0",
                 logger: Optional[Callable] = None):
        self._on_goto = on_goto
        self._adapter = adapter
        self._log = logger
        self._thread: Optional[threading.Thread] = None
        self._loop: Optional[GLib.MainLoop] = None
        self._bus: Optional[dbus.SystemBus] = None
        self._ready = threading.Event()
        self._error: Optional[str] = None
        self._stopped = threading.Event()

    def start(self, timeout: float = 8.0):
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout):
            raise RuntimeError("BLE GATT server start timed out")
        if self._error:
            raise RuntimeError(f"BLE GATT server failed: {self._error}")

    def stop(self):
        self._stopped.set()
        if self._loop:
            # Use GLib.idle_add with a timeout to force quit
            self._loop.quit()
        if self._thread:
            self._thread.join(timeout=5.0)
            self._thread = None
        # Explicitly close the D-Bus connection to release resources
        if self._bus is not None:
            try:
                self._bus.close()
            except Exception:
                pass
            self._bus = None

    def _run(self):
        if not DBUS_AVAILABLE:
            self._error = "dbus / GLib not available"
            self._ready.set()
            return
        dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
        self._bus = dbus.SystemBus()
        try:
            self._setup_ble()
            if not self._stopped.is_set():
                self._loop = GLib.MainLoop()
                self._ready.set()
                # Use a GLib timeout to periodically check for stop signal
                GLib.timeout_add(500, self._poll_stop)
                self._loop.run()
        except Exception as e:
            self._error = str(e)
            self._ready.set()

    def _poll_stop(self):
        """Called every 500ms; stops the loop if stop() was called."""
        if self._stopped.is_set():
            if self._loop:
                self._loop.quit()
            return False  # remove the timeout
        return True  # keep the timeout

    def _log_info(self, msg: str):
        if self._log is not None:
            self._log.info(msg)
        else:
            print(f"[BLE] {msg}")

    def _setup_ble(self):
        bus = self._bus

        # Find adapter
        om = dbus.Interface(bus.get_object(BLUEZ_SERVICE, "/"), DBUS_OM_IFACE)
        adapter_path = None
        for path, ifaces in om.GetManagedObjects().items():
            if ADAPTER_IFACE in ifaces:
                adapter_path = path
                break
        if not adapter_path:
            raise RuntimeError("No BLE adapter found")

        # Power on & set name
        adapter = dbus.Interface(
            bus.get_object(BLUEZ_SERVICE, adapter_path), DBUS_PROP_IFACE)
        props = adapter.GetAll(ADAPTER_IFACE)
        if not props.get("Powered", False):
            adapter.Set(ADAPTER_IFACE, "Powered", dbus.Boolean(1))
        adapter.Set(ADAPTER_IFACE, "Alias", "WHEELTEC-GOTO")

        self._log_info(f"Adapter at {adapter_path}")

        # Build ObjectManager map for the Application
        svc_props = {
            GATT_SERVICE_IFACE: {
                "UUID": dbus.String(SERVICE_UUID),
                "Primary": dbus.Boolean(True),
                "Characteristics": dbus.Array(
                    [dbus.ObjectPath(WRITE_PATH)], signature="o"),
            }
        }
        char_props = {
            GATT_CHRC_IFACE: {
                "UUID": dbus.String(WRITE_UUID),
                "Service": dbus.ObjectPath(SERVICE_PATH),
                "Flags": dbus.Array(
                    [dbus.String("write"), dbus.String("read")],
                    signature="s"),
            }
        }
        objects = {
            SERVICE_PATH: svc_props,
            WRITE_PATH: char_props,
        }

        # Create Application, Service, Characteristic objects
        app = GattApplication(bus, APP_PATH, objects)
        svc = GattService(bus, SERVICE_PATH, SERVICE_UUID, True, [WRITE_PATH])
        chrc = GattWriteChar(bus, WRITE_PATH, WRITE_UUID,
                             SERVICE_PATH, self._on_write)

        # Register with GattManager
        gatt_mgr = dbus.Interface(
            bus.get_object(BLUEZ_SERVICE, adapter_path), GATT_MGR_IFACE)
        gatt_mgr.RegisterApplication(
            APP_PATH, {},
            reply_handler=lambda: self._log_info("GATT registered"),
            error_handler=lambda e: self._log_info(f"GATT error: {e}"),
        )

        # Register advertisement
        adv_path = adapter_path + "/adv_goto"
        adv = GattAdvertisement(bus, adv_path, "peripheral",
                                "WHEELTEC-GOTO", [SERVICE_UUID])
        adv_mgr = dbus.Interface(
            bus.get_object(BLUEZ_SERVICE, adapter_path), LE_ADV_MGR_IFACE)
        adv_mgr.RegisterAdvertisement(
            adv_path, {},
            reply_handler=lambda: self._log_info("Advertisement registered"),
            error_handler=lambda e: self._log_info(f"Adv error: {e}"),
        )

        self._log_info(f"BLE GOTO ready — write point index (1-based) to {WRITE_UUID}")

    def _on_write(self, value: bytes):
        try:
            text = value.decode("utf-8").strip()
            idx = int(text)
            self._log_info(f"Received goto point {idx}")
            self._on_goto(idx)
        except (ValueError, UnicodeDecodeError) as e:
            self._log_info(f"Invalid BLE write: {value!r} - {e}")


# ── D-Bus GATT stubs ──


class GattApplication(dbus.service.Object):
    """Application root. Must return all managed objects."""

    def __init__(self, bus, path, objects):
        """objects: dict[object_path, dict[interface, dict[prop, value]]]"""
        super().__init__(bus, path)
        self._objects = objects

    @dbus.service.method(DBUS_OM_IFACE, out_signature="a{oa{sa{sv}}}")
    def GetManagedObjects(self):
        return self._objects


class GattService(dbus.service.Object):
    def __init__(self, bus, path, uuid, primary, chrc_paths):
        super().__init__(bus, path)
        self._uuid = uuid
        self._primary = primary
        self._chrc_paths = chrc_paths
        self._props = {
            "UUID": dbus.String(uuid),
            "Primary": dbus.Boolean(primary),
            "Characteristics": dbus.Array(
                [dbus.ObjectPath(p) for p in chrc_paths], signature="o"),
        }

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="s",
                         out_signature="a{sv}")
    def GetAll(self, interface):
        if interface != GATT_SERVICE_IFACE:
            return {}
        return self._props

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="ss",
                         out_signature="v")
    def Get(self, interface, prop):
        return self.GetAll(interface).get(prop, "")


class GattWriteChar(dbus.service.Object):
    def __init__(self, bus, path, uuid, svc_path, on_write):
        super().__init__(bus, path)
        self._uuid = uuid
        self._svc_path = svc_path
        self._on_write = on_write
        self._props = {
            "UUID": dbus.String(uuid),
            "Service": dbus.ObjectPath(svc_path),
            "Flags": dbus.Array(
                [dbus.String("write"), dbus.String("read")],
                signature="s"),
        }

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="s",
                         out_signature="a{sv}")
    def GetAll(self, interface):
        if interface != GATT_CHRC_IFACE:
            return {}
        return self._props

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="ss",
                         out_signature="v")
    def Get(self, interface, prop):
        return self.GetAll(interface).get(prop, "")

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="ssv")
    def Set(self, interface, prop, value):
        pass

    @dbus.service.method(GATT_CHRC_IFACE, in_signature="aya{sv}")
    def WriteValue(self, value, options):
        raw = bytes(value)
        if self._on_write:
            self._on_write(raw)


class GattAdvertisement(dbus.service.Object):
    def __init__(self, bus, path, adv_type, local_name, service_uuids):
        super().__init__(bus, path)
        self._type = adv_type
        self._local_name = local_name
        self._service_uuids = service_uuids
        self._props = {
            "Type": dbus.String(adv_type),
            "LocalName": dbus.String(local_name),
            "ServiceUUIDs": dbus.Array(
                [dbus.String(u) for u in service_uuids], signature="s"),
            "IncludeTxPower": dbus.Boolean(True),
        }

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="s",
                         out_signature="a{sv}")
    def GetAll(self, interface):
        if interface != ADV_IFACE:
            return {}
        return self._props

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="ss",
                         out_signature="v")
    def Get(self, interface, prop):
        return self.GetAll(interface).get(prop, "")

    @dbus.service.method(ADV_IFACE, in_signature="")
    def Release(self):
        pass
