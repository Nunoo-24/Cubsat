import unittest
from unittest import mock

from Ground_Station.ground_station.transports.wifi_tcp_tmtc import open_tcp, tcp_reconnect_delay


class FakeSocket:
    def __init__(self, fail_settimeout=False):
        self.timeouts = []
        self.closed = False
        self.fail_settimeout = fail_settimeout

    def settimeout(self, value):
        self.timeouts.append(value)
        if self.fail_settimeout:
            raise OSError("timeout setup failed")

    def close(self):
        self.closed = True


class GroundStationTransportTests(unittest.TestCase):
    def test_open_tcp_sets_separate_connect_and_io_timeouts(self):
        link = FakeSocket()
        with mock.patch("Ground_Station.ground_station.transports.usb_serial_tmtc.socket.create_connection", return_value=link) as connect:
            self.assertIs(open_tcp(" cube.local ", 5000, connect_timeout=2.5, io_timeout=.4), link)
        connect.assert_called_once_with(("cube.local", 5000), timeout=2.5)
        self.assertEqual(link.timeouts, [.4])
        self.assertFalse(link.closed)

    def test_open_tcp_closes_socket_if_io_timeout_setup_fails(self):
        link = FakeSocket(fail_settimeout=True)
        with mock.patch("Ground_Station.ground_station.transports.usb_serial_tmtc.socket.create_connection", return_value=link):
            with self.assertRaisesRegex(OSError, "timeout setup failed"):
                open_tcp("127.0.0.1", 5000)
        self.assertTrue(link.closed)

    def test_open_tcp_rejects_invalid_endpoint_before_connecting(self):
        with mock.patch("Ground_Station.ground_station.transports.usb_serial_tmtc.socket.create_connection") as connect:
            for host, port in (("", 5000), ("cube", 0), ("cube", 65536), ("cube", True)):
                with self.subTest(host=host, port=port), self.assertRaises(ValueError):
                    open_tcp(host, port)
        connect.assert_not_called()

    def test_reconnect_delay_is_exponential_and_capped(self):
        self.assertEqual([tcp_reconnect_delay(i) for i in range(7)], [1, 2, 4, 8, 15, 15, 15])
        with self.assertRaises(ValueError):
            tcp_reconnect_delay(-1)


if __name__ == "__main__":
    unittest.main()
