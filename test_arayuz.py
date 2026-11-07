import unittest

from arayuz.arayuz import Arayuz


class ArayuzWheelTests(unittest.TestCase):
    def test_hatalı_popdown_window_lookup_yok_sayilir(self):
        class Root:
            def winfo_containing(self, x_root, y_root):
                raise KeyError("popdown")

        olay = type("Event", (), {"x_root": 10, "y_root": 20, "num": 4, "delta": 120})()
        arayuz = Arayuz.__new__(Arayuz)
        arayuz.kok = Root()
        arayuz._kaydirma_panelleri = []

        self.assertIsNone(arayuz._fare_tekerlegi(olay))


if __name__ == "__main__":
    unittest.main()
