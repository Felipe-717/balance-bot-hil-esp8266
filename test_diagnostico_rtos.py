import unittest

from diagnostico_rtos import parse_snapshot, parse_trace


class DiagnosticoTest(unittest.TestCase):
    snapshot = "T,7,100,2000,5,uart_rx:R:100:2:4,tinyml_infer:B:90:3:3,safety_watch:B:80:4:5,12,15,1"

    def test_snapshot(self):
        result = parse_snapshot(self.snapshot, 7)
        self.assertEqual(result["tasks"][1]["count"], 3)
        self.assertEqual(result["infer_max_us"], 15)

    def test_secuencia_incorrecta(self):
        with self.assertRaises(ValueError):
            parse_snapshot(self.snapshot, 8)
        with self.assertRaises(ValueError):
            parse_trace("G,7,5,0,", 8)

    def test_estado_invalido(self):
        with self.assertRaises(ValueError):
            parse_snapshot(self.snapshot.replace("uart_rx:R", "uart_rx:X"), 7)

    def test_traza_vacia(self):
        self.assertEqual(parse_trace("G,7,5,0,", 7)["events"], [])

    def test_traza_y_wrap(self):
        result = parse_trace("G,7,5,2,0:4294967290:3;2:4:1", 7)
        self.assertEqual(result["events"][0]["age_us"], 11)
        self.assertEqual(result["events"][1]["name"], "safety_watch")

    def test_eventos_invalidos(self):
        for line in ("G,7,5,1,3:1:1", "G,7,5,2,0:1:1", "G,7,5,1,0:-1:1"):
            with self.subTest(line=line), self.assertRaises(ValueError):
                parse_trace(line, 7)


if __name__ == "__main__":
    unittest.main()
