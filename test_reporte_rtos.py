import unittest
from html.parser import HTMLParser
from pathlib import Path
import reporte_rtos as reporte


class ComprobadorHTML(HTMLParser):
    def __init__(self):
        super().__init__()
        self.pila = []
        self.errores = []

    def handle_starttag(self, tag, attrs):
        if tag not in ('meta',):
            self.pila.append(tag)

    def handle_endtag(self, tag):
        if not self.pila or self.pila.pop() != tag:
            self.errores.append(tag)


class TestReporte(unittest.TestCase):
    def setUp(self):
        self.rtos = reporte.leer_csv('webots/demo_rtos_esp8266_rtos.csv')
        self.traza = reporte.leer_csv('tests_data/trace_ejemplo.csv')

    def test_lectura(self):
        self.assertGreater(len(self.rtos), 0)
        self.assertEqual(len(self.traza), 5)
        self.assertEqual(reporte.leer_csv('tests_data/inexistente.csv', False), [])

    def test_periodos_y_jitter(self):
        consultas = reporte.consultas_de_traza(self.traza)
        media, jitter, cantidad = reporte.periodos(consultas, 1)
        self.assertEqual(cantidad, 2)
        self.assertAlmostEqual(media, 1.5)
        self.assertAlmostEqual(jitter, 0.5)
        self.assertIsNone(reporte.periodos(consultas, 2))

    def test_gantt_wrap(self):
        consultas = reporte.consultas_de_traza(self.traza)
        clave = next(iter(consultas))
        svg = reporte.gantt(clave, consultas[clave])
        self.assertIn('x="165.00"', svg)
        self.assertIn('3.10', svg)
        self.assertEqual(svg.count('<rect '), 5)

    def test_sin_traza_html(self):
        documento = reporte.generar(self.rtos, [], [], ('rtos.csv', 'falta.csv', 'demo.csv'))
        self.assertIn('sin traza', documento)
        self.assertNotIn('<script src=', documento.lower())
        parser = ComprobadorHTML()
        parser.feed(documento)
        self.assertEqual(parser.errores, [])
        self.assertEqual(parser.pila, [])


if __name__ == '__main__':
    unittest.main()
