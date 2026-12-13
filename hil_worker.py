"""Ejecuta una comunicación HIL fuera del hilo de la interfaz gráfica."""
from queue import Empty, Queue
from threading import Event, Lock, Thread
from typing import Optional


class HILWorker:
    """Trabajador con un intercambio en vuelo como máximo.

    `submit(token, state)` siempre devuelve inmediatamente. La GUI consulta
    `poll()` periódicamente. Los resultados son tuplas
    `(token, force, seq, latency_ms, error)`; descarta las que tengan un token
    antiguo. La instancia de `link` se cierra en el hilo trabajador.
    """

    def __init__(self, link):
        self._link = link
        self._requests = Queue(maxsize=1)
        self._results = Queue(maxsize=1)
        self._lock = Lock()
        self._pending = False
        self._stop = Event()
        self._closed = Event()
        self._thread = Thread(target=self._run, name="HIL serial", daemon=True)
        self._thread.start()

    def submit(self, token, state) -> bool:
        """Encola una medición sin bloquear; False si hay otro paso pendiente."""
        values = tuple(float(value) for value in state)
        if len(values) != 4:
            raise ValueError("El estado debe tener cuatro valores")
        with self._lock:
            if self._stop.is_set() or self._closed.is_set() or self._pending:
                return False
            self._pending = True
            try:
                self._requests.put_nowait((token, values))
            except Exception:
                self._pending = False
                raise
        return True

    def poll(self) -> Optional[tuple]:
        """Devuelve el siguiente `(token, fuerza, seq, latencia, error)` o None."""
        try:
            result = self._results.get_nowait()
        except Empty:
            return None
        with self._lock:
            self._pending = False
        return result

    def close(self, timeout: float = 1.0) -> bool:
        """Solicita parada y espera. Devuelve False si el serial no terminó."""
        self._stop.set()
        self._thread.join(timeout=max(0.0, timeout))
        return not self._thread.is_alive()

    @property
    def closed(self) -> bool:
        return self._closed.is_set()

    def _run(self):
        try:
            while not self._stop.is_set():
                try:
                    token, state = self._requests.get(timeout=0.02)
                except Empty:
                    continue
                try:
                    force, sequence, latency = self._link.command(state)
                    result = (token, force, sequence, latency, None)
                except Exception as exc:
                    result = (token, None, None, None, str(exc))
                self._results.put(result)
        finally:
            try:
                self._link.close()
            finally:
                self._closed.set()
