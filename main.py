"""Точка входа настольного приложения управления спектрометром."""

import sys

from PySide6.QtWidgets import QApplication

from main_window import MainWindow


def main() -> int:
    """Создаёт главное окно и запускает цикл обработки событий Qt."""
    app = QApplication(sys.argv)
    app.setApplicationName("Spectrometer")
    window = MainWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
