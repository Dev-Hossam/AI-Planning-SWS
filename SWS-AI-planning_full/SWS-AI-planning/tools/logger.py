import csv
from pathlib import Path
from typing import Dict, Any


class CSVLogger:
    def __init__(self, path: str, fieldnames):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.fieldnames = list(fieldnames)
        self._file = self.path.open("w", newline="")
        self._writer = csv.DictWriter(self._file, fieldnames=self.fieldnames)
        self._writer.writeheader()

    def log(self, row: Dict[str, Any]):
        self._writer.writerow(row)
        self._file.flush()

    def close(self):
        self._file.close()
