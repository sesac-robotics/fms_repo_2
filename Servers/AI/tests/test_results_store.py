import json
import sqlite3
import tempfile
import unittest
from pathlib import Path

from app.results import results, sessions


class ResultsStoreTest(unittest.TestCase):
    def test_reads_results_and_preserves_unknown(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = root / 'run_1'
            (run / 'durable_spool').mkdir(parents=True)
            (run / 'session_status.json').write_text('{"status":"COMPLETED"}')
            with sqlite3.connect(run / 'durable_spool' / 'spool.sqlite') as conn:
                conn.execute('CREATE TABLE final_results (object_uuid TEXT PRIMARY KEY, result TEXT, finalized REAL)')
                conn.execute('INSERT INTO final_results VALUES (?, ?, ?)', ('id1', json.dumps({'state': 'UNKNOWN'}), 1))
            self.assertEqual(sessions(root)[0]['status'], 'COMPLETED')
            self.assertEqual(results(root, 'run_1')[0]['result']['state'], 'UNKNOWN')
            self.assertEqual(results(root, 'run_1', offset=1), [])
            with self.assertRaises(ValueError):
                results(root, '../run_1')

    def test_missing_database_is_not_created(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'run_2').mkdir()
            self.assertEqual(results(root, 'run_2'), [])
            self.assertFalse((root / 'run_2' / 'durable_spool').exists())
            self.assertEqual(sessions(root)[0]['status'], 'UNKNOWN')
