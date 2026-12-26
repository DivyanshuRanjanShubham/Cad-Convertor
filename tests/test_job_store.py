"""Conversion job store. Needs the web dependencies main.py imports:

    python -m unittest discover -s tests -v
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    import main
except Exception:  # pragma: no cover - local dev without OCCT / web deps
    main = None


@unittest.skipIf(main is None, "main.py dependencies not installed")
class JobStoreTest(unittest.TestCase):
    def test_memory_copy_keeps_only_the_newest_jobs(self):
        # P6-07 audit: finished jobs (base64 STL) were held in memory forever
        store = main.ConversionJobStore()
        cap = main.ConversionJobStore.MEMORY_JOBS
        for i in range(cap + 50):
            store.create_job(f"j{i}", "p.step", 1, owner="service")
            store.update_job(f"j{i}", {"status": "done", "result": {"stl": "A" * 10}})
        self.assertEqual(len(store._memory_store), cap)
        self.assertIsNone(store.get_job("j0"))
        self.assertEqual(store.get_job(f"j{cap + 49}")["status"], "done")


if __name__ == "__main__":
    unittest.main()
