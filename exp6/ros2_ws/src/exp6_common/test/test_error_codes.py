from __future__ import annotations

import re
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from exp6_common import ERROR_CODES


class ErrorCodeMirrorTest(unittest.TestCase):
    def test_python_and_cpp_codes_match(self):
        source_root = Path(__file__).resolve().parents[2]
        header = (source_root / "exp6_mission" / "include" / "exp6_mission"
                  / "error_codes.hpp")
        text = header.read_text(encoding="utf-8")
        cpp_codes = set(re.findall(
            r'inline constexpr const char\* k\w+ = "([A-Z0-9_]+)";', text))
        self.assertTrue(cpp_codes)
        self.assertEqual(set(ERROR_CODES), cpp_codes)

    def test_fine_align_timeout_exists(self):
        self.assertIn("FINE_ALIGN_TIMEOUT", ERROR_CODES)


if __name__ == "__main__":
    unittest.main()
