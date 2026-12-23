#!/usr/bin/env python3
"""Self-tests for the executable contracts in tools/repo_contracts.py."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path


sys.path.insert(0, str(Path(__file__).resolve().parent))
import repo_contracts as contracts  # noqa: E402


class ParserTests(unittest.TestCase):
    def test_makefile_variable_continuations(self):
        source = (
            "CANOPEN_SOURCES = \\\n"
            "a.c \\\n"
            "b.c\n"
            "C_SOURCES = $(CANOPEN_SOURCES)\n"
        )
        self.assertEqual(
            contracts.makefile_var(source, "CANOPEN_SOURCES").split(),
            ["a.c", "b.c"],
        )

    def test_strip_c_removes_comments_and_literals(self):
        source = (
            'char *s = "HAL_Delay(1); /* text */";\n'
            "/* myprintf(\"commented\"); */\n"
            "// printf(\"also commented\");\n"
            "int x = 1;\n"
        )
        stripped = contracts.strip_c(source)
        self.assertNotIn("HAL_", stripped)
        self.assertNotIn("myprintf", stripped)
        self.assertNotIn("printf", stripped)
        self.assertIn("int x = 1;", stripped)

    def test_function_body_and_calls(self):
        source = contracts.strip_c(
            "static void f(int x) {\n"
            "  if (x) { g(); }\n"
            "  h(1, 2);\n"
            "}\n"
        )
        body = contracts.function_body(source, "f")
        self.assertIn("g()", body)
        self.assertEqual(contracts.calls_in(body), ["g", "h"])

    def test_calls_ignore_keywords(self):
        self.assertEqual(
            contracts.calls_in("if (x) { for (;;) { return 1; } }"),
            [],
        )


class RepositoryContractTests(unittest.TestCase):
    def assertCheckPasses(self, check):
        self.assertEqual(check(), [], check.__name__)

    def test_source_parity(self):
        self.assertCheckPasses(contracts.check_source_parity)

    def test_legacy_removed(self):
        self.assertCheckPasses(contracts.check_legacy_removed)

    def test_isr_contract(self):
        self.assertCheckPasses(contracts.check_isr_contract)

    def test_dfu_gate_pins_safe(self):
        self.assertCheckPasses(contracts.check_dfu_gate_pins_safe)

    def test_flash_ownership(self):
        self.assertCheckPasses(contracts.check_flash_ownership)

    def test_host_tests_wired(self):
        self.assertCheckPasses(contracts.check_host_tests_wired)

    def test_memory_layout(self):
        self.assertCheckPasses(contracts.check_memory_layout)

    def test_canopen_contract(self):
        self.assertCheckPasses(contracts.check_canopen_contract)

    def test_agent_instruction_budget(self):
        self.assertCheckPasses(contracts.check_agent_instructions)

    def test_markdown_links(self):
        self.assertCheckPasses(contracts.check_text_links)

    def test_docs_versions(self):
        self.assertCheckPasses(contracts.check_docs_versions)


if __name__ == "__main__":
    unittest.main(verbosity=2)
