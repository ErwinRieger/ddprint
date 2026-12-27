import os
import tempfile
import unittest

import ddargs
import ddplanner
import gcodeparser


class _DummyPrinterProfile:
    def getStepsPerMMVectorI(self):
        return [80, 80, 400, 100, 100]

    def getMaxFeedrateVectorI(self):
        return [200, 200, 10, 50, 50]


class _DummyPrinter:
    def __init__(self):
        self.printerProfile = _DummyPrinterProfile()


class _DummyPlanner:
    def __init__(self):
        self.printer = _DummyPrinter()
        self.toolChanges = []

    def tool_change(self, toolIndex):
        self.toolChanges.append(toolIndex)


class _DummyLogger:
    def __init__(self):
        self.messages = []

    def log(self, *args):
        self.messages.append(" ".join(str(a) for a in args))

    def logPrintLog(self, *args):
        pass


def _write_temp_gcode(content):
    fd, path = tempfile.mkstemp(suffix=".gcode")
    with os.fdopen(fd, "w") as f:
        f.write(content)
    return path


class TestParseSmatList(unittest.TestCase):
    def test_empty(self):
        self.assertEqual(ddargs.parseSmatList(None), [])
        self.assertEqual(ddargs.parseSmatList(""), [])

    def test_single(self):
        self.assertEqual(ddargs.parseSmatList("pla_black"), ["pla_black"])

    def test_multiple_and_whitespace(self):
        self.assertEqual(
            ddargs.parseSmatList("pla_black,pla_gold"),
            ["pla_black", "pla_gold"],
        )
        self.assertEqual(
            ddargs.parseSmatList(" pla_black , pla_gold "),
            ["pla_black", "pla_gold"],
        )

    def test_duplicates_allowed(self):
        self.assertEqual(
            ddargs.parseSmatList("pla_black,pla_black"),
            ["pla_black", "pla_black"],
        )

    def test_empty_entries_rejected(self):
        for bad in ["pla_black,", ",pla_gold", "a,,b", " , "]:
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    ddargs.parseSmatList(bad)


class TestPreParseAndDispatch(unittest.TestCase):
    def _make_parser(self):
        planner = _DummyPlanner()
        logger = _DummyLogger()
        parser = gcodeparser.UM2GcodeParser(planner, logger=logger)
        return parser, planner, logger

    def test_preparse_two_tools(self):
        gcode = "\n".join([
            "G90",
            "T0",
            "G1 X10 Y10 Z0.20 F3000",
            "G1 X20 Y10 Z2.45 F3000",
            "T1",
            "G1 X25 Y10 Z2.45 F3000",
        ]) + "\n"
        path = _write_temp_gcode(gcode)
        try:
            parser, _, _ = self._make_parser()
            f, preload = parser.preParse(path, smatList=["pla_black", "pla_gold"])
            f.close()
            self.assertGreater(preload, 0)
            self.assertEqual(parser.toolsUsed, [0, 1])
            self.assertEqual(len(parser.toolChanges), 1)
            self.assertEqual(parser.toolChanges[0]["tool"], 1)
            self.assertAlmostEqual(parser.toolChanges[0]["z"], 2.45)
            self.assertEqual(parser.preParseWarnings, [])
        finally:
            os.unlink(path)

    def test_preparse_t1_with_single_smat_fails(self):
        gcode = "T0\nT1\nG1 X1 Y1 Z0.2\n"
        path = _write_temp_gcode(gcode)
        try:
            parser, _, _ = self._make_parser()
            with self.assertRaises(ValueError):
                parser.preParse(path, smatList=["pla_black"])
        finally:
            os.unlink(path)

    def test_preparse_t1_with_no_smat_fails(self):
        gcode = "T0\nT1\nG1 X1 Y1 Z0.2\n"
        path = _write_temp_gcode(gcode)
        try:
            parser, _, _ = self._make_parser()
            with self.assertRaises(ValueError):
                parser.preParse(path, smatList=[])
        finally:
            os.unlink(path)

    def test_preparse_extra_smat_warns(self):
        gcode = "T0\nG1 X1 Y1 Z0.2\n"
        path = _write_temp_gcode(gcode)
        try:
            parser, _, _ = self._make_parser()
            f, _ = parser.preParse(path, smatList=["pla_black", "pla_gold"])
            f.close()
            self.assertEqual(len(parser.preParseWarnings), 1)
        finally:
            os.unlink(path)

    def test_execute_line_triggers_tool_change_only_on_switch(self):
        parser, planner, _ = self._make_parser()
        parser.execute_line("T0\n")
        self.assertEqual(parser.currentTool, 0)
        self.assertEqual(planner.toolChanges, [])
        parser.execute_line("T1\n")
        self.assertEqual(parser.currentTool, 1)
        self.assertEqual(planner.toolChanges, [1])
        parser.execute_line("T1\n")
        self.assertEqual(planner.toolChanges, [1])
        parser.execute_line("T2\n")
        self.assertEqual(parser.currentTool, 2)
        self.assertEqual(planner.toolChanges, [1, 2])

    def test_planner_tool_change_stub_does_not_crash(self):
        ddplanner.Planner.tool_change(object(), 1)

    def test_real_coincart_inlay_gcode(self):
        coin_gcode = "/3dmodels/publish_giveaway/shopping_cart_coin/ps/coincart_inlay.gcode"
        if not os.path.exists(coin_gcode):
            self.skipTest("coincart_inlay.gcode not present")
        parser, _, _ = self._make_parser()
        f, preload = parser.preParse(coin_gcode, smatList=["pla_body", "pla_inlay"])
        f.close()
        self.assertGreater(preload, 0)
        self.assertEqual(parser.toolsUsed, [0, 1])
        self.assertEqual(len(parser.toolChanges), 1)
        self.assertEqual(parser.toolChanges[0]["tool"], 1)
        self.assertEqual(parser.preParseWarnings, [])


if __name__ == "__main__":
    unittest.main()
