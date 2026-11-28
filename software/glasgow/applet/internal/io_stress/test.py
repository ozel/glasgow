from glasgow.applet import GlasgowAppletV2TestCase, synthesis_test

from . import IOStressApplet


class IOStressAppletTestCase(GlasgowAppletV2TestCase, applet=IOStressApplet):
    @synthesis_test
    def test_build(self):
        self.assertBuilds()

    @synthesis_test
    def test_build_pll(self):
        self.assertBuilds(args=["--clock", "75"])
