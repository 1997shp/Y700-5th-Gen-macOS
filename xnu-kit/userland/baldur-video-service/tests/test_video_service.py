#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Host unit tests for BaldurVideoService Info.plist and Sm8750VideoCaps ABI consistency."""
from pathlib import Path
import plistlib
import re
import runpy
import tempfile
import unittest

SOURCE = Path(__file__).resolve().parents[1]
BUILD = runpy.run_path(str(SOURCE / 'build.py'))


class BaldurVideoServiceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as work:
            cls.inventory = BUILD['host_inventory'](Path(work))
        cls.generated = BUILD['info_plist'](cls.inventory)
        cls.entries = cls.generated['CMClassImplementations']

    def test_one_entry_per_host_decoder(self):
        self.assertEqual(len(self.inventory), 4)
        ids = [e['CMClassImplementationID'] for e in self.entries]
        self.assertEqual(ids, ['org.baldur.video.service.' + c for c in ('avc', 'hevc', 'vp9', 'av1')])
        codecs = [e['CMMatchingInfo']['VTCodecType'] for e in self.entries]
        self.assertEqual(codecs, [['avc1'], ['hvc1'], ['vp09'], ['av01']])
        for entry, host in zip(self.entries, self.inventory):
            self.assertEqual(entry['CMMatchingInfo']['VTCodecType'], host['Entry']['VTCodecType'])
            self.assertEqual(entry['CMMatchingInfo']['VTDecoderCapabilities'], host['Entry']['VTDecoderCapabilities'])

    def test_rating_below_kernel_paravirt(self):
        for entry, host in zip(self.entries, self.inventory):
            self.assertEqual(entry['CMMatchingInfo']['VTRating'], 300)
            self.assertLess(entry['CMMatchingInfo']['VTRating'], host['Entry']['VTRating'])

    def test_sandbox_service_selectable(self):
        # VTDecoderXPCService skips entries with VTAllowSandboxedDecode=false or incompatible CMDependencies.
        for entry in self.entries:
            self.assertEqual(entry['CMClassID'], 'com.apple.videotoolbox.videodecoder')
            self.assertEqual(entry['CMExecutableArchitectures'], ['arm64e'])
            self.assertNotIn('VTAllowSandboxedDecode', entry['CMMatchingInfo'])
            self.assertNotIn('CMDependencies', entry)
            self.assertIs(entry['CMMatchingInfo']['VTIsHardwareAccelerated'], True)

    def test_factory_symbol_and_ids_match_driver(self):
        src = (SOURCE / 'BaldurVideoService.c').read_text(encoding='utf-8')
        self.assertIn('__attribute__((visibility("default")))', src)
        for entry in self.entries:
            self.assertRegex(src, r'\bOSStatus\s+' + re.escape(entry['CMFactoryFunction']) + r'\s*\(')
        named = BUILD['service_codec_map']()
        known = {item['Entry']['VTCodecType'][0]: item['Entry']['CMClassImplementationID'] for item in self.inventory}
        self.assertEqual(named, known)

    def test_checked_in_info_plist_matches_generated(self):
        checked_in = plistlib.loads((SOURCE / 'Info.plist').read_bytes())
        self.assertEqual(checked_in, self.generated)


if __name__ == '__main__':
    unittest.main()
