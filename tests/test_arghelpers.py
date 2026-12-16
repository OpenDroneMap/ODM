import shlex
import subprocess
import sys
import unittest

from opendm.arghelpers import double_quote


class TestArgHelpers(unittest.TestCase):
    def test_double_quote_empty(self):
        self.assertEqual(double_quote(''), '""')

    def test_double_quote_leaves_safe_strings(self):
        for s in ['odm_orthophoto.tif', '/var/www/data/odm_dem/dsm.tif', 'user@host:/path',
                  'EPSG:4326', 'a=b,c=d', '50%', '1+2', '-0.5', 'snake_case']:
            with self.subTest(s=s):
                self.assertEqual(double_quote(s), s)

    def test_double_quote_wraps_unsafe_strings(self):
        cases = [
            ('/data/my project/a.tif', '"/data/my project/a.tif"'),
            ('C:\\odm\\data', '"C:\\odm\\data"'),
            ('a;b', '"a;b"'),
            ('caf\u00e9', '"caf\u00e9"'),
            ('say "hi"', '"say \\"hi\\""'),
        ]
        for s, expected in cases:
            with self.subTest(s=s):
                self.assertEqual(double_quote(s), expected)

    def test_double_quote_quotes_what_shlex_quotes(self):
        chars = [chr(i) for i in range(1, 0x250)]
        disagree = [c for c in chars if (double_quote(c) == c) != (shlex.quote(c) == c)]
        self.assertEqual(disagree, [])

    def test_double_quote_survives_the_shell(self):
        script = 'import sys; sys.stdout.write(sys.argv[1])'
        for s in ['/data/my project/a.tif', 'C:\\Users\\Jo Smith\\data', 'a;b', 'a&b', '(1)']:
            with self.subTest(s=s):
                cmd = '%s -c "%s" %s' % (double_quote(sys.executable), script, double_quote(s))
                out = subprocess.run(cmd, shell=True, capture_output=True, text=True, check=True)
                self.assertEqual(out.stdout, s)


if __name__ == '__main__':
    unittest.main()
