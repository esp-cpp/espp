#!/usr/bin/env python3
"""Tests of make_font.py: python components/render2d/python/tests/test_make_font_host.py"""

import pathlib
import re
import struct
import subprocess
import sys
import tempfile
import unicodedata
import unittest
import unittest.mock
import zlib

HERE = pathlib.Path(__file__).resolve().parent
TOOL = HERE.parent / "make_font.py"
sys.dont_write_bytecode = True
sys.path.insert(0, str(TOOL.parent))

import make_font  # noqa: E402


def run(*args):
    return subprocess.run([sys.executable, str(TOOL), *args], capture_output=True, encoding="utf-8",
                          check=False)


def numbers(text, name):
    """The numbers of an array in a header."""
    body = re.search(rf"{name}{{+\n(.*?)\n}}", text, re.S).group(1)
    return [int(word, 0) for word in re.findall(r"0x[0-9a-f]+|-?\d+", re.sub(r"//.*", "", body))]


def trimmed(rows):
    """Without the empty columns at both sides."""
    columns = [i for i in range(len(rows[0])) if any(row[i] for row in rows)]
    return [row[columns[0] : columns[-1] + 1] for row in rows]


# All letters with an accent that it has
ACCENTS = "".join(
    letter for letter in map(chr, range(0xC0, 0x180))
    if len(parts := unicodedata.normalize("NFD", letter)) == 2 and parts[0] in make_font.STROKES
    and parts[1] in make_font.MARKS and (parts[1] == "\u0327" or parts[0] not in "bdfhklt"))


def ink_of(glyph):
    """Which of its pixels are seen without smooth edges, with 2 bits and with 1."""
    return [[part >= 2 for part in row] for row in glyph.rows]


def areas(ink, of_ink, least=1):
    """How many areas of ink there are, or of what is not ink with what is round it. Those that have
    less pixels than `least` do not count."""
    width = len(ink[0]) + 2
    grid = [[False] * width] + [[False, *row, False] for row in ink] + [[False] * width]
    left = {(x, y) for y, row in enumerate(grid) for x, value in enumerate(row) if value == of_ink}
    around = [(1, 0), (-1, 0), (0, 1), (0, -1)]
    if of_ink:  # (pixels of ink that touch at a corner belong together)
        around += [(1, 1), (1, -1), (-1, 1), (-1, -1)]
    count = 0
    while left:
        todo, size = [left.pop()], 1
        while todo:
            x, y = todo.pop()
            for dx, dy in around:
                if (x + dx, y + dy) in left:
                    left.remove((x + dx, y + dy))
                    todo.append((x + dx, y + dy))
                    size += 1
        count += size >= least
    return count


class MakeFont(unittest.TestCase):
    def test_the_header_is_what_the_tool_writes(self):
        header = (HERE.parents[1] / "include" / "render2d_fonts.hpp").read_text(encoding="utf-8")
        self.assertTrue(header == make_font.builtin(), "run: python make_font.py --builtin -o "
                        "../include/render2d_fonts.hpp")
        self.assertEqual(run("--builtin").stdout, header)
        self.assertTrue(header.isascii())  # (so it does not matter how a shell writes it to a file)

    def test_a_header_has_the_pixels_of_the_letters(self):
        letters = "aW.°€ 7"
        for bits in (1, 2, 4):
            with self.subTest(bits=bits):
                done = run("--height", "21", "--name", "kMine", "--letters", letters, "--bits",
                           str(bits), "--weight", "1.75")
                self.assertEqual(done.returncode, 0, done.stderr)
                glyphs = make_font.make(letters, 21, 1.75, bits)
                self.assertEqual("".join(glyph.letter for glyph in glyphs), " .7Wa°€")
                data = numbers(done.stdout, "kMineLines")
                table = numbers(done.stdout, "kMineGlyphs")
                self.assertEqual(len(table), 6 * len(glyphs))
                self.assertEqual(numbers(done.stdout, "kMineMore"), [ord(c) for c in ".7Wa°€"])
                self.assertIn(f".bits = {bits},", done.stdout)
                self.assertIn(".height = 21,", done.stdout)
                self.assertIn(".first = ' ',", done.stdout)
                for i, glyph in enumerate(glyphs):
                    start, advance, left, top, width, height = table[6 * i : 6 * i + 6]
                    self.assertEqual((advance, left, top, height),
                                     (glyph.advance, glyph.left, glyph.top, len(glyph.rows)))
                    stride = (width * bits + 7) // 8
                    for y, row in enumerate(glyph.rows):
                        line = data[start + y * stride : start + (y + 1) * stride]
                        value = int.from_bytes(bytes(line), "big")
                        found = [value >> (8 * stride - bits * (x + 1)) & ((1 << bits) - 1)
                                 for x in range(width)]
                        self.assertEqual(found, row, glyph.letter)

    def test_all_letters_of_any_size_are_in_their_place(self):
        letters = "".join(sorted(set(make_font.STROKES) | set(ACCENTS)))
        for height in (12, 13, 17, 24, 41):
            weight = make_font.weight_for(height)
            for glyph in make_font.make(letters, height, weight, 2):
                with self.subTest(height=height, letter=glyph.letter):
                    if glyph.letter == " ":
                        self.assertEqual(glyph.rows, [])
                        continue
                    self.assertGreaterEqual(glyph.left, 1)
                    self.assertGreaterEqual(glyph.top, 0)
                    self.assertLessEqual(glyph.top + len(glyph.rows), height)
                    self.assertLess(glyph.left + len(glyph.rows[0]), glyph.advance)
                    # it is trimmed, and well to be seen
                    self.assertTrue(any(glyph.rows[0]) and any(glyph.rows[-1]))
                    self.assertTrue(any(row[0] for row in glyph.rows))
                    self.assertTrue(any(row[-1] for row in glyph.rows))
                    self.assertGreaterEqual(max(map(max, glyph.rows)), 2)
                    self.assertEqual(len({len(row) for row in glyph.rows}), 1)

    def test_letters_keep_their_shape_at_any_size(self):
        """A dot does not touch what it stands over, and openings do not close."""
        parts = {**dict.fromkeys('ij!?:;="\u00a1\u00bf\u00b1', 2), "\u00f7": 3}
        holes = {**dict.fromkeys("ADOPQRabdegopq0469", 1), **dict.fromkeys("B8", 2)}
        letters = set(make_font.ASCII) - set(" %") | set("\u00b0\u03a9") | set(parts)
        for height in (*range(12, 26), 27, 28, 32, 33, 39, 40, 48, 63, 64, 100):
            for glyph in make_font.make(letters, height, make_font.weight_for(height), 2)[1:]:
                ink = ink_of(glyph)
                with self.subTest(height=height, letter=glyph.letter):
                    self.assertEqual(areas(ink, True), parts.get(glyph.letter, 1), "parts")
                    if height >= 14 and glyph.letter in make_font.ASCII and glyph.letter not in "#$&@":
                        # (three pixels can be at the tip of a wedge, as in a K)
                        self.assertEqual(areas(ink, False, 4) - 1, holes.get(glyph.letter, 0), "holes")

    def test_no_two_letters_are_alike(self):
        letters = set(make_font.ASCII + make_font.MORE + ACCENTS + "\u00a1\u00bf\u00df\u20ac")
        for height in (*range(12, 22), 24, 32):
            seen = {}
            for glyph in make_font.make(letters, height, make_font.weight_for(height), 2):
                other = seen.setdefault((glyph.top, str(ink_of(glyph))), glyph.letter)
                if height > 12 or other not in "\u00cf\u0128":  # (there is no room for a larger I)
                    self.assertEqual(other, glyph.letter, f"height {height}")

        # and with other strokes: what matters is that no accent is like another one
        for height, weight in ((12, 1.125), (12, 1.5), (13, 1.625), (14, 1.75), (16, 1), (16, 2)):
            seen = {}
            for glyph in make_font.make(set(ACCENTS), height, weight, 2)[1:]:
                other = seen.setdefault((glyph.top, str(ink_of(glyph))), glyph.letter)
                if other.lower() != glyph.letter:  # (a small I and a large one)
                    self.assertEqual(other, glyph.letter, f"height {height}, weight {weight}")

    def test_accents_are_where_they_belong(self):
        for height in (12, 13, 16, 17, 24, 41, 100):
            scale = height / (make_font.ABOVE + make_font.BELOW)
            weight = make_font.weight_for(height)
            glyphs = {glyph.letter: glyph for glyph in make_font.make(ACCENTS + make_font.ASCII, height,
                                                                      weight, 4)}
            for letter in ACCENTS:
                base, mark = unicodedata.normalize("NFD", letter)
                with self.subTest(height=height, letter=letter):
                    mine, plain = glyphs[letter], glyphs[base]
                    bottom = mine.top + len(mine.rows)
                    if mark == "\u0327":  # (it is under the letter)
                        self.assertEqual(mine.top, plain.top)
                        self.assertGreater(bottom, plain.top + len(plain.rows) - (base == "g"))
                        continue
                    self.assertEqual(bottom, plain.top + len(plain.rows))
                    # what is over it, a line without anything, and the letter
                    empty = next(i for i, row in enumerate(mine.rows) if not any(row))
                    self.assertGreaterEqual(empty, 1 if height == 12 else 2)
                    self.assertGreaterEqual(empty, 1.2 * scale)
                    if base in make_font.ASCII.lower() and base not in "ij":
                        body = [row for row in mine.rows if any(row)][-len(plain.rows):]
                        self.assertEqual([[part for part in row] for row in trimmed(body)], plain.rows)
                    middle = [sum(sum(row[i] for row in rows) * i for i in range(len(rows[0])))
                              / sum(map(sum, rows)) for rows in (mine.rows[:empty], mine.rows[empty:])]
                    if base.lower() in "aoucnswxyz":  # (which are about as heavy on both sides)
                        self.assertLess(abs(middle[0] - middle[1]), 1.6 * scale + 1)

    def test_a_header_has_only_numbers_that_fit(self):
        most = {"start": 2**32, "advance": 256, "left": 128, "top": 2**15, "width": 256, "height": 256}
        for weight in ("0.75", "25"):
            done = run("--height", "200", "--weight", weight, "--bits", "4", "--letters",
                       "W@_.,%gj|0\u00c4\u00e7")
            self.assertEqual(done.returncode, 0, done.stderr)
            table = numbers(done.stdout, "kFontGlyphs")
            self.assertEqual(len(table) % 6, 0)
            for i, (name, limit) in enumerate(most.items()):
                self.assertGreaterEqual(min(table[i::6]), 0, name)
                self.assertLess(max(table[i::6]), limit, name)

    def test_the_thinnest_and_the_widest_strokes(self):
        parts = {**dict.fromkeys("i=!?:", 2), **dict.fromkeys("IHo.", 1)}
        for height in (*range(12, 41), 57, 80, 121, 200):
            for weight in (0.75, 1, height / 8):
                for glyph in make_font.make(parts, height, weight, 2)[1:]:
                    self.assertTrue(glyph.rows)
                    if weight >= 1:
                        self.assertEqual(areas(ink_of(glyph), True), parts[glyph.letter],
                                         f"{glyph.letter} {height} {weight}")

    def test_stems_are_straight(self):
        for height in (12, 16, 24, 32, 64, 100, 200):
            glyphs = make_font.make("BDEFHKLNPRbhkmnpr", height, make_font.weight_for(height), 2)
            for glyph in glyphs[1:]:  # nothing sticks out of a stem at the left
                with self.subTest(height=height, letter=glyph.letter):
                    self.assertGreaterEqual(sum(row[0] >= 2 for row in glyph.rows), 0.7 * len(glyph.rows))

    def test_nothing_is_cut_at_the_sides(self):
        def checked(rows, *args):
            cover(rows, *args)
            self.assertFalse(any(row[0] or row[-1] for row in rows))

        cover = make_font.cover
        letters = "AKMNQRVWXYZkvwxyz2467/\\<>^*,&%\u00d7\u2191\u2190\u00ed\u010d\u0159"
        for height, weight, bits in ((12, 1.5, 4), (16, 1.5, 2), (24, 2, 2), (48, 6, 4), (120, 15, 2)):
            with self.subTest(height=height):
                with unittest.mock.patch.object(make_font, "cover", checked):
                    found = make_font.make(letters, height, weight, bits)
                with unittest.mock.patch.object(make_font, "MARGIN", 12):
                    wider = make_font.make(letters, height, weight, bits)
                self.assertEqual([vars(glyph) for glyph in found], [vars(glyph) for glyph in wider])

    def test_upright_and_level_lines_are_sharp(self):
        for height, weight in ((16, 2), (24, 2), (32, 3), (48, 4), (120, 15)):
            glyphs = {glyph.letter: glyph for glyph in make_font.make("HLETi", height, weight, 4)}
            for letter in "HLE":
                with self.subTest(height=height, letter=letter):
                    rows = glyphs[letter].rows
                    self.assertEqual({part for row in rows for part in row}, {0, 15})
                    self.assertTrue(all(row[:weight] == [15] * weight for row in rows))

    def test_numbers_do_not_move(self):
        glyphs = make_font.make("0123456789:", 48, 4, 2)
        self.assertEqual(len({glyph.advance for glyph in glyphs if glyph.letter != ":"}), 1)

    def test_a_picture(self):
        with tempfile.TemporaryDirectory() as folder:
            path, header = (pathlib.Path(folder) / name for name in ("font.png", "font.hpp"))
            done = run("--height", "16", "--png", str(path), "--output", str(header))
            self.assertEqual((done.returncode, done.stdout, done.stderr), (0, "", ""))
            data = path.read_bytes()
            self.assertEqual(header.read_bytes().decode(), run("--height", "16").stdout)
        self.assertEqual(data[:8], b"\x89PNG\r\n\x1a\n")
        width, height = struct.unpack(">II", data[16:24])
        size = struct.unpack(">I", data[33:37])[0]
        pixels = zlib.decompress(data[41 : 41 + size])
        rows = [pixels[i * (width + 1) + 1 : (i + 1) * (width + 1)] for i in range(height)]
        glyphs = make_font.make(make_font.ASCII + make_font.MORE, 16, make_font.weight_for(16), 2)
        exclamation = glyphs[1]  # the second one in the first line of letters
        left = 4 + glyphs[0].advance + exclamation.left
        for y, row in enumerate(exclamation.rows, 4 + exclamation.top):
            self.assertEqual(list(rows[y][left : left + len(row)]),
                             [24 + (255 - 24) * part // 3 for part in row])

    def test_what_makes_no_sense_is_refused(self):
        for args, why in (
            (("--height", "11"), "--height"),
            (("--name", "kMine"), "--height"),
            (("--height", "201"), "--height"),
            (("--height", "20", "--weight", "0.1"), "--weight"),
            (("--height", "20", "--weight", "0.7"), "--weight"),
            (("--height", "20", "--weight", "0.9", "--bits", "1"), "--weight"),
            (("--height", "20", "--weight", "2.6"), "--weight"),
            (("--height", "20", "--bits", "3"), "--bits"),
            (("--height", "20", "--name", "my font"), "--name"),
            (("--height", "20", "--name", "class"), "--name"),
            (("--height", "20", "--name", "clock"), "--name"),
            (("--height", "20", "--name", "EOF"), "--name"),
            (("--height", "20", "--name", "_Kx"), "--name"),
            (("--height", "20", "--name", "gr\u00f6\u00dfe"), "--name"),
            (("--height", "20", "--add", "\u0165"), "U+0165"),  # (a mark over a t)
            (("--height", "20", "--add", "\u1ea5"), "U+1EA5"),  # (two marks)
            (("--height", "20", "--letters", "a一"), "U+4E00"),
            (("--height", "20", "--letters", "a\n"), "U+000A"),
        ):
            with self.subTest(args=args):
                done = run(*args)
                self.assertNotEqual(done.returncode, 0)
                self.assertEqual(done.stdout, "")
                self.assertIn(why, done.stderr)


if __name__ == "__main__":
    unittest.main()
