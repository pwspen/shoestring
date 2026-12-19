import unittest

from robot.dashboard import bom


class BomTest(unittest.TestCase):
    def test_markdown_subset(self) -> None:
        text = (
            "# Title\n\nA **bold** `code` [link](fasteners.md) & more.\n"
            "Second line.\n\n## Table\n\n| A | B |\n|---|---:|\n| x | 1 |\n\n"
            "- one\n- two\n"
        )
        page = bom.to_html(text)
        self.assertIn("<h1>Title</h1>", page)
        self.assertIn(
            '<p>A <strong>bold</strong> <code>code</code> <a href="#fasteners">link</a>'
            " &amp; more. Second line.</p>",
            page,
        )
        self.assertIn("<h2>Table</h2>", page)
        self.assertIn('<th>A</th><th align="right">B</th>', page)
        self.assertIn('<td>x</td><td align="right">1</td>', page)
        self.assertIn("<ul><li>one</li><li>two</li></ul>", page)
        self.assertNotIn("|", page)

    def test_page_carries_both_reports(self) -> None:
        page = bom.render().decode()
        self.assertIn("<h1>Bill of materials</h1>", page)
        self.assertIn("<h2>Bought parts</h2>", page)
        self.assertIn("<td>bearing 688</td>", page)
        self.assertIn('<section id="fasteners"><h1>Fastener shopping list', page)
        self.assertIn('href="#fasteners"', page)
        self.assertIn('href="/"', page)
        self.assertNotIn("**", page)


if __name__ == "__main__":
    unittest.main()
