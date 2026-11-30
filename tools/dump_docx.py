# -*- coding: utf-8 -*-
"""把 docx 的正文/表格按顺序打印出来, 便于分析。"""
import sys

from docx import Document
from docx.table import Table
from docx.text.paragraph import Paragraph


def iter_block_items(parent):
    from docx.oxml.ns import qn

    body = parent.element.body
    for child in body.iterchildren():
        if child.tag == qn("w:p"):
            yield Paragraph(child, parent)
        elif child.tag == qn("w:tbl"):
            yield Table(child, parent)


path = sys.argv[1]
doc = Document(path)
for i, block in enumerate(iter_block_items(doc)):
    if isinstance(block, Paragraph):
        txt = block.text
        if txt.strip():
            print("[P%d][%s] %s" % (i, block.style.name, txt))
    else:
        print("[T%d] table %d rows x %d cols" % (i, len(block.rows), len(block.columns)))
        for r in block.rows:
            cells = [c.text.replace("\n", " / ") for c in r.cells]
            print("   | " + " | ".join(cells))
print("---- paragraphs=%d tables=%d ----" % (len(doc.paragraphs), len(doc.tables)))
