"""Rebuild the Word usage guide from its Markdown source; needs python-docx."""
from pathlib import Path
from docx import Document
from docx.shared import Inches, Pt, RGBColor
from docx.oxml import OxmlElement
from docx.oxml.ns import qn


def main():
    guide_dir = Path(__file__).resolve().parent
    source = guide_dir / 'GAZEBO_DEMO_GUIDE.md'
    doc = Document()
    section = doc.sections[0]
    section.top_margin = section.bottom_margin = Inches(.65)
    section.left_margin = section.right_margin = Inches(.7)
    style = doc.styles['Normal']
    style.font.name, style.font.size = 'Calibri', Pt(10)
    style.paragraph_format.space_after = Pt(5)
    for name in ('Heading 1', 'Heading 2'):
        doc.styles[name].font.color.rgb = RGBColor.from_string('146B72')
    code = False
    for line in source.read_text(encoding='utf-8').splitlines():
        if line.startswith('```'):
            code = not code
            continue
        if not line.strip():
            continue
        if code:
            paragraph = doc.add_paragraph()
            paragraph.paragraph_format.space_after = Pt(2)
            run = paragraph.add_run(line)
            run.font.name, run.font.size = 'Consolas', Pt(8.5)
            shade = OxmlElement('w:shd')
            shade.set(qn('w:fill'), 'F0F4F5')
            paragraph._p.get_or_add_pPr().append(shade)
        elif line.startswith('# '):
            doc.add_heading(line[2:], 0)
        elif line.startswith('## '):
            doc.add_heading(line[3:], 1)
        elif line.startswith('- '):
            doc.add_paragraph(line[2:].replace('`', ''), style='List Bullet')
        elif len(line)>2 and line[0].isdigit() and line[1:3]=='. ':
            doc.add_paragraph(line[3:].replace('`', ''), style='List Number')
        else:
            doc.add_paragraph(line.replace('`', ''))
    footer = section.footer.paragraphs[0]
    footer.add_run('Design III | Private team working guide | ')
    field = OxmlElement('w:fldSimple')
    field.set(qn('w:instr'), 'PAGE')
    footer._p.append(field)
    output = guide_dir / 'Gazebo_Demo_Guide.docx'
    doc.save(output)
    check = Document(output)
    assert any('playback_result.json' in p.text for p in check.paragraphs)
    assert any('RUN_FULL_GAZEBO_DEMO.cmd' in p.text for p in check.paragraphs)
    print(output)


if __name__ == '__main__':
    main()
